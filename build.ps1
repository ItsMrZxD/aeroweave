# Builds the AEROWEAVE C++ core into build\aeroweave_core.dll
# (on Linux, under pwsh: build/libaeroweave_core.so).
# With -Test: builds the C++ tests into build\core_tests.exe and runs them
# (on Linux: build/core_tests).
# With -Bench: builds the speed check into build\core_bench.exe and runs it.
# With -Coverage (alone or with -Test): the same, counting which lines run
# (slower; objects and counts go to build/cov/).
# With -CoverageReport: sums up those counts with gcov into build/coverage/
# (index.html, summary.md). Nothing is built.
param([switch]$Test, [switch]$Bench, [switch]$Coverage, [switch]$CoverageReport)

$ErrorActionPreference = 'Stop'
$rootDir = $PSScriptRoot
$onWindows = $env:OS -eq 'Windows_NT'

$buildDir = Join-Path $rootDir 'build'
if (-not (Test-Path -Path $buildDir)) {
    New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
}

if ($Test -and $Bench) {
    Write-Error "Use -Test or -Bench, not both"
    exit 1
}
if ($Coverage -and $Bench) {
    Write-Error "-Coverage does not go with -Bench"
    exit 1
}

$covDir = Join-Path $buildDir 'cov'

if ($CoverageReport) {
    # source file (relative, with /) -> line number -> times run
    $files = @{}
    $objects = @(Get-ChildItem -Path (Join-Path $covDir '*/*.o') -ErrorAction SilentlyContinue)
    if ($objects.Count -eq 0) {
        Write-Error "Nothing to report: build with -Coverage and run something first"
        exit 1
    }
    $root = $rootDir.Replace('\', '/') + '/'
    foreach ($object in $objects) {
        $json = & gcov '--json-format' '--stdout' $object.FullName
        if ($LASTEXITCODE -ne 0) {
            Write-Error "gcov failed on $($object.FullName)"
            exit 1
        }
        foreach ($text in $json) {
            foreach ($file in (ConvertFrom-Json -InputObject $text).files) {
                $path = $file.file.Replace('\', '/')
                if ($path.StartsWith($root)) { $path = $path.Substring($root.Length) }
                if ($path -notmatch '^core/(src|include)/') { continue }
                if (-not $files.ContainsKey($path)) { $files[$path] = @{} }
                $lines = $files[$path]
                foreach ($line in $file.lines) {
                    $lines[[int]$line.line_number] += [long]$line.count
                }
            }
        }
    }

    $outDir = Join-Path $buildDir 'coverage'
    New-Item -ItemType Directory -Path $outDir -Force | Out-Null
    $style = '<style>body{font-family:sans-serif}pre{margin:0}td,th{padding:2px 10px;text-align:left}' +
        '.hit{background:#dcefdc}.miss{background:#f6d5d5}</style>'
    $rows = @()
    $summary = @('| C++ file | lines run | lines | % |', '|---|---:|---:|---:|')
    $allRun = 0
    $all = 0
    foreach ($path in ($files.Keys | Sort-Object)) {
        $lines = $files[$path]
        $total = $lines.Count
        $run = @($lines.Values | Where-Object { $_ -gt 0 }).Count
        $allRun += $run
        $all += $total
        $percent = '{0:F1}' -f (100.0 * $run / [Math]::Max(1, $total))
        $page = $path.Replace('/', '_') + '.html'
        $summary += "| $path | $run | $total | $percent |"
        $rows += "<tr><td><a href=`"$page`">$path</a></td><td>$run / $total</td><td>$percent %</td></tr>"
        $number = 0
        $body = foreach ($source in (Get-Content -LiteralPath (Join-Path $rootDir $path))) {
            $number++
            $class = ''
            $count = ''
            if ($lines.ContainsKey($number)) {
                $class = if ($lines[$number] -gt 0) { 'hit' } else { 'miss' }
                $count = $lines[$number]
            }
            "<pre class=`"$class`">{0,5} {1,10}  {2}</pre>" -f $number, $count,
                [System.Net.WebUtility]::HtmlEncode($source)
        }
        @("<!doctype html><meta charset=`"utf-8`"><title>$path</title>$style<h1>$path</h1>") + $body |
            Set-Content -LiteralPath (Join-Path $outDir $page)
    }
    $percent = '{0:F1}' -f (100.0 * $allRun / [Math]::Max(1, $all))
    $summary += "| **Total** | $allRun | $all | **$percent** |"
    $summary | Set-Content -LiteralPath (Join-Path $outDir 'summary.md')
    @("<!doctype html><meta charset=`"utf-8`"><title>C++ coverage</title>$style",
        "<h1>C++ line coverage: $percent % ($allRun / $all)</h1><table>") + $rows + '</table>' |
        Set-Content -LiteralPath (Join-Path $outDir 'index.html')
    Write-Host "C++ line coverage: $percent % ($allRun / $all), see build/coverage/index.html"
    exit 0
}

$cppFiles = @(Get-ChildItem -Path (Join-Path $rootDir 'core/src/*.cpp') -ErrorAction SilentlyContinue)
if ($cppFiles.Count -eq 0) {
    Write-Error "No C++ source files found matching core/src/*.cpp"
    exit 1
}

$includeDir = Join-Path $rootDir 'core/include'
$cppPaths = @($cppFiles | ForEach-Object { $_.FullName })

$gppArgs = @(
    '-std=c++17',
    '-O2',
    # Never fuse a*b+c into one rounding: same results on CPUs with FMA.
    '-ffp-contract=off',
    '-Wall',
    '-Wextra',
    '-DAW_BUILD_DLL',
    '-I',
    $includeDir
)
# Windows: everything inside the one file. Linux cannot link a .so that way.
if ($onWindows) { $gppArgs += '-static' }
$exe = if ($onWindows) { '.exe' } else { '' }
$library = if ($onWindows) { 'aeroweave_core.dll' } else { 'libaeroweave_core.so' }
$linkArgs = @()

if ($Test -or $Bench) {
    # bench.cpp has its own main(), so it is not part of the tests.
    if ($Test) {
        $name = 'core_tests'
        $extraFiles = @(Get-ChildItem -Path (Join-Path $rootDir 'core/tests/*.cpp') |
            Where-Object { $_.Name -ne 'bench.cpp' })
    } else {
        $name = 'core_bench'
        $extraFiles = @(Get-Item -LiteralPath (Join-Path $rootDir 'core/tests/bench.cpp'))
    }
    $output = Join-Path $buildDir "$name$exe"
    if ($onWindows) {
        # MinGW cannot link an .exe when it is installed in a folder with spaces
        # ("C:\Program Files\..."): it passes the path of default-manifest.o unquoted.
        # A copy in build\, found first through -B, avoids that.
        $manifest = & g++ '-print-file-name=default-manifest.o'
        if ($manifest.Contains(' ') -and (Test-Path -LiteralPath $manifest)) {
            Copy-Item -LiteralPath $manifest -Destination $buildDir -Force
            $linkArgs += "-B$buildDir\"
        }
    }
    $gppArgs += @('-I', (Join-Path $rootDir 'core/src'))
    $sources = $cppPaths + @($extraFiles | ForEach-Object { $_.FullName })
} else {
    $name = $library
    $output = Join-Path $buildDir $library
    $linkArgs += '-shared'
    if (-not $onWindows) { $gppArgs += '-fPIC' }
    $sources = $cppPaths
}

if ($Coverage) {
    # One object per source, so gcov finds the counts under a known name. Old
    # counts go: they would not match the new objects.
    $objectDir = Join-Path $covDir $(if ($Test) { 'tests' } else { 'lib' })
    if (Test-Path -LiteralPath $objectDir) { Remove-Item -LiteralPath $objectDir -Recurse -Force }
    New-Item -ItemType Directory -Path $objectDir -Force | Out-Null
    $gppArgs += @('--coverage', '-O1')    # the last -O wins
    $objects = @()
    foreach ($source in $sources) {
        $object = Join-Path $objectDir ([System.IO.Path]::GetFileNameWithoutExtension($source) + '.o')
        & g++ @gppArgs '-c' $source '-o' $object
        if ($LASTEXITCODE -ne 0) {
            Write-Host "Build FAILED" -ForegroundColor Red
            exit $LASTEXITCODE
        }
        $objects += $object
    }
    $sources = $objects
}

& g++ @gppArgs @linkArgs @sources '-o' $output
if ($LASTEXITCODE -ne 0) {
    Write-Host "Build FAILED" -ForegroundColor Red
    exit $LASTEXITCODE
}

if ($Test -or $Bench) {
    $what = if ($Test) { 'Tests' } else { 'Bench' }
    Write-Host "Built build\$name$exe" -ForegroundColor Green
    & $output
    if ($LASTEXITCODE -ne 0) {
        Write-Host "$what FAILED" -ForegroundColor Red
        exit $LASTEXITCODE
    }
    Write-Host "$what passed" -ForegroundColor Green
} else {
    Write-Host "Built build\$library" -ForegroundColor Green
}
exit 0

"""Test 1 of Phase 0 (docs/how-it-was-checked.md): do our own maths functions give the same bits
everywhere?

Builds the fingerprint and flight programs twice (the engine with pm:: and, as a
control, the untouched engine), runs them and writes build/v3/math/<label>.json.
Works on Windows and Linux. Compare two such files with compare.py.
"""
import argparse
import json
import os
import platform
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
OUT = ROOT / "build" / "v3" / "math"
WINDOWS = os.name == "nt"

FUNCTIONS = ("sin", "cos", "tan", "exp", "log", "atan2", "hypot")
REWRITE = re.compile(r"\bstd::(%s)\b" % "|".join(FUNCTIONS))
# Library maths that may differ between platforms. None of these may be left in
# the portable copy, or the copy is not portable.
LIBRARY_CALL = re.compile(
    r"(?<![\w.>:])(?:std::|::)?"
    r"(?:(?:sin|cos|tan|asin|acos|atan|atan2|sinh|cosh|tanh|asinh|acosh|atanh|exp|exp2|expm1"
    r"|log|log2|log10|log1p|pow|hypot|cbrt|erf|erfc|tgamma|lgamma|fma)[fl]?)\s*\(")
COMMENTS_AND_STRINGS = re.compile(
    r'//[^\n]*|/\*.*?\*/|R"\((?:.*?)\)"|"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'', re.S)


def flags(cxx):
    """The flags of build.ps1, plus what links an .exe on this machine."""
    result = ["-std=c++17", "-O2", "-ffp-contract=off", "-Wall", "-Wextra", "-DAW_BUILD_DLL"]
    if not WINDOWS:
        return result
    result.append("-static")
    # MinGW installed in a folder with spaces cannot link an .exe: it passes the
    # path of default-manifest.o unquoted. See build.ps1.
    manifest = subprocess.run([cxx, "-print-file-name=default-manifest.o"], check=True,
                              capture_output=True, text=True).stdout.strip()
    if " " in manifest and Path(manifest).is_file():
        OUT.mkdir(parents=True, exist_ok=True)
        shutil.copy(manifest, OUT)
        result.append("-B" + str(OUT) + os.sep)
    return result


def compile_program(cxx, name, sources, includes, extra=()):
    OUT.mkdir(parents=True, exist_ok=True)
    output = OUT / (name + (".exe" if WINDOWS else ""))
    command = [cxx, *flags(cxx), *extra]
    for folder in includes:
        command += ["-I", str(folder)]
    command += [str(s) for s in sources] + ["-o", str(output)]
    print("building", name, flush=True)
    done = subprocess.run(command)
    if done.returncode != 0:
        sys.exit("build of %s failed" % name)
    return output


def make_portable_copy():
    """core/src and core/include with the maths calls turned into pm::."""
    copy = OUT / "portable_core"
    if copy.exists():
        shutil.rmtree(copy)
    changed = {}
    for part in ("src", "include"):
        (copy / part).mkdir(parents=True)
        for source in sorted((ROOT / "core" / part).iterdir()):
            text = source.read_text(encoding="utf-8")
            count = 0
            if source.name != "pmath.h":          # it is the portable maths itself
                text, count = REWRITE.subn(r"pm::\1", text)
            if count:
                text = '#include "pmath.h"\n' + text
                changed[source.name] = count
            # maths.h picks between the two, so its method names look like calls.
            left = (None if source.name in ("pmath.h", "maths.h")
                    else LIBRARY_CALL.search(COMMENTS_AND_STRINGS.sub(" ", text)))
            if left:
                sys.exit("%s still calls the maths library: %s" % (source.name, left.group(0)))
            (copy / part / source.name).write_text(text, encoding="utf-8", newline="\n")
    print("portable copy: %d calls rewritten (%s)" % (
        sum(changed.values()), ", ".join("%s %d" % item for item in changed.items())))
    return copy


def output_of(program, *args):
    done = subprocess.run([str(program), *args], capture_output=True, text=True)
    if done.returncode != 0:
        sys.exit("%s failed (%d)\n%s" % (program.name, done.returncode, done.stderr))
    return json.loads(done.stdout)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--label", default=platform.system().lower(),
                        help="name of the result file (default: the system name)")
    parser.add_argument("--cxx", default="g++", help="C++ compiler (default: g++)")
    args = parser.parse_args()
    if not re.fullmatch(r"[\w.-]+", args.label):
        parser.error("--label may hold letters, digits, dot, dash and underscore only")

    version = subprocess.run([args.cxx, "--version"], check=True, capture_output=True,
                             text=True).stdout.splitlines()[0]
    result = {"label": args.label, "compiler": version,
              "machine": "%s %s" % (platform.system(), platform.machine())}

    engines = {"portable": make_portable_copy(), "standard": ROOT / "core"}
    for build, core in engines.items():
        define = ["-DPM_USE_STD"] if build == "standard" else []
        fingerprint = compile_program(args.cxx, "fingerprint_" + build,
                                      [HERE / "fingerprint.cpp"], [HERE], define)
        flights = compile_program(
            args.cxx, "flights_" + build,
            [HERE / "flights.cpp", *sorted((core / "src").glob("*.cpp"))],
            [core / "include", core / "src", HERE])
        print("running", build, flush=True)
        result[build] = {"functions": output_of(fingerprint),
                         "flights": output_of(flights, str(ROOT / "scenarios"))}

    print("timing", flush=True)
    result["speed"] = output_of(OUT / ("fingerprint_portable" + (".exe" if WINDOWS else "")),
                                "bench")

    path = OUT / (args.label + ".json")
    path.write_text(json.dumps(result, indent=1) + "\n", encoding="utf-8", newline="\n")

    print("\n%-7s %12s %12s %7s  %s" % ("", "pm ns", "std ns", "ratio", "std hash = pm hash"))
    for name in FUNCTIONS:
        speed = result["speed"][name]
        same = result["portable"]["functions"][name] == result["standard"]["functions"][name]
        print("%-7s %12.2f %12.2f %7.2f  %s" % (
            name, speed["portable_ns"], speed["standard_ns"],
            speed["portable_ns"] / speed["standard_ns"], "yes" if same else "no"))
    flights = result["portable"]["flights"]
    differ = sum(flights[f] != result["standard"]["flights"][f] for f in flights)
    print("flights: %d, of which %d differ between the portable and the standard engine"
          % (len(flights), differ))
    print("wrote", path)


if __name__ == "__main__":
    main()

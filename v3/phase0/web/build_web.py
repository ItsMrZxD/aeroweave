"""Test 2 of Phase 0 (docs/how-it-was-checked.md): compile the portable engine for the browser.

Writes into build/v3/web/:
  aw_engine.mjs + .wasm      the engine, loaded by engine.js
  layout.mjs                 struct offsets and constants, as the compiler has them
  flights_*.mjs, fingerprint_*.mjs (+ .wasm)
                             Test 1's programs, portable engine and control
  testroot/core_tests.js     the C++ tests, for Node
  testroot/core_tests_same_inputs.js
                             the same, with test_unchanged.cpp's own commands
                             made with pm::, as a control for browser = PC
  index.html, engine.js, scenarios/
Then check.py runs them. Needs the Emscripten SDK and Node.
"""
import argparse
import gzip
import importlib.util
import json
import os
import re
import shutil
import subprocess
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.dont_write_bytecode = True  # we import scripts from folders that are not ours

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
MATH = HERE.parent / "math"
OUT = ROOT / "build" / "v3" / "web"

# The compile flags of build.ps1, with wasm's own exceptions.
COMPILE = ["-std=c++17", "-O2", "-ffp-contract=off", "-fwasm-exceptions",
           "-Wall", "-Wextra"]
LINK = ["-O2", "-fwasm-exceptions", "-sALLOW_MEMORY_GROWTH=1"]
# Emscripten's default stack is 64 KB, far below what a PC gives a program.
ENGINE_STACK = "-sSTACK_SIZE=1048576"
MODULE = ["-sMODULARIZE=1", "-sEXPORT_ES6=1", "-sENVIRONMENT=web,node"]
PAGE_SCENARIOS = ["3d/crossing-3d.json", "windy-crossing.json"]


def math_runner():
    """run.py of Test 1, writing into our folder instead of build/v3/math/."""
    spec = importlib.util.spec_from_file_location("v3_math_run", MATH / "run.py")
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    module.OUT = OUT
    return module


class Emscripten:
    def __init__(self, sdk):
        sdk = Path(sdk)
        self.script = sdk / "install" / "emscripten" / "em++.py"
        config = sdk / ".emscripten"
        if not self.script.is_file() or not config.is_file():
            sys.exit("no Emscripten SDK at %s (see --emsdk)" % sdk)
        self.env = dict(os.environ, EM_CONFIG=config.as_posix())
        version = self.script.with_name("emscripten-version.txt")
        self.version = version.read_text(encoding="utf-8").strip().strip('"')

    def run(self, args, cwd=ROOT):
        done = subprocess.run([sys.executable, str(self.script), *map(str, args)],
                              cwd=cwd, env=self.env, capture_output=True, text=True)
        if done.returncode != 0:
            sys.exit("em++ failed:\n%s\n%s%s" % (" ".join(map(str, args)),
                                                 done.stdout, done.stderr))
        if done.stderr.strip():
            print(done.stderr.strip(), file=sys.stderr)


def node():
    path = shutil.which("node")
    if not path:
        sys.exit("node is not on PATH")
    return path


def parse_header():
    """Struct fields, constants and functions of aeroweave.h. The compiler then
    says where the fields are and what the constants are worth."""
    text = (ROOT / "core" / "include" / "aeroweave.h").read_text(encoding="utf-8")
    text = re.sub(r"/\*.*?\*/|//[^\n]*", " ", text, flags=re.S)
    structs = {}
    for body, name in re.findall(r"typedef\s+struct\s*\{([^{}]*)\}\s*(aw_\w+)\s*;", text):
        fields = []
        for declaration in filter(None, (d.strip() for d in body.split(";"))):
            m = re.fullmatch(r"\w+\s+(\w+(?:\s*,\s*\w+)*)", declaration)
            if not m:
                sys.exit("layout: cannot read '%s' in %s" % (declaration, name))
            fields += [f.strip() for f in m.group(1).split(",")]
        structs[name] = fields
    if len(structs) != len(re.findall(r"typedef\s+struct\s*\{", text)):
        sys.exit("layout: not every struct of the header was read")
    constants = re.findall(
        r"^[ \t]*#[ \t]*define[ \t]+(AW_\w+)[ \t]+\(?-?(?:0x[0-9a-fA-F]+|\d+)\)?[ \t]*$",
        text, re.M)
    functions = re.findall(r"^AW_API\s+[\w \*]*?\b(aw_\w+)\s*\(", text, re.M)
    if len(functions) != len(re.findall(r"^AW_API\s", text, re.M)):
        sys.exit("layout: not every function of the header was read")
    return structs, constants, functions


def layout_program(structs, constants):
    lines = ["// Written by build_web.py. Prints the layout of aeroweave.h as JSON.",
             "#include <cstddef>", "#include <cstdint>", "#include <cstdio>",
             '#include "aeroweave.h"', "",
             "// Only the types engine.js can read: any other fails to compile.",
             "template <class T> struct Kind;"]
    for cpp, name in [("int32_t", "i32"), ("double", "f64")] + [(s, s) for s in structs]:
        lines.append('template <> struct Kind<%s> { static constexpr const char* name = "%s"; };'
                     % (cpp, name))
    lines += ["", "int main() {", '    std::printf("{\\"constants\\": {");']
    for i, c in enumerate(constants):
        lines.append('    std::printf("%s\\"%s\\": %%lld", static_cast<long long>(%s));'
                     % (", " if i else "", c, c))
    lines.append('    std::printf("}, \\"structs\\": {");')
    for i, (s, fields) in enumerate(structs.items()):
        lines.append('    std::printf("%s\\"%s\\": {\\"size\\": %%zu, \\"fields\\": {", '
                     'sizeof(%s));' % (", " if i else "", s, s))
        for j, f in enumerate(fields):
            lines.append('    std::printf("%s\\"%s\\": {\\"offset\\": %%zu, \\"size\\": %%zu, '
                         '\\"kind\\": \\"%%s\\"}", offsetof(%s, %s), sizeof(%s::%s), '
                         "Kind<decltype(%s::%s)>::name);"
                         % (", " if j else "", f, s, f, s, f, s, f))
        lines.append('    std::printf("}}");')
    lines += ['    std::printf("}}\\n");', "    return 0;", "}", ""]
    return "\n".join(lines)


def build_layout(em, structs, constants):
    source = OUT / "layout.cpp"
    source.write_text(layout_program(structs, constants), encoding="utf-8", newline="\n")
    program = OUT / "layout_print.js"
    em.run([*COMPILE, "-I", ROOT / "core" / "include", source, "-sENVIRONMENT=node",
            "-o", program])
    done = subprocess.run([node(), str(program)], capture_output=True, text=True, check=True)
    layout = json.loads(done.stdout)
    (OUT / "layout.mjs").write_text(
        "// Written by build_web.py from core/include/aeroweave.h.\n"
        "export const AW = %s;\nexport const LAYOUT = %s;\n"
        % (json.dumps(layout["constants"]), json.dumps(layout["structs"])),
        encoding="utf-8", newline="\n")

    # A second opinion: what the PC's compiler wrote when it ran the C++ tests.
    # The structs hold no pointers, so 32-bit wasm must agree with it.
    native = ROOT / "build" / "struct_layout.json"
    if not native.is_file():
        return "no build/struct_layout.json to compare with"
    ours = {name: {"size": s["size"],
                   "fields": {f: {"offset": v["offset"], "size": v["size"]}
                              for f, v in s["fields"].items()}}
            for name, s in layout["structs"].items()}
    theirs = json.loads(native.read_text(encoding="utf-8"))
    if ours != theirs:
        differ = sorted(n for n in set(ours) | set(theirs) if ours.get(n) != theirs.get(n))
        print("WARNING: layout differs from build/struct_layout.json: " + ", ".join(differ))
        return "differs from build/struct_layout.json: " + ", ".join(differ)
    return "equal to build/struct_layout.json (%d structs)" % len(ours)


def prepare_testroot(rewrite):
    """A copy of the tests with the files they look for. test_layout.cpp writes
    build/struct_layout.json next to the core folder it was compiled from, which
    must not be the PC's own one."""
    root = OUT / "testroot"
    for part in ("core/tests", "scenarios", "build"):
        (root / part).mkdir(parents=True, exist_ok=True)
    for source in (ROOT / "core" / "tests").iterdir():
        if source.name != "bench.cpp":
            shutil.copy(source, root / "core" / "tests" / source.name)
    for scenario in (ROOT / "scenarios").glob("*.json"):
        shutil.copy(scenario, root / "scenarios" / scenario.name)
    # test_unchanged.cpp makes its flight commands with std::cos, sin and hypot,
    # so its two builds (PC and wasm) do not even ask for the same flight. This
    # copy does, to compare them. The tests proper run untouched.
    text = (ROOT / "core" / "tests" / "test_unchanged.cpp").read_text(encoding="utf-8")
    text, count = rewrite.subn(r"pm::\1", text)
    if not count:
        sys.exit("test_unchanged.cpp no longer calls the maths library: drop the control")
    (root / "core" / "tests_same_inputs").mkdir(exist_ok=True)
    (root / "core" / "tests_same_inputs" / "test_unchanged.cpp").write_text(
        '#include "pmath.h"\n' + text, encoding="utf-8", newline="\n")
    return root


def build(em, jobs):
    runner = math_runner()
    portable = runner.make_portable_copy()
    standard = ROOT / "core"
    testroot = prepare_testroot(runner.REWRITE)
    objects = OUT / "obj"
    compiles = []  # (object, arguments, working folder)

    def add(group, source, includes, extra=(), cwd=ROOT):
        target = objects / group / (Path(source).stem + ".o")
        target.parent.mkdir(parents=True, exist_ok=True)
        args = [*COMPILE, *extra]
        for folder in includes:
            args += ["-I", folder]
        compiles.append((target, [*args, "-c", source, "-o", target], cwd))
        return target

    core = {}
    for name, folder in (("portable", portable), ("standard", standard)):
        includes = [folder / "include", folder / "src", MATH]
        core[name] = [add(name, s, includes, ["-DAW_BUILD_DLL"])
                      for s in sorted((folder / "src").glob("*.cpp"))]
    flights, fingerprint = {}, {}
    for name, folder in (("portable", portable), ("standard", standard)):
        define = ["-DPM_USE_STD"] if name == "standard" else []
        flights[name] = add(name + "_programs", MATH / "flights.cpp",
                            [folder / "include", folder / "src", MATH])
        fingerprint[name] = add(name + "_programs", MATH / "fingerprint.cpp", [MATH], define)
    # Relative paths: the tests find their files through __FILE__.
    tests = [add("tests", "core/tests/" + s.name, [portable / "include", portable / "src", MATH],
                 cwd=testroot)
             for s in sorted((testroot / "core" / "tests").glob("*.cpp"))]
    same = add("tests_same_inputs", "core/tests_same_inputs/test_unchanged.cpp",
               [portable / "include", portable / "src", MATH, "core/tests"], cwd=testroot)

    structs, constants, functions = parse_header()
    print("layout", flush=True)
    layout_note = build_layout(em, structs, constants)  # also builds the system libraries

    print("compiling %d files, %d at a time" % (len(compiles), jobs), flush=True)
    with ThreadPoolExecutor(jobs) as pool:
        list(pool.map(lambda c: em.run(c[1], cwd=c[2]), compiles))

    exports = ",".join("_" + f for f in functions + ["malloc", "free"])
    links = {"aw_engine": [
        *core["portable"], *LINK, *MODULE, ENGINE_STACK, "--no-entry",
        "-sFILESYSTEM=0", "-sEXPORTED_FUNCTIONS=" + exports,
        "-sEXPORTED_RUNTIME_METHODS=HEAPU8,UTF8ToString,stringToUTF8,lengthBytesUTF8",
        "-o", OUT / "aw_engine.mjs"]}
    embedded = []
    for scenario in sorted((ROOT / "scenarios").glob("*.json")):
        embedded += ["--embed-file", "%s@/scenarios/%s" % (scenario.as_posix(), scenario.name)]
    program = [*LINK, *MODULE, ENGINE_STACK, "-sEXIT_RUNTIME=1"]
    for name in ("portable", "standard"):
        links["flights_" + name] = [flights[name], *core[name], *program, *embedded,
                                    "-o", OUT / ("flights_%s.mjs" % name)]
        links["fingerprint_" + name] = [fingerprint[name], *program,
                                        "-o", OUT / ("fingerprint_%s.mjs" % name)]
    # Node does not hand its environment to the program by itself.
    env_js = OUT / "test_env.js"
    env_js.write_text(
        "Module['preRun'] = () => { ENV['AW_HASH_REPORT'] = process.env.AW_HASH_REPORT || ''; };\n",
        encoding="utf-8", newline="\n")
    node_program = [*core["portable"], *LINK, "-sENVIRONMENT=node", "-sNODERAWFS=1",
                    "-sEXIT_RUNTIME=1", "-sSTACK_SIZE=2097152", "-sSTACK_OVERFLOW_CHECK=1",
                    "--pre-js", env_js]
    links["core_tests"] = [*tests, *node_program, "-o", testroot / "core_tests.js"]
    others = [t for t in tests if t.stem != "test_unchanged"]
    links["core_tests_same_inputs"] = [*others, same, *node_program,
                                       "-o", testroot / "core_tests_same_inputs.js"]

    print("linking %d programs" % len(links), flush=True)
    with ThreadPoolExecutor(jobs) as pool:
        list(pool.map(em.run, links.values()))

    for name in ("index.html", "engine.js"):
        shutil.copy(HERE / name, OUT / name)
    for name in PAGE_SCENARIOS:
        (OUT / "scenarios" / name).parent.mkdir(parents=True, exist_ok=True)
        shutil.copy(ROOT / "scenarios" / name, OUT / "scenarios" / name)
    return layout_note, len(functions)


def sizes(path):
    data = path.read_bytes()
    return {"bytes": len(data), "gzip": len(gzip.compress(data, 9, mtime=0))}


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--emsdk", default=os.environ.get("EMSDK_DIR") or "C:/emsdk",
                        help="where the Emscripten SDK is (default: EMSDK_DIR, then C:/emsdk)")
    parser.add_argument("--jobs", type=int, default=os.cpu_count() or 4,
                        help="compilers running at the same time")
    args = parser.parse_args()
    em = Emscripten(args.emsdk)
    OUT.mkdir(parents=True, exist_ok=True)
    started = time.monotonic()
    layout_note, functions = build(em, args.jobs)

    report = {"emscripten": em.version, "layout": layout_note, "exported_functions": functions,
              "engine_wasm": sizes(OUT / "aw_engine.wasm"),
              "engine_loader": sizes(OUT / "aw_engine.mjs"),
              "seconds": round(time.monotonic() - started, 1)}
    (OUT / "build.json").write_text(json.dumps(report, indent=1) + "\n",
                                    encoding="utf-8", newline="\n")
    print("layout " + layout_note)
    print("aw_engine.wasm %d bytes (%d gzipped), loader %d bytes"
          % (report["engine_wasm"]["bytes"], report["engine_wasm"]["gzip"],
             report["engine_loader"]["bytes"]))
    print("built in %.0f s into %s" % (report["seconds"], OUT))


if __name__ == "__main__":
    main()

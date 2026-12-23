"""Test 2 of Phase 0 (docs/how-it-was-checked.md): does the engine work in a browser?

Builds build/v3/web/ if it is missing or older than its sources, runs the C++
tests in Node, opens index.html in a headless Chrome, compares what it reports
with native builds and prints the pass marks (a) to (f). Writes
build/v3/web/results.json and chrome.json (for Test 1's compare.py). Exit 0 only
if all six pass.
"""
import argparse
import base64
import functools
import html
import http.server
import importlib.util
import json
import os
import re
import shutil
import statistics
import subprocess
import sys
import tempfile
import threading
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

sys.dont_write_bytecode = True  # we import scripts from folders that are not ours

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
MATH = HERE.parent / "math"
OUT = ROOT / "build" / "v3" / "web"
NATIVE = ROOT / "build" / "v3" / "math" / "windows-local.json"

WASM_LIMIT = 1_000_000  # bytes, the stricter reading of "1 MB"
REAL_TIME_FACTOR = 5.0
RUN_LIMIT = 600  # s, for Chrome and for each program

# The same flight natively: the same commands and the same engine calls, timed.
REPLAY = r"""// Written by check.py.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "aeroweave.h"

static std::string slurp(const char* path) {
    std::ifstream file(path, std::ios::binary);
    std::stringstream text;
    text << file.rdbuf();
    if (!file) std::exit(2);
    return text.str();
}

static void ok(int code) {
    if (code < 0) std::exit(3);
}

int main(int argc, char** argv) {
    if (argc == 3 && std::strcmp(argv[1], "error") == 0) {  // what a scenario gives
        aw_world* w = aw_create(slurp(argv[2]).c_str(), 1, 0);
        std::fputs(w ? "" : aw_last_error(nullptr), stdout);
        aw_destroy(w);
        return 0;
    }
    if (argc != 5) return 2;  // scenario commands drones repeats
    const std::string scene = slurp(argv[1]);
    const std::string raw = slurp(argv[2]);
    const int n = std::atoi(argv[3]);
    const size_t steps = raw.size() / (static_cast<size_t>(n) * sizeof(aw_command3));
    std::vector<aw_command3> commands(steps * static_cast<size_t>(n));
    std::memcpy(commands.data(), raw.data(), commands.size() * sizeof(aw_command3));
    std::vector<aw_state3> truth(static_cast<size_t>(n));
    std::vector<aw_obs3> seen(static_cast<size_t>(n));
    std::printf("{\"ms\": [");
    for (int r = 0; r < std::atoi(argv[4]); ++r) {
        aw_world* w = aw_create(scene.c_str(), 1, 0);
        if (!w) return 3;
        const auto start = std::chrono::steady_clock::now();
        for (size_t k = 0; k < steps; ++k) {
            ok(aw_step3(w, &commands[k * static_cast<size_t>(n)], n));
            ok(aw_truth3(w, truth.data(), n));
            ok(aw_observations3(w, seen.data(), n));
        }
        const std::chrono::duration<double, std::milli> took =
            std::chrono::steady_clock::now() - start;
        std::printf("%s%.4f", r ? ", " : "", took.count());
        aw_destroy(w);
    }
    std::printf("], \"final_truth\": \"");
    const unsigned char* bytes = reinterpret_cast<const unsigned char*>(truth.data());
    for (size_t i = 0; i < truth.size() * sizeof(aw_state3); ++i) std::printf("%02x", bytes[i]);
    std::printf("\"}\n");
    return 0;
}
"""


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def stale():
    """Is build/v3/web/ missing something, or older than what it is made of?"""
    outputs = [OUT / name for name in (
        "aw_engine.mjs", "aw_engine.wasm", "layout.mjs", "index.html", "engine.js",
        "flights_portable.wasm", "flights_standard.wasm", "fingerprint_portable.wasm",
        "fingerprint_standard.wasm", "testroot/core_tests.js", "testroot/core_tests.wasm",
        "testroot/core_tests_same_inputs.js", "build.json")]
    if not all(p.is_file() for p in outputs):
        return True
    sources = [MATH / name for name in ("pmath.h", "flights.cpp", "fingerprint.cpp", "run.py")]
    sources += [HERE / name for name in ("build_web.py", "engine.js", "index.html")]
    for folder in ("core/src", "core/include", "core/tests"):
        sources += (ROOT / folder).iterdir()
    sources += (ROOT / "scenarios").glob("*.json")
    sources += (ROOT / "scenarios" / "3d").glob("crossing-3d.json")
    return max(p.stat().st_mtime for p in sources) > min(p.stat().st_mtime for p in outputs)


def run(command, **options):
    done = subprocess.run([str(c) for c in command], capture_output=True, timeout=RUN_LIMIT,
                          **options)
    return done.returncode, done.stdout.decode("utf-8", "replace"), \
        done.stderr.decode("utf-8", "replace")


def build_native(cxx):
    """The portable engine natively: the C++ tests and the replay program."""
    runner = load("v3_math_run", MATH / "run.py")
    runner.OUT = OUT  # its helpers write into our folder
    flags = runner.flags(cxx)
    portable = OUT / "portable_core"  # made by build_web.py
    folder = OUT / "native"
    folder.mkdir(parents=True, exist_ok=True)
    (folder / "replay.cpp").write_text(REPLAY, encoding="utf-8", newline="\n")
    engine = sorted((portable / "src").glob("*.cpp"))
    includes = ["-I", portable / "include", "-I", portable / "src", "-I", MATH]
    exe = ".exe" if os.name == "nt" else ""
    testroot = OUT / "testroot"
    tests = ["core/tests/" + p.name for p in sorted((testroot / "core" / "tests").glob("*.cpp"))]
    control = [t for t in tests if not t.endswith("/test_unchanged.cpp")]
    control += ["core/tests_same_inputs/test_unchanged.cpp", "-I", "core/tests"]
    builds = [
        ([folder / "replay.cpp", *engine], folder / ("replay" + exe), ROOT),
        ([*tests, *engine], folder / ("core_tests" + exe), testroot),
        ([*control, *engine], folder / ("core_tests_same_inputs" + exe), testroot),
    ]

    def compile_one(item):
        sources, output, cwd = item
        code, out, err = run([cxx, *flags, *includes, *sources, "-o", output], cwd=cwd)
        if code != 0:
            sys.exit("native build of %s failed:\n%s%s" % (output.name, out, err))
        return output

    with ThreadPoolExecutor(len(builds)) as pool:
        return list(pool.map(compile_one, builds))


def run_tests(command):
    """The C++ test program, listing changed pinned hashes instead of failing."""
    code, out, err = run(command, cwd=OUT / "testroot", env=dict(os.environ, AW_HASH_REPORT="1"))
    total = re.search(r"^(\d+) checks, (\d+) failed", out, re.M)
    return {
        "exit": code,
        "checks": int(total.group(1)) if total else 0,
        "failed": int(total.group(2)) if total else None,
        "failures": [line for line in out.splitlines() if line.startswith("FAIL ")],
        "changed_hashes": sorted(line for line in out.splitlines()
                                 if line.startswith("HASH-MISMATCH ")),
        "errors": err.strip()[-2000:],
    }


class Handler(http.server.SimpleHTTPRequestHandler):
    extensions_map = {**http.server.SimpleHTTPRequestHandler.extensions_map,
                      ".wasm": "application/wasm", ".mjs": "text/javascript",
                      ".js": "text/javascript"}
    released = None  # a threading.Event, set per server

    def log_message(self, *args):
        pass

    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()

    def do_GET(self):
        if self.path == "/hold":  # keeps the page loading until it is done
            self.released.wait(RUN_LIMIT)
            self.send_response(204)
            self.end_headers()
            return
        super().do_GET()

    def do_POST(self):
        self.released.set()
        self.send_response(204)
        self.end_headers()


class Server(http.server.ThreadingHTTPServer):
    daemon_threads = True
    request_queue_size = 128  # as in tests/test_viewer.py


def read_page():
    """What index.html wrote, after a run in headless Chrome."""
    viewer = load("aw_test_viewer", ROOT / "tests" / "test_viewer.py")
    chrome = viewer.find_chrome()
    if chrome is None:
        sys.exit("no Chrome found")
    handler = type("Run", (Handler,), {"released": threading.Event()})
    server = Server(("127.0.0.1", 0), functools.partial(handler, directory=str(OUT)))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    url = "http://127.0.0.1:%d/index.html?hold=1&bench=1" % server.server_port
    try:
        with tempfile.TemporaryDirectory(prefix="chrome-", dir=OUT,
                                         ignore_cleanup_errors=True) as profile:
            # No --virtual-time-budget, unlike the viewer tests: it would stop
            # the clock that times the flight.
            command = [chrome, "--headless=new", "--disable-gpu", "--no-first-run",
                       "--no-default-browser-check", "--user-data-dir=" + profile]
            if os.environ.get("CI") and sys.platform != "win32":
                command += ["--no-sandbox", "--disable-dev-shm-usage"]
            process = subprocess.Popen(command + ["--dump-dom", url], stdout=subprocess.PIPE,
                                       stderr=subprocess.PIPE)
            try:
                out, err = process.communicate(timeout=RUN_LIMIT)
            except subprocess.TimeoutExpired:
                if os.name == "nt":  # ours and its children, nobody else's
                    subprocess.run(["taskkill", "/T", "/F", "/PID", str(process.pid)],
                                   capture_output=True)
                process.kill()
                process.communicate()
                sys.exit("Chrome did not finish within %d s" % RUN_LIMIT)
    finally:
        handler.released.set()
        server.shutdown()
        server.server_close()
    page = out.decode("utf-8", "replace")

    def element(pattern):
        found = re.search(pattern, page, re.DOTALL)
        return html.unescape(found.group(1)) if found else ""

    title = element(r"<title>(.*?)</title>")
    text = element(r'<pre id="results">(.*?)</pre>')
    if title != "done" or not text:
        sys.exit("the page did not finish (title '%s'): %s\n%s"
                 % (title, text or "no results", err.decode("utf-8", "replace")[-2000:]))
    return json.loads(text), base64.b64decode(element(r'<pre id="commands"[^>]*>(.*?)</pre>'))


def native_reference(cxx):
    if not NATIVE.is_file():
        print("running Test 1's run.py for the native hashes", flush=True)
        subprocess.run([sys.executable, str(MATH / "run.py"), "--label", "windows-local",
                        "--cxx", cxx], check=True)
    newer = [p.name for p in (MATH / "pmath.h", MATH / "flights.cpp")
             if p.stat().st_mtime > NATIVE.stat().st_mtime]
    if newer:
        print("note: %s changed after %s was written" % (", ".join(newer), NATIVE.name))
    return json.loads(NATIVE.read_text(encoding="utf-8"))


def differing(a, b):
    return sorted(k for k in set(a) | set(b) if a.get(k) != b.get(k))


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--emsdk", default=os.environ.get("EMSDK_DIR") or "C:/emsdk",
                        help="where the Emscripten SDK is (default: EMSDK_DIR, then C:/emsdk)")
    parser.add_argument("--cxx", default="g++", help="native C++ compiler (default: g++)")
    parser.add_argument("--build", action="store_true", help="build again even if up to date")
    args = parser.parse_args()

    if args.build or stale():
        subprocess.run([sys.executable, str(HERE / "build_web.py"), "--emsdk", args.emsdk],
                       check=True)
    build = json.loads((OUT / "build.json").read_text(encoding="utf-8"))
    native = native_reference(args.cxx)
    node = shutil.which("node")
    if not node:
        sys.exit("node is not on PATH")

    print("building the native cross-checks", flush=True)
    replay, native_tests, native_control = build_native(args.cxx)
    print("running the C++ tests in Node and natively", flush=True)
    wasm_tests = run_tests([node, "core_tests.js"])
    pc_tests = run_tests([native_tests])
    wasm_control = run_tests([node, "core_tests_same_inputs.js"])
    pc_control = run_tests([native_control])
    print("running the page in headless Chrome", flush=True)
    page, commands = read_page()

    # The browser's 20-drone flight, repeated natively.
    drones = page["drones"]
    (OUT / "native" / "commands.bin").write_bytes(commands)
    code, out, err = run([replay, OUT / "scenarios" / "3d" / "crossing-3d.json",
                          OUT / "native" / "commands.bin", drones["drones"],
                          len(drones["repeats_ms"])])
    if code != 0:
        sys.exit("native replay failed (%d) %s" % (code, err))
    replayed = json.loads(out)
    native_ms = statistics.median(replayed["ms"])
    final_same = base64.b64decode(drones["final_truth"]).hex() == replayed["final_truth"]

    for i, case in enumerate(page["broken"]):
        path = OUT / "native" / ("broken-%d.json" % i)
        path.write_bytes(case.pop("text").encode("utf-8"))
        case["native_message"] = run([replay, "error", path])[1]

    flights = page["flights"]["portable"]
    flight_differences = differing(flights, native["portable"]["flights"])
    function_differences = differing(page["functions"]["portable"],
                                     native["portable"]["functions"])
    version = re.search(r"Chrome/([\d.]+)", page["browser"])
    browser = "Chrome " + version.group(1) if version else page["browser"]
    chrome = {"label": "chrome",
              "compiler": "Emscripten %s, -O2 -ffp-contract=off" % build["emscripten"],
              "machine": browser + " wasm32",
              "portable": {"functions": page["functions"]["portable"], "flights": flights},
              "standard": {"functions": page["functions"]["standard"],
                           "flights": page["flights"]["standard"]},
              "speed": page["speed"]}
    (OUT / "chrome.json").write_text(json.dumps(chrome, indent=1) + "\n",
                                     encoding="utf-8", newline="\n")

    # A changed pinned hash is expected only if the PC's portable build changes
    # it to the very same value. That can only be asked of two builds that fly
    # the same commands: the control (see build_web.py). How far the untouched
    # tests are apart is reported too.
    only_wasm = sorted(set(wasm_control["changed_hashes"]) - set(pc_control["changed_hashes"]))
    only_native = sorted(set(pc_control["changed_hashes"]) - set(wasm_control["changed_hashes"]))
    untouched = len(set(wasm_tests["changed_hashes"]) - set(pc_tests["changed_hashes"]))
    broken = page["broken"]
    snapshot = page["snapshot"]
    factor = drones["times_real_time"]
    wasm = build["engine_wasm"]

    marks = {
        "a": (wasm_tests["failed"] == 0 and wasm_tests["exit"] == 0
              and len(pc_control["changed_hashes"]) > 0 and not only_wasm and not only_native,
              "C++ tests in Node: %d checks, %s failed; %d pinned hashes changed. With the "
              "same commands on both sides, %d of %d differ between Node and the PC "
              "(untouched tests, each making its own commands: %d)"
              % (wasm_tests["checks"], wasm_tests["failed"], len(wasm_tests["changed_hashes"]),
                 max(len(only_wasm), len(only_native)), len(pc_control["changed_hashes"]),
                 untouched)),
        "b": (not flight_differences and len(flights) > 0 and final_same,
              "flight hashes in Chrome: %d of %d equal the native portable ones; the "
              "20-drone flight's final state %s the native one"
              % (len(flights) - len(flight_differences), len(flights),
                 "is the same bytes as" if final_same else "DIFFERS from")),
        "c": (all(c["message"] and c["message"] == c["native_message"] for c in broken)
              and len(broken) > 0 and page["after_broken"]["time"] > 0,
              "%d broken scenarios gave the engine's own text (same as native: %s), "
              "then a good world ran"
              % (len(broken), all(c["message"] == c["native_message"] for c in broken))),
        "d": (snapshot["refly_same"] and snapshot["new_world_same"]
              and snapshot["no_wind_differs"],
              "restore and refly: same bytes %s, in a new world %s (%d bytes compared); "
              "no wind changes the flight %s (up to %.2f m)"
              % (snapshot["refly_same"], snapshot["new_world_same"], snapshot["compared_bytes"],
                 snapshot["no_wind_differs"], snapshot["no_wind_largest_offset_m"])),
        "e": (factor >= REAL_TIME_FACTOR and drones["drones"] == 20
              and drones["repeats_identical"],
              "20 drones: %.2f s of flight in %.1f ms, %.0f times real time (need %.0f); "
              "native %.1f ms, so the browser takes %.2f times as long"
              % (drones["simulated_s"], drones["median_ms"], factor, REAL_TIME_FACTOR,
                 native_ms, drones["median_ms"] / native_ms)),
        "f": (wasm["bytes"] < WASM_LIMIT,
              "engine .wasm %d bytes (%d gzipped), limit %d; loader %d bytes (%d gzipped)"
              % (wasm["bytes"], wasm["gzip"], WASM_LIMIT, build["engine_loader"]["bytes"],
                 build["engine_loader"]["gzip"])),
    }
    passed = all(ok for ok, _ in marks.values())

    results = {
        "passed": passed,
        "marks": {k: {"passed": bool(ok), "detail": text} for k, (ok, text) in marks.items()},
        "build": build, "browser": browser, "engine": page["engine"],
        "tests_node": wasm_tests, "tests_native_portable": pc_tests,
        "tests_same_inputs_node": wasm_control, "tests_same_inputs_native": pc_control,
        "flight_differences": flight_differences,
        "function_differences": function_differences,
        "control_flights_differing": differing(page["flights"]["standard"],
                                               native["standard"]["flights"]),
        "control_functions_differing": differing(page["functions"]["standard"],
                                                 native["standard"]["functions"]),
        "drones": {k: v for k, v in drones.items() if k != "final_truth"},
        "native_replay_ms": replayed["ms"], "broken": broken,
        "after_broken": page["after_broken"], "snapshot": snapshot,
    }
    (OUT / "results.json").write_text(json.dumps(results, indent=1) + "\n",
                                      encoding="utf-8", newline="\n")

    print()
    for name, (ok, text) in marks.items():
        print("(%s) %s  %s" % (name, "pass" if ok else "FAIL", text))
    for line in wasm_tests["failures"]:
        print("      " + line)
    for line in only_wasm:
        print("      only in Node:   " + line)
    for line in only_native:
        print("      only natively:  " + line)
    for name in flight_differences:
        print("      flight differs: " + name)
    print("\nfunction fingerprints in Chrome: %d differ from native portable%s"
          % (len(function_differences),
             ": " + ", ".join(function_differences) if function_differences else ""))
    print("control (standard engine): %d flights and %d functions differ, Chrome against this PC"
          % (len(results["control_flights_differing"]),
             len(results["control_functions_differing"])))
    print("native C++ tests with the portable engine: %d checks, %s failed"
          % (pc_tests["checks"], pc_tests["failed"]))
    print("wrote", OUT / "results.json", "and", OUT / "chrome.json")
    sys.exit(0 if passed else 1)


if __name__ == "__main__":
    main()

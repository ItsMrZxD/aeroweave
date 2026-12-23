"""The viewer in a headless Chrome (docs/design.md): every kind
of folder in tests/fixtures/viewer is opened by link with ?test=1, and what the
page reports is checked. Skips without Chrome. The fixtures are rebuilt with
tests/fixtures/viewer/make_fixtures.py."""

import base64
import functools
import html
import http.server
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave.report import conclusion_line
from aeroweave.types import FAULT_NAMES

FIXTURES = ROOT / "tests" / "fixtures" / "viewer"
VIEWER = ROOT / "viewer" / "index.html"
REPORT = re.compile(r'<pre id="aw-test" hidden="">(.*?)</pre>', re.DOTALL)


def find_chrome():
    """The path of a Chrome or Chromium, or None."""
    places = []
    if sys.platform == "win32":
        for key in ("PROGRAMFILES", "PROGRAMFILES(X86)", "LOCALAPPDATA"):
            if os.environ.get(key):
                places.append(pathlib.Path(os.environ[key], "Google", "Chrome",
                                           "Application", "chrome.exe"))
    else:
        places += [pathlib.Path(p) for p in (
            "/usr/bin/google-chrome", "/usr/bin/google-chrome-stable",
            "/opt/google/chrome/chrome", "/usr/bin/chromium",
            "/usr/bin/chromium-browser",
            "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome")]
    for place in places:
        if place.is_file():
            return str(place)
    for name in ("google-chrome", "google-chrome-stable", "chromium",
                 "chromium-browser", "chrome"):
        if shutil.which(name):
            return shutil.which(name)
    return None


def lines(path):
    return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


class Quiet(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


class Server(http.server.ThreadingHTTPServer):
    # Python's default is 5 waiting connections. Chrome opens more at once, and on a
    # busy PC the rest were refused: the "flaky" viewer tests.
    request_queue_size = 128


class TestFaultNames(unittest.TestCase):
    def test_viewer_knows_every_fault(self):
        source = (VIEWER.parent / "js" / "base.js").read_text(encoding="utf-8")
        found = re.search(r"const FAULT_NAMES = (\[.*?\]);", source, re.DOTALL)
        self.assertEqual(json.loads(found.group(1)),
                         [""] + [FAULT_NAMES[code] for code in sorted(FAULT_NAMES)])


class TestViewer(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.chrome = find_chrome()
        if cls.chrome is None:
            raise unittest.SkipTest("no Chrome found")
        handler = functools.partial(Quiet, directory=str(ROOT))
        cls.server = Server(("127.0.0.1", 0), handler)
        cls.addClassCleanup(cls.server.server_close)
        threading.Thread(target=cls.server.serve_forever, daemon=True).start()
        cls.addClassCleanup(cls.server.shutdown)

    def report(self, open_, compare=None, flags=()):
        """What the viewer wrote after opening these folders of the fixtures.
        flags: more of Chrome's command line."""
        url = (f"http://127.0.0.1:{self.server.server_port}/viewer/index.html"
               f"?test=1&open=tests/fixtures/viewer/{open_}")
        if compare:
            url += f"&compare=tests/fixtures/viewer/{compare}"
        # Chrome's virtual clock can run out before a slow machine has served the files:
        # then the page is not finished and has no report. It gets one longer try. A page
        # that is broken has no report then either.
        for budget in (15000, 90000):
            # A profile of its own: a Chrome that is already open is left alone.
            with tempfile.TemporaryDirectory(prefix="aw-chrome-",
                                             ignore_cleanup_errors=True) as profile:
                command = [self.chrome, "--headless=new", "--disable-gpu", "--no-first-run",
                           "--no-default-browser-check", "--window-size=1400,900",
                           f"--user-data-dir={profile}", f"--virtual-time-budget={budget}",
                           *flags]
                if os.environ.get("CI") and sys.platform != "win32":
                    command += ["--no-sandbox", "--disable-dev-shm-usage"]
                done = subprocess.run(command + ["--dump-dom", url], capture_output=True,
                                      timeout=120)
            page = done.stdout.decode("utf-8", "replace")
            found = REPORT.search(page)
            if found:
                break
        self.assertIsNotNone(found, f"no aw-test in the page (exit {done.returncode}, "
                             f"{len(page)} characters)\n"
                             + done.stderr.decode("utf-8", "replace")[-2000:])
        return json.loads(html.unescape(found.group(1)))

    def check_run(self, report, folders, models):
        """A run, or two side by side: every check there, and equal to the files."""
        self.assertEqual(report["errors"], [])
        self.assertEqual(report["loaded"], "run")
        folders = [FIXTURES / f for f in folders]
        events = [e for f in folders for e in lines(f / "events.jsonl")]
        failures = sum(len(json.loads(p.read_text(encoding="utf-8"))["failures"])
                       for p in (f / "explanations.json" for f in folders) if p.exists())
        expected = {
            "map": True, "timeline": True, "tabs": True, "droneTab": True,
            "events": len(events), "eventRows": len(events), "runs": len(folders),
            "frames": [len(lines(f / "frames.jsonl")) for f in folders],
            "drones": 3, "models": models, "faults": ["gps_jump", "range_burst"],
            "failures": failures,
        }
        if failures:
            expected["failureTab"] = True
        self.assertEqual(report["checks"], expected)

    def test_run(self):
        report = self.report("run")
        self.check_run(report, ["run"], ["model 2"])
        self.assertGreater(report["checks"]["failures"], 0)

    def test_old_run(self):
        # No model, metrics, explanations or fault names in these files.
        self.check_run(self.report("old_run"), ["old_run"], ["model 1"])

    def test_compare(self):
        self.check_run(self.report("run", compare="run_b"), ["run", "run_b"],
                       ["model 2", "model 2"])

    def test_compare_with_old_run(self):
        self.check_run(self.report("run", compare="old_run"), ["run", "old_run"],
                       ["model 2", "model 1"])

    def test_defense_layers(self):
        # A defense run (P4f): sensors, detections and tracks are loaded and their
        # layer chips are offered, and the run draws without error.
        report = self.report("defense")
        self.assertEqual(report["errors"], [])
        self.assertEqual(report["loaded"], "run")
        layers = report["checks"].get("layers", [])
        for layer in ("sensors", "detections", "tracks", "zones", "teams"):
            self.assertIn(layer, layers, f"the {layer} layer is missing for a defense run")

    def test_robustness_timeline(self):
        # A falsification reproducer (P5c): the margin is drawn and goes negative.
        report = self.report("falsify")
        self.assertEqual(report["errors"], [])
        margin = report["checks"]["robustness"]
        self.assertEqual(margin["samples"], len(lines(FIXTURES / "falsify" / "frames.jsonl")))
        self.assertLess(margin["min"], 0)
        self.assertTrue(margin["drawn"])

    def test_injected_spans_and_diff(self):
        # P5e: the two optional files draw their own strip and the baseline path.
        report = self.report("assurance")
        self.assertEqual(report["errors"], [])
        self.assertEqual(report["loaded"], "run")
        self.assertEqual(report["checks"]["overlay"], {
            "rows": ["gps dropout, drone 1", "only BlindCourier violates no-fly"],
            "drawn": True, "baseline": True})

    def test_broken_overlay_files_are_only_a_warning(self):
        folder = FIXTURES / "assurance_broken"
        self.addCleanup(shutil.rmtree, folder, True)
        shutil.copytree(FIXTURES / "assurance", folder)
        (folder / "diff.json").write_text("{", encoding="utf-8")
        (folder / "fault_spans.json").write_text('{"format": 9}', encoding="utf-8")
        report = self.report("assurance_broken")
        self.assertEqual(report["errors"], [])
        self.assertEqual(report["loaded"], "run")
        self.assertNotIn("overlay", report["checks"])

    def check_experiment(self, open_, folder, runs_in=None):
        """An experiment: the summary of folder, the runs listed in runs_in (the
        same folder unless said). Returns the report's checks that are left."""
        report = self.report(open_)
        self.assertEqual(report["errors"], [])
        self.assertEqual(report["loaded"], "experiment")
        checks = report["checks"]
        self.assertGreater(checks.pop("sections", 0), 0)
        folder = FIXTURES / folder
        summary = json.loads((folder / "summary.json").read_text(encoding="utf-8"))
        group = summary["groups"][0]
        listed = [r for r in lines(FIXTURES / (runs_in or folder) / "results.jsonl")
                  if all(r[k] == group[k] for k in ("scenario", "variant", "controller"))]
        recorded = sum(bool(r["run"]) for r in listed)
        self.assertGreater(recorded, 0)
        for key, value in (("view", True), ("groups", len(summary["groups"])),
                           ("jobs", group["n"]), ("replays", recorded)):
            self.assertEqual(checks.pop(key, None), value, key)
        return checks

    def test_experiment(self):
        self.assertEqual(self.check_experiment("experiment", "experiment"), {})

    def test_sensitivity(self):
        # The top folder: its own summary, the baseline preset's runs.
        checks = self.check_experiment("sensitivity", "sensitivity", "sensitivity/default")
        found = json.loads((FIXTURES / "sensitivity" / "summary.json")
                           .read_text(encoding="utf-8"))["sensitivity"]
        self.assertFalse(found["survives"])
        rows = set()
        for part in found["per_preset"].values():
            for r in part["rules"]:
                rows.add(("rule", r["scenario"], r["variant"], r["controller"],
                          json.dumps(r["rule"], sort_keys=True)))
            for c in part["comparisons"]:
                # One that does not count is left out if unclear everywhere.
                if c["counted"] or c["direction"]:
                    rows.add(("comparison", c["scenario"], c["variant"], c["a"], c["b"],
                              c["metric"]))
        self.assertEqual(checks, {"sensitivity": {
            "line": conclusion_line(found), "columns": found["presets"],
            "rows": len(rows)}})

    def test_one_preset_of_a_sensitivity_experiment(self):
        for preset in ("default", "harsh"):
            with self.subTest(preset):
                folder = f"sensitivity/{preset}"
                self.assertEqual(self.check_experiment(folder, folder), {})

    def test_search(self):
        report = self.report("search")
        self.assertEqual(report["errors"], [])
        self.assertEqual(report["loaded"], "search")
        checks = report["checks"]
        self.assertGreater(checks.pop("sections", 0), 0)
        cases = len(lines(FIXTURES / "search" / "confirm.jsonl"))
        self.assertGreater(cases, 0)
        self.assertEqual(checks, {"view": True, "plots": 2, "cases": cases})

    # WebGL2 without a graphics card, as headless Chrome has it with --disable-gpu.
    SOFTWARE_GL = ("--use-angle=swiftshader", "--enable-unsafe-swiftshader")

    def check_3d(self, report, folders, models):
        """A 3D run, or two runs of which some are 3D: the usual checks (made with
        the Top view), and what was tried in 3D. Returns the latter."""
        self.assertEqual(report["errors"], [])
        self.assertEqual(report["loaded"], "run")
        checks = report["checks"]
        for key in ("map", "timeline", "tabs", "droneTab"):
            self.assertIs(checks[key], True, key)
        self.assertEqual(checks["runs"], len(folders))
        self.assertEqual(checks["models"], models)
        self.assertEqual(checks["frames"],
                         [len(lines(FIXTURES / f / "frames.jsonl")) for f in folders])
        events = [e for f in folders for e in lines(FIXTURES / f / "events.jsonl")]
        self.assertEqual(checks["events"], len(events))
        return checks["view3d"]

    def check_picture(self, view):
        """What one 3D view of run-3d holds at the end of the run."""
        scenario = json.loads((FIXTURES / "run-3d" / "scenario.json")
                              .read_text(encoding="utf-8"))
        last = lines(FIXTURES / "run-3d" / "frames.jsonl")[-1]["truth"]
        crashed = sum(row[1] == 1 for row in last)
        self.assertEqual(crashed, 1)
        self.assertEqual(view["spheres"], len(last) - crashed)
        self.assertEqual(view["crosses"], crashed)
        self.assertEqual(view["prisms"], len(scenario["obstacles"]))
        self.assertEqual(view["zones"], len(scenario["wind"]["zones"])
                         + len(scenario["radio_zones"]))
        self.assertGreater(view["trailVertices"], 0)
        self.assertEqual(view["glError"], 0)
        for key in ("painted", "labels", "flatHidden"):
            self.assertIs(view[key], True, key)

    def check_controls(self, found):
        """Both themes, picking by click, and the way back to the Top view."""
        self.assertEqual(found["themes"], [[True, 0], [True, 0]])
        self.assertIs(found["picked"], True)
        self.assertIs(found["cleared"], True)
        self.assertIs(found["top"], True)
        self.assertEqual(found["topFitButton"], "Fit")

    def test_3d_run(self):
        report = self.report("run-3d", flags=self.SOFTWARE_GL)
        found = self.check_3d(report, ["run-3d"], ["model 3"])
        self.assertEqual([found["switches"], found["enabled"], found["note"]], [1, 1, False])
        self.assertEqual(report["checks"]["drones"], 4)
        self.assertEqual(report["checks"]["faults"], ["drone_failure"])
        self.assertEqual(len(found["views"]), 1)
        self.check_picture(found["views"][0])
        self.assertEqual(found["fitButton"], "Reset view")
        self.check_controls(found)

    def test_3d_compare(self):
        report = self.report("run-3d", compare="run-3d", flags=self.SOFTWARE_GL)
        found = self.check_3d(report, ["run-3d", "run-3d"], ["model 3", "model 3"])
        self.assertEqual([found["maps"], found["switches"], found["enabled"]], [2, 2, 2])
        self.assertEqual(len(found["views"]), 2)
        for view in found["views"]:
            self.check_picture(view)
        self.assertEqual(found["fitButton"], "Reset view")
        self.check_controls(found)

    def test_3d_next_to_a_flat_run(self):
        report = self.report("run-3d", compare="run", flags=self.SOFTWARE_GL)
        found = self.check_3d(report, ["run-3d", "run"], ["model 3", "model 2"])
        # Only the 3D run's map has the switch; the other stays as it was.
        self.assertEqual([found["maps"], found["switches"], found["enabled"]], [2, 1, 1])
        self.assertEqual(len(found["views"]), 1)
        self.check_picture(found["views"][0])
        self.assertEqual(found["fitButton"], "Fit")
        self.check_controls(found)

    def test_3d_imported_world(self):
        # A run whose scenario points at a world file (P2c): world.json beside the
        # run holds the visual mesh and the voxels, drawn behind the drones.
        report = self.report("run-world", flags=self.SOFTWARE_GL)
        found = self.check_3d(report, ["run-world"], ["model 3"])
        world = json.loads((FIXTURES / "run-world" / "world.json")
                           .read_text(encoding="utf-8"))
        mesh = world["visual"]["meshes"][0]
        grid = world["collision"]["voxels"]
        bits = base64.b64decode(grid["bits"])
        ny, nz = grid["ny"], grid["nz"]

        def solid(i, j, k):
            if not (0 <= i < grid["nx"] and 0 <= j < ny and 0 <= k < nz):
                return False
            n = (i * ny + j) * nz + k
            return bool(bits[n >> 3] >> (n & 7) & 1)
        faces = sum(
            not solid(i + di, j + dj, k + dk)
            for i in range(grid["nx"]) for j in range(ny) for k in range(nz)
            if solid(i, j, k)
            for di, dj, dk in ((1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0), (0, 0, 1),
                               (0, 0, -1)))
        self.assertGreater(faces, 0)
        view = found["views"][0]
        self.assertEqual(view["worldTriangles"], len(mesh["indices"]) // 3)
        self.assertEqual(view["voxelFaces"], faces)
        self.assertEqual(view["glError"], 0)
        self.assertIs(view["painted"], True)

    def test_3d_world_with_voxels_only_draws_the_cells(self):
        # run-world-voxels is run-world without the visual mesh.
        report = self.report("run-world-voxels", flags=self.SOFTWARE_GL)
        found = self.check_3d(report, ["run-world-voxels"], ["model 3"])
        view = found["views"][0]
        self.assertGreater(view["voxelFaces"], 0)
        self.assertEqual(view["worldTriangles"], view["voxelFaces"] * 2)
        self.assertEqual(view["glError"], 0)
        self.assertIs(view["painted"], True)

    def test_3d_run_without_webgl2(self):
        report = self.report("run-3d", flags=("--disable-3d-apis",))
        found = self.check_3d(report, ["run-3d"], ["model 3"])
        self.assertEqual([found["switches"], found["enabled"], found["note"]], [1, 0, True])
        self.assertEqual(found["views"], [])
        self.assertIs(found["top"], True)

    def test_errors_are_reported(self):
        report = self.report("no-such-folder")
        self.assertIsNone(report["loaded"])
        self.assertTrue(any("404" in e for e in report["errors"]), report["errors"])


if __name__ == "__main__":
    unittest.main()

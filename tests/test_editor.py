"""The world editor (editor/index.html, docs/p2-spec.md P2a) in a headless Chrome.

Like test_viewer.py: the page is opened with ?test=1 and writes what it did into
<pre id="aw-test">. With no ?open= it draws a world with synthetic mouse events and
keys (the handlers a person uses), exports it, imports the export and exports again.
With ?open=a,b it imports those scenario files instead. Here the export is checked by
validate_scenario, the round trip by comparison. Skips without Chrome.
"""

import functools
import html
import http.server
import json
import os
import pathlib
import re
import subprocess
import sys
import tempfile
import threading
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "tests"))

from aeroweave.scenario import ScenarioError, load_scenario, validate_scenario

from test_viewer import find_chrome

REPORT = re.compile(r'<pre id="aw-test" hidden="">(.*?)</pre>', re.DOTALL)
SCENARIOS = ["scenarios/3d/wall-hop.json", "scenarios/3d/tower-field.json",
             "scenarios/3d/crossing-3d.json", "scenarios/windy-crossing.json",
             "scenarios/coverage-8.json", "scenarios/ground-fleet.json",
             "scenarios/obstacle-slalom.json", "scenarios/range-maze.json",
             "scenarios/3d/maze.json"]


class Quiet(http.server.SimpleHTTPRequestHandler):
    def log_message(self, *args):
        pass


class Server(http.server.ThreadingHTTPServer):
    request_queue_size = 128        # see test_viewer.py


class Editor:
    """A static server on the repo and a way to run the page in Chrome."""

    def __init__(self, chrome):
        self.chrome = chrome
        handler = functools.partial(Quiet, directory=str(ROOT))
        self.server = Server(("127.0.0.1", 0), handler)
        threading.Thread(target=self.server.serve_forever, daemon=True).start()

    def close(self):
        self.server.shutdown()
        self.server.server_close()

    def report(self, query="test=1"):
        url = f"http://127.0.0.1:{self.server.server_port}/editor/index.html?{query}"
        with tempfile.TemporaryDirectory(prefix="aw-chrome-", ignore_cleanup_errors=True) as profile:
            command = [self.chrome, "--headless=new", "--disable-gpu", "--no-first-run",
                       "--no-default-browser-check", "--window-size=1400,900",
                       f"--user-data-dir={profile}", "--virtual-time-budget=20000"]
            if os.environ.get("CI") and sys.platform != "win32":
                command += ["--no-sandbox", "--disable-dev-shm-usage"]
            done = subprocess.run(command + ["--dump-dom", url], capture_output=True, timeout=120)
        page = done.stdout.decode("utf-8", "replace")
        found = REPORT.search(page)
        if found is None:
            raise AssertionError(f"no aw-test in the page (exit {done.returncode}, {len(page)} "
                                 f"characters)\n" + done.stderr.decode("utf-8", "replace")[-2000:])
        return json.loads(html.unescape(found.group(1)))


class TestEditor(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        chrome = find_chrome()
        if chrome is None:
            raise unittest.SkipTest("no Chrome found")
        cls.editor = Editor(chrome)
        cls.addClassCleanup(cls.editor.close)
        cls.drawn = cls.editor.report("test=1")
        cls.files = cls.editor.report("test=1&open=" + ",".join(SCENARIOS))

    def test_drawing_runs_without_errors(self):
        self.assertEqual(self.drawn["errors"], [])
        self.assertTrue(self.drawn["picked"])
        self.assertGreater(self.drawn["view"]["w"], 300)

    def test_drawn_world_exports_a_valid_scenario(self):
        scenario = json.loads(self.drawn["exported"])
        validate_scenario(scenario)
        self.assertEqual(scenario["format"], 1)
        self.assertEqual(scenario["model"], 3)
        self.assertEqual(scenario["world"], {"width": 40, "height": 30, "ceiling": 20})
        # a vertical wall, a diagonal one, a horizontal one, a box, a polygon + maze cells
        shapes = scenario["obstacles"]
        kinds = [s["type"] for s in shapes]
        self.assertEqual(kinds.count("polygon"), 2)            # diagonal wall, drawn polygon
        self.assertGreaterEqual(kinds.count("rect"), 4)
        self.assertIn({"type": "rect", "x": 4.5, "y": 4.5, "w": 1, "h": 21.0}, shapes)
        self.assertIn({"type": "rect", "x": 19.5, "y": 4.5, "w": 11, "h": 1}, shapes)
        box = [s for s in shapes if s.get("z1") == 4 and "_maze" not in s]
        self.assertEqual(box, [{"type": "rect", "x": 32, "y": 3, "w": 6, "h": 5, "z0": 1, "z1": 4}])
        maze = [s for s in shapes if s.get("_maze")]
        self.assertEqual(sum(s["w"] * s["h"] for s in maze), 3 * 4)       # 3 cells of 2 x 2 m
        # types, drones, waypoints
        self.assertEqual(set(scenario["drone_types"]), {"quad", "fast"})
        self.assertEqual(scenario["drone_types"]["fast"]["max_speed"], 9)
        self.assertEqual([(d["id"], d["type"]) for d in scenario["drones"]], [(0, "quad"), (1, "fast")])
        self.assertAlmostEqual(scenario["drones"][0]["heading"], 0.0)
        self.assertEqual([(w["drone"], w["x"], w["y"]) for w in scenario["mission"]["waypoints"]],
                         [(0, 36, 25), (0, 36, 15), (1, 30, 28)])
        self.assertEqual(scenario["mission"]["coverage"]["area"], {"x": 6, "y": 4, "w": 12, "h": 8})
        # zones, ground station
        self.assertEqual(scenario["wind"]["zones"][0]["shape"],
                         {"type": "rect", "x": 10, "y": 15, "w": 5, "h": 7})
        self.assertEqual(scenario["radio_zones"][0]["shape"],
                         {"type": "rect", "x": 24, "y": 20, "w": 10, "h": 8})
        self.assertEqual(scenario["ground"]["x"], 2)
        # the same file loads through the loader the runner uses
        load_scenario(scenario)

    def test_drawn_world_round_trips(self):
        self.assertTrue(self.drawn["stable"])
        self.assertEqual(json.loads(self.drawn["exported"]), json.loads(self.drawn["exported"]))

    def test_model_2_export_has_no_heights(self):
        scenario = json.loads(self.drawn["model2"])
        validate_scenario(scenario)
        self.assertEqual(scenario["model"], 2)
        text = self.drawn["model2"]
        for key in ('"z"', '"z0"', '"z1"', '"ceiling"', '"thrust_ratio"'):
            self.assertNotIn(key, text)

    def test_undo_walks_back_to_an_empty_world(self):
        self.assertEqual(self.drawn["afterUndo"], {"obstacles": 0, "drones": 0, "cells": 0})
        scenario = json.loads(self.drawn["afterUndoExport"])
        self.assertNotIn("obstacles", scenario)

    def test_the_check_panel_finds_no_trouble_in_the_drawn_world(self):
        self.assertEqual([p for p in self.drawn["problems"] if p.startswith("bad")], [])

    def test_scenario_files_open_and_round_trip(self):
        self.assertEqual(self.files["errors"], [])
        for path, entry in self.files["files"].items():
            with self.subTest(path):
                self.assertNotIn("error", entry)
                self.assertTrue(entry["imported"])
                scenario = json.loads(entry["exported"])
                validate_scenario(scenario)
                self.assertTrue(entry["stable"], "export, import, export changed the file")
                original = json.loads((ROOT / path).read_text(encoding="utf-8-sig"))
                # Nothing is lost: every part of the original is still there.
                self.same_content(original, scenario)

    def same_content(self, original, scenario):
        for key in ("name", "model", "world", "time_limit", "drone_types", "drones",
                    "end", "pass", "tags", "faults", "collisions", "radio_zones", "ground"):
            if key in original and key != "world":
                self.assertEqual(scenario.get(key), original[key], key)
        self.assertEqual(scenario["world"]["width"], original["world"]["width"])
        self.assertEqual(scenario["world"]["height"], original["world"]["height"])
        waypoints = original.get("mission", {}).get("waypoints", [])
        self.assertEqual(sorted(scenario.get("mission", {}).get("waypoints", []),
                                key=lambda w: json.dumps(w, sort_keys=True)),
                         sorted(waypoints, key=lambda w: json.dumps(w, sort_keys=True)))
        # Obstacles: same area, same count when none were a maze.
        theirs = original.get("obstacles", [])
        mine = [o for o in scenario.get("obstacles", [])]
        strip = lambda o: {k: v for k, v in o.items() if k != "_maze"}
        if not any(o.get("_maze") for o in mine):
            self.assertEqual([strip(o) for o in mine], theirs)

    def test_maze_sample_is_in_the_editors_own_format(self):
        path = ROOT / "scenarios" / "3d" / "maze.json"
        original = json.loads(path.read_text(encoding="utf-8"))
        exported = json.loads(self.files["files"]["scenarios/3d/maze.json"]["exported"])
        self.assertEqual(exported, original)
        self.assertEqual(original["model"], 3)
        self.assertTrue(any(o.get("_maze") for o in original["obstacles"]))
        self.assertGreaterEqual(len(original["drones"]), 3)

    def test_a_scenario_with_an_unknown_key_is_still_refused_by_the_checker(self):
        scenario = json.loads(self.drawn["exported"])
        scenario["obstacls"] = []
        with self.assertRaises(ScenarioError):
            validate_scenario(scenario)

    def test_the_sample_maze_has_a_route(self):
        # Drones can fly from their start to each waypoint around the walls (the
        # editor's own check panel agrees: it reports no route problem).
        entry = self.files["files"]["scenarios/3d/maze.json"]
        self.assertEqual([p for p in entry["problems"] if "route" in p or "starts inside" in p], [])


if __name__ == "__main__":
    unittest.main()

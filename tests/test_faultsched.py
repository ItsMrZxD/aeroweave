"""Fault schedules (docs/p5-spec.md, P5b)."""

import json
import pathlib
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (FaultSchedule, ScenarioError, fault, jam_window, load_scenario,
                       run, scenario_hash)
from go_to_waypoint import GoToWaypoint

SCENARIO = ROOT / "scenarios" / "one-drone-waypoint.json"


def schedule(**changes):
    given = {"faults": [fault("gps_dropout", 0, at=[2, 5], duration=1.5),
                        fault("motor_weak", 0, at=6, duration=3, strength=0.5)],
             "wind": {"steady": [1.5, -1.0], "gust_strength": 1.0}, "seed": 11}
    return FaultSchedule(**{**given, **changes})


class ScheduleTests(unittest.TestCase):
    def test_hash_is_stable_and_about_content(self):
        a = schedule()
        self.assertEqual(a.hash, schedule().hash)
        self.assertEqual(a, schedule(name="another name"))
        self.assertEqual(len({a, schedule(), schedule(seed=12)}), 2)
        self.assertNotEqual(a.hash, schedule(wind={"steady": [1.5, -1.1]}).hash)
        self.assertNotEqual(a.hash, schedule(wind=None).hash)
        whole = FaultSchedule([fault("gps_dropout", 0, at=2, duration=1)])
        real = FaultSchedule([fault("gps_dropout", 0, at=2.0, duration=1.0)])
        self.assertEqual(whole.hash, real.hash)

    def test_json_round_trip(self):
        a = schedule(name="rough", radio_zones=[
            {"shape": {"type": "rect", "x": 1, "y": 2, "w": 3, "h": 4}, "loss": 0.5}])
        with tempfile.TemporaryDirectory() as folder:
            path = pathlib.Path(folder) / "s.json"
            a.save(path)
            b = FaultSchedule.load(path)
        self.assertEqual((b, b.hash, b.name), (a, a.hash, "rough"))
        self.assertEqual(FaultSchedule.from_dict(json.loads(json.dumps(a.to_dict()))), a)

    def test_cannot_be_changed_from_outside(self):
        term = fault("gps_dropout", 0, at=[2, 5])
        a = FaultSchedule([term])
        before = a.hash
        term["at"][0] = 4
        a.faults[0]["drone"] = 7
        a.resolve(1)
        self.assertEqual((a.hash, a.faults[0]["drone"]), (before, 0))

    def test_windows_are_seeded(self):
        a = schedule()
        self.assertEqual(a.resolve(3), schedule().resolve(3))
        self.assertNotEqual(a.resolve(3)[0]["at"], a.resolve(4)[0]["at"])
        self.assertNotEqual(a.resolve(3)[0]["at"], schedule(seed=12).resolve(3)[0]["at"])
        self.assertTrue(all(2 <= a.resolve(s)[0]["at"] <= 5 for s in range(50)))
        self.assertEqual(a.resolve(3)[1]["at"], 6.0)

    def test_removing_a_term_does_not_move_the_others(self):
        first = fault("gps_dropout", 0, at=[1, 9])
        second = fault("gps_noise", 0, at=[1, 9])
        both = FaultSchedule([first, second], seed=2).resolve(5)
        self.assertEqual(FaultSchedule([second], seed=2).resolve(5), both[1:])
        twins = FaultSchedule([first, first], seed=2).resolve(5)
        self.assertNotEqual(twins[0]["at"], twins[1]["at"])

    def test_jam_window_is_a_radio_loss_fault(self):
        self.assertEqual(jam_window(4, 2, 0.8),
                         {"fault": "radio_loss", "drone": "all", "at": 4,
                          "duration": 2, "strength": 0.8})

    def test_bad_input_is_refused(self):
        for faults in ([fault("gps_dropot", 0, at=1)], [fault("gps_dropout", 0)],
                       [fault("gps_dropout", 0, at=1, chance_per_s=1)],
                       [fault("gps_dropout", 0, at=[5, 2])],
                       [fault("gps_dropout", "some", at=1)],
                       [{"fault": "gps_dropout", "drone": 0, "at": 1, "until": 2}]):
            with self.assertRaises(ScenarioError, msg=faults):
                FaultSchedule(faults)
        with self.assertRaises(ScenarioError):
            FaultSchedule(wind={"stedy": [1, 1]})
        with self.assertRaises(ScenarioError):
            FaultSchedule.from_dict({"fault": []})


class ApplyTests(unittest.TestCase):
    def test_apply_adds_and_leaves_the_original(self):
        base = load_scenario(SCENARIO)
        base["faults"] = [{"fault": "gps_noise", "drone": 0, "at": 1}]
        base["wind"] = {"steady": [9, 9], "gust_time": 2}
        before = scenario_hash(base)
        result = schedule().apply(base, seed=1)
        self.assertEqual(scenario_hash(base), before)
        self.assertEqual([f["fault"] for f in result["faults"]],
                         ["gps_noise", "gps_dropout", "motor_weak"])
        self.assertEqual(result["wind"], {"steady": [1.5, -1.0], "gust_strength": 1.0,
                                          "gust_time": 2})
        self.assertEqual(result["_fault_schedule"],
                         {"sha256": schedule().hash, "seed": 1})
        with self.assertRaises(ScenarioError):
            schedule().apply(result)

    def test_replay_is_byte_identical_and_the_faults_happen(self):
        with tempfile.TemporaryDirectory() as folder:
            def files(seed, name):
                r = run(schedule().apply(SCENARIO, seed), GoToWaypoint, seed,
                        runs_dir=folder, name=name)
                return ((r.path / "frames.jsonl").read_bytes(),
                        (r.path / "events.jsonl").read_bytes(), r.metrics["faults"])

            first, again = files(0, "a"), files(0, "b")
            self.assertEqual(first, again)
            self.assertEqual(first[2], {"gps_dropout": 1, "motor_weak": 1})
            self.assertNotEqual(files(1, "c")[0], first[0])

    def test_an_empty_schedule_changes_no_frame(self):
        with tempfile.TemporaryDirectory() as folder:
            frames = [(run(s, GoToWaypoint, 0, runs_dir=folder).path
                       / "frames.jsonl").read_bytes()
                      for s in (SCENARIO, FaultSchedule().apply(SCENARIO))]
        self.assertEqual(frames[0], frames[1])


if __name__ == "__main__":
    unittest.main()

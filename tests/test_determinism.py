"""Determinism qualification (docs/p5-spec.md, P5b)."""

import json
import pathlib
import random
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import (Command, FaultSchedule, FleetController, Rerun, ToyEngine,
                       StraightApproach, TeamDefender, TeamRunner, classify,
                       qualify, qualify_runs)

import determinism_proof as proof
from go_to_waypoint import GoToWaypoint

SCENARIO = proof.SCENARIO
SINGLE = str(ROOT / "scenarios" / "defense" / "single.json")


def rerun(frames=b'{"t":0.0}\n', verdict="pass", **metrics):
    return Rerun({"frames.jsonl": frames}, verdict, metrics)


class ClassifyTests(unittest.TestCase):
    def test_levels(self):
        same = rerun(steps=3)
        self.assertEqual(classify([same, rerun(steps=3)]), ("D0", None, ()))
        level, where, names = classify([same, rerun(b'{"t":0.5}\n', steps=3)])
        self.assertEqual((level, where, names),
                         ("D1", "frames.jsonl line 1 (t=0.000)", ()))
        self.assertEqual(classify([same, same, rerun(steps=4)])[::2], ("D2", ("steps",)))
        self.assertEqual(classify([same, rerun(verdict="fail", steps=3)])[::2],
                         ("D2", ("verdict",)))

    def test_a_shorter_or_missing_trace(self):
        where = classify([rerun(), rerun(b'{"t":0.0}\n{"t":1.0}\n')])[1]
        self.assertIn("1 lines in one rerun and 2", where)
        self.assertIn("missing", classify([rerun(), Rerun({}, "pass", {})])[1])

    def test_needs_two(self):
        with self.assertRaises(ValueError):
            classify([rerun()])


class QualifyTests(unittest.TestCase):
    def test_native_controller_is_d0(self):
        q = qualify(SCENARIO, GoToWaypoint, proof.SCHEDULE, 0, repeats=3)
        self.assertEqual((q.level, q.flags, q.paired_testing), ("D0", (), True))
        self.assertEqual(len(set(q.trace_hashes)), 1)
        self.assertEqual(q.schedule_sha256, proof.SCHEDULE.hash)
        self.assertEqual(len(q.scenario_sha256), 64)
        self.assertEqual(q.fingerprint["api_version"], 11)
        self.assertEqual(len(q.fingerprint["engine_binary_sha256"]), 64)
        self.assertNotIn(str(pathlib.Path.home()), json.dumps(q.to_dict()))

    def test_clock_and_global_random_are_d2_and_flagged(self):
        clock = qualify(SCENARIO, proof.ClockController, repeats=2)
        self.assertEqual((clock.level, clock.flags), ("D2", ("stochastic",)))
        self.assertFalse(clock.paired_testing)
        self.assertIn("frames.jsonl", clock.first_divergence)
        rand = qualify(SCENARIO, proof.GlobalRandomController, repeats=2)
        self.assertEqual((rand.level, rand.flags), ("D2", ("stochastic", "global_random")))

    def test_same_result_in_other_bytes_is_d1(self):
        q = qualify(SCENARIO, proof.ClockNoteController, repeats=2, record_notes=True)
        self.assertEqual((q.level, q.flags, q.paired_testing),
                         ("D1", ("trace_differs",), True))

    def test_a_fleet_instance_starts_fresh_each_time(self):
        class Counting(FleetController):
            steps = 0

            def step(self, observations):
                self.steps += 1
                return {i: Command.velocity(1.0 if self.steps < 50 else -1.0, 0.0)
                        for i in observations}

        controller = Counting()
        q = qualify(SCENARIO, controller, repeats=2)
        self.assertEqual((q.level, controller.steps), ("D0", 0))

    def test_private_generator_is_d0(self):
        class Seeded(GoToWaypoint):
            def reset(self, drone_id, info):
                super().reset(drone_id, info)
                self.rng = info["rng"]

            def step(self, obs):
                command = super().step(obs)
                return Command.velocity(command.a * self.rng.random(), command.b)

        before = random.getstate()
        self.assertEqual(qualify(SCENARIO, Seeded, repeats=2).level, "D0")
        self.assertEqual(random.getstate(), before)

    def test_other_engine_is_fingerprinted(self):
        q = qualify(SCENARIO, GoToWaypoint, repeats=2, engine=ToyEngine())
        self.assertEqual((q.level, q.fingerprint["engine"]), ("D0", "toy"))
        self.assertIsNone(q.fingerprint["engine_binary_sha256"])

    def test_runs_are_kept_only_if_asked(self):
        with tempfile.TemporaryDirectory() as folder:
            qualify(SCENARIO, GoToWaypoint, repeats=2, runs_dir=folder)
            self.assertEqual(sorted(p.name for p in pathlib.Path(folder).iterdir()),
                             ["rerun-0", "rerun-1"])

    def test_recording_arguments_are_refused(self):
        # qualify() owns the recording options (its reruns must be comparable), so
        # passing them through is an error, not a silent override.
        for bad, value in (("record", True), ("record_every", 2), ("name", "x"),
                           ("compute_budget_ms", 5.0), ("timeout_s", 1.0)):
            with self.assertRaises(ValueError):
                qualify(SCENARIO, GoToWaypoint, repeats=2, **{bad: value})


class QualifyRunsTests(unittest.TestCase):
    """qualify_runs(), the entry point for anything that runs itself, e.g. the P4
    TeamRunner/defense pipeline. The built-in defender is deterministic (P4d), so it
    qualifies for paired testing; the TeamResult is unwrapped to its RunResult."""

    def test_team_runner_qualifies_and_unwraps(self):
        def run_once(seed, **fixed):
            d = TeamDefender()                      # fresh controllers + hook each call
            return TeamRunner({"defender": d.factory,
                               "intruder": lambda: StraightApproach(speed=5.0)}).run(
                SINGLE, seed=seed, hooks=[d], **fixed)

        q = qualify_runs(run_once, repeats=2, seed=0)
        self.assertIn(q.level, ("D0", "D1"))        # deterministic, trace may vary
        self.assertTrue(q.paired_testing)
        self.assertEqual(len(q.trace_hashes), 2)
        self.assertEqual(len(q.scenario_sha256), 64)

    def test_qualify_runs_needs_two_repeats(self):
        with self.assertRaises(ValueError):
            qualify_runs(lambda seed, **k: None, repeats=1)

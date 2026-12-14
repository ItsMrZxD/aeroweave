"""Tidy-up 1, part B (docs/tidy-1-spec.md): the gps_noisy factor and the
experiment key record_every."""

import json
import pathlib
import random
import unittest
from dataclasses import replace

from test_m6 import Base, Closing, factors, head_on, present, scenario

from aeroweave import experiment
from aeroweave.cengine import DEFAULT_DLL
from aeroweave.explain import CAUSES, FACTORS, PRIORITY, primary_cause
from aeroweave.types import OBS_POSITION

ROOT = pathlib.Path(__file__).resolve().parents[1]


def noisy(sigma, seed=3, drone=0, change=None):
    """A sense tamper: white GPS noise of sigma m per axis on one drone."""
    chance = random.Random(seed)

    def sense(step, observations):
        made = []
        for o in observations:
            if o.drone_id == drone:
                o = replace(o, x=o.x + chance.gauss(0, sigma),
                            y=o.y + chance.gauss(0, sigma))
                if change:
                    o = change(step, o)
            made.append(o)
        return made
    return sense


class TestGpsNoisy(Base):
    def crash(self, sense, sensors=None):
        sc = scenario(((10, 10), (20.05, 10)), control_hz=50, sensors=sensors)
        return self.failure(self.run_it(sc, Closing, head_on(175, sense=sense)))

    def test_noise_the_mean_misses(self):
        failure = self.crash(noisy(1.5))
        found = factors(failure)["gps_noisy"]
        self.assertEqual(failure["primary"], "gps_noisy")
        self.assertEqual(present(failure), ["gps_noisy"])
        self.assertTrue(1.0 < found["value"] < 2.5, found)
        self.assertIn("scattered by", failure["summary"])

    def test_nominal_noise_is_not_noisy(self):
        self.assertNotIn("gps_noisy", present(self.crash(noisy(0.5))))
        # The same errors are nothing to a sensor that is that noisy anyway.
        self.assertNotIn("gps_noisy", present(
            self.crash(noisy(1.5), {"position_noise": 1.5})))

    def test_a_noise_free_sensor_has_a_floor(self):
        exact = {"position_noise": 0}
        self.assertNotIn("gps_noisy", present(self.crash(noisy(0.03), exact)))
        self.assertIn("gps_noisy", present(self.crash(noisy(0.3), exact)))

    def test_a_steady_offset_is_not_noise(self):
        def sense(step, observations):
            return [replace(o, x=o.x + 5) if o.drone_id == 0 else o
                    for o in observations]

        failure = self.crash(sense)
        self.assertEqual(failure["primary"], "gps_error")
        self.assertNotIn("gps_noisy", present(failure))

    def test_stale_readings_do_not_count(self):
        def every_other(step, o):
            if step % 2:
                return replace(o, flags=o.flags & ~OBS_POSITION, x=99.0, y=99.0)
            return o

        failure = self.crash(noisy(0.5, change=every_other))
        self.assertNotIn("gps_noisy", present(failure))

    def test_too_few_readings_say_nothing(self):
        def four_a_second(step, o):
            if step % 13:
                return replace(o, flags=o.flags & ~OBS_POSITION)
            return o

        failure = self.crash(noisy(3.0, change=four_a_second), {"position_rate": 4})
        self.assertEqual(factors(failure)["gps_noisy"]["value"], 0.0)

    def test_normal_windows_use_the_same_check(self):
        sc = scenario(tuple((10 + 20 * i, 10) for i in range(4)), control_hz=50)
        result = self.run_it(sc, engine=head_on(175, sense=noisy(2.0, drone=2)))
        self.assertTrue(result.normal_windows)
        for w in result.normal_windows:
            self.assertEqual("gps_noisy" in w["factors"], w["drone"] == 2, w)

    def test_ranking_and_rates(self):
        self.assertEqual(PRIORITY.index("gps_noisy"), PRIORITY.index("gps_error") + 1)
        self.assertIn("gps_noisy", CAUSES)
        self.assertEqual(primary_cause({"gps_noisy", "fault_active"}), "gps_noisy")
        line = {"failures": [{"primary": "gps_noisy", "factors": ["gps_noisy"]}],
                "normal_windows": [{"factors": []}]}
        why = experiment.why([line])
        self.assertEqual(list(why["factor_rates"]), list(FACTORS))
        self.assertEqual(why["factor_rates"]["gps_noisy"]["failures"], 1.0)
        self.assertEqual(list(why["primary"]), ["gps_noisy"])

    def test_the_viewer_knows_every_cause(self):
        text = (ROOT / "viewer" / "index.html").read_text(encoding="utf-8")
        listed = text.split("const CAUSES = [", 1)[1].split("]", 1)[0]
        for name in CAUSES:
            self.assertIn(f'"{name}"', listed)


class TestRecordEvery(Base):
    def definition(self, **changes):
        path = self.temp / "sc.json"
        path.write_text(json.dumps(scenario(((10, 10),), time_limit=2)),
                        encoding="utf-8")
        return {"format": 1, "name": "thin", "scenarios": [str(path)], "seeds": [1],
                "controllers": [{"name": "go", "file": "examples/go_to_waypoint.py",
                                 "class": "GoToWaypoint"}], "record": "all",
                **changes}

    def test_default_and_mistakes(self):
        loaded = experiment.load_definition(self.definition())
        self.assertEqual(loaded["record_every"], 1)
        self.assertEqual(experiment.make_jobs(loaded)[0]["record_every"], 1)
        for bad in (0, -1, 1.5, True, None, "2"):
            with self.assertRaisesRegex(experiment.ExperimentError, "record_every"):
                experiment.load_definition(self.definition(record_every=bad))

    def test_it_reaches_the_runner(self):
        seen = []

        def spy(*args, **kw):
            seen.append(kw["record_every"])
            raise RuntimeError("enough")

        original, experiment.run = experiment.run, spy
        self.addCleanup(setattr, experiment, "run", original)
        for changes in ({}, {"record_every": 7}):
            (job,) = experiment.make_jobs(
                experiment.load_definition(self.definition(**changes)))
            experiment.run_job(job, str(self.runs))
        self.assertEqual(seen, [1, 7])

    @unittest.skipUnless(DEFAULT_DLL.exists(), "no engine DLL")
    def test_fewer_frames_same_results_and_black_box(self):
        def go(**changes):
            definition = {"format": 1, "name": "thin", "seeds": [1], "record": "all",
                          "scenarios": ["scenarios/swarm-crossing.json"],
                          "controllers": [{"name": "go", "class": "GoToWaypoint",
                                           "file": "examples/go_to_waypoint.py"}],
                          **changes}
            (job,) = experiment.make_jobs(experiment.load_definition(definition))
            runs = self.runs / str(len(changes))
            line = experiment.run_job(job, str(runs))
            self.assertIsNone(line["error"])
            (folder,) = runs.iterdir()
            box = {p.name: p.read_bytes() for p in (folder / "blackbox").iterdir()}
            frames = (folder / "frames.jsonl").read_bytes().splitlines()
            return line, box, frames

        full, full_box, frames = go()
        thin, thin_box, few = go(record_every=10)
        self.assertEqual(full["failures"], thin["failures"])
        self.assertTrue(full_box)
        self.assertEqual(full_box, thin_box)
        self.assertEqual(few[:-1], frames[::10][:len(few) - 1])
        self.assertEqual(few[-1], frames[-1])


if __name__ == "__main__":
    unittest.main()

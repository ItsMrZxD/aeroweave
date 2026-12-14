"""P3c (docs/p3-spec.md): train a pilot, save it, load it, fly it. Needs the engine DLL
(build it first: build.ps1). The committed pilot is flown in full; training is only
tried on a tiny budget (the real run is examples/train_pilot.py, a few minutes)."""

import json
import pathlib
import random
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples", "tools"):
    sys.path.insert(0, str(ROOT / folder))

import train_pilot
from aeroweave import AeroEnv, run
from load_policy import Policy, as_controller, load_policy, save_policy

COURSE = ROOT / "scenarios" / "3d" / "pilot-course.json"
SAVED = ROOT / "models" / "pilot-course.json"


def random_policy(seed, hidden):
    n_in, n_out, in_scale, out_scale, env = train_pilot.policy_setup(COURSE)
    sizes = Policy.sizes(n_in, hidden, n_out)
    rng = random.Random(seed)
    flat = [rng.gauss(0, 0.5) for _ in range(Policy.flat_length(sizes))]
    return Policy.from_flat(flat, sizes, in_scale, out_scale, env, name="t")


class SaveLoad(unittest.TestCase):
    def test_round_trip_is_exact(self):
        rng = random.Random(3)
        for hidden in (0, 5):
            policy = random_policy(hidden + 1, hidden)
            with tempfile.TemporaryDirectory() as folder:
                path = save_policy(policy, pathlib.Path(folder) / "p.json")
                loaded = load_policy(path)
            self.assertEqual(loaded.to_dict(), policy.to_dict())
            self.assertEqual(loaded.flat(), policy.flat())
            for _ in range(5):
                obs = [rng.uniform(-1, 20) for _ in range(len(policy.input_scale))]
                self.assertEqual(loaded(obs), policy(obs))

    def test_policy_is_plain_json_and_bounded(self):
        data = random_policy(1, 0).to_dict()
        self.assertEqual(json.loads(json.dumps(data)), data)
        action = random_policy(1, 3)([100.0] * 12)
        for a, s in zip(action, random_policy(1, 3).output_scale):
            self.assertLessEqual(abs(a), s + 1e-9)

    def test_bad_files_are_refused(self):
        with self.assertRaises(ValueError):
            from load_policy import policy_from_dict
            policy_from_dict({"kind": "something else", "format": 1})
        with self.assertRaises(ValueError):
            random_policy(1, 0)([0.0] * 5)      # wrong observation length


class SavedPilot(unittest.TestCase):
    def test_saved_pilot_flies_the_course_through_run(self):
        policy = load_policy(SAVED)
        for seed in (0, 1, 2):
            result = run(COURSE, as_controller(policy), seed=seed, record=False)
            self.assertEqual(result.verdict, "pass", result.metrics["failed_rules"])
            self.assertEqual(result.metrics["waypoints_reached"], 1)
            self.assertEqual(result.metrics["collisions"], 0)

    def test_env_loop_and_run_agree(self):
        policy = load_policy(SAVED)
        env = AeroEnv(COURSE, observe=policy.env["observe"],
                      k_neighbours=policy.env["k_neighbours"])
        obs, _ = env.reset(seed=4)
        while True:
            obs, _, terminated, truncated, info = env.step(policy(obs))
            if terminated or truncated:
                break
        result = run(COURSE, as_controller(policy), seed=4, record=False)
        self.assertEqual(result.metrics["steps"], info["metrics"]["steps"])
        self.assertEqual(result.metrics["waypoints_reached"],
                         info["metrics"]["waypoints_reached"])


class Training(unittest.TestCase):
    def test_short_training_learns_and_is_repeatable(self):
        kwargs = dict(hidden=0, pop=16, generations=5, seed=0)
        policy, history = train_pilot.train(COURSE, **kwargs)
        self.assertEqual(len(history), 5)
        self.assertGreater(history[-1]["elite"], history[0]["elite"] + 1.0)
        again, history_again = train_pilot.train(COURSE, **kwargs)
        self.assertEqual(again.flat(), policy.flat())
        self.assertEqual([h["mean"] for h in history], [h["mean"] for h in history_again])
        self.assertEqual(policy.scenario, "scenarios/3d/pilot-course.json")


if __name__ == "__main__":
    unittest.main()

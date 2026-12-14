"""P3a (docs/p3-spec.md): the training environment, AeroEnv, its spaces and
PolicyController. Needs the engine DLL (build it first: build.ps1)."""

import copy
import json
import math
import pathlib
import random
import sys
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples"):
    sys.path.insert(0, str(ROOT / folder))

import env_proof
from aeroweave import (AeroEnv, Box, Discrete, PolicyController, default_reward,
                       gymnasium_env, register_gymnasium, run)
from aeroweave.env import DISCRETE_MOVES

try:
    import gymnasium  # noqa: F401
    HAVE_GYM = True
except ImportError:
    HAVE_GYM = False


def scenario(**changes):
    return env_proof.simple_scenario(**changes)


def rollout(env, seed, actions):
    """Play fixed actions until the episode ends: the whole trace as plain data."""
    obs, _ = env.reset(seed=seed)
    trace = [obs]
    for action in actions:
        obs, reward, terminated, truncated, _ = env.step(action)
        trace.append((obs, reward, terminated, truncated))
        if terminated or truncated:
            break
    return trace


class SpaceTests(unittest.TestCase):
    def test_box(self):
        box = Box((-1, 0, 2), (1, 5, 2))
        self.assertEqual(box.shape, (3,))
        rng = random.Random(0)
        for _ in range(50):
            self.assertTrue(box.contains(box.sample(rng)))
        self.assertFalse(box.contains((0, 6, 2)))
        self.assertFalse(box.contains((0, 1)))
        self.assertFalse(box.contains(5))
        self.assertFalse(box.contains((0, True, 2)))

    def test_box_scalar_bounds_need_a_shape(self):
        self.assertEqual(Box(-1, 1, (4,)).shape, (4,))
        with self.assertRaises(ValueError):
            Box(-1, 1)
        with self.assertRaises(ValueError):
            Box((2,), (1,))

    def test_unbounded_box_samples_finite_numbers(self):
        box = Box(-math.inf, math.inf, (5,))
        self.assertTrue(all(math.isfinite(v) for v in box.sample(random.Random(1))))
        self.assertTrue(box.contains((0, 1e9, -1e9, 3, 4)))

    def test_discrete(self):
        d = Discrete(4)
        rng = random.Random(0)
        self.assertTrue(all(d.contains(d.sample(rng)) for _ in range(30)))
        self.assertFalse(d.contains(4))
        self.assertFalse(d.contains(-1))
        self.assertFalse(d.contains(1.0))
        self.assertFalse(d.contains(True))
        self.assertEqual(d.shape, ())
        with self.assertRaises(ValueError):
            Discrete(0)


class EnvTests(unittest.TestCase):
    def test_observation_layout(self):
        env = AeroEnv(scenario())
        obs, info = env.reset()
        # own 9 + goal 4 + 8 beams + 3 neighbours * 6
        self.assertEqual(len(obs), 9 + 4 + 8 + 18)
        self.assertEqual(env.observation_space.shape, (len(obs),))
        self.assertTrue(env.observation_space.contains(obs))
        raw = info["obs"]
        self.assertEqual(obs[:3], (raw.x, raw.y, raw.z))
        self.assertEqual(obs[6:9], (raw.heading, raw.altitude, 0.0))
        ux, uy, uz, dist = obs[9:13]
        self.assertAlmostEqual(math.sqrt(ux * ux + uy * uy + uz * uz), 1.0)
        self.assertAlmostEqual(dist, math.hypot(45 - raw.x, 20 - raw.y)
                               if abs(raw.z - 5) < 1e-9 else
                               math.dist((45, 20, 5), (raw.x, raw.y, raw.z)), places=6)
        self.assertGreater(ux, 0.9)                                  # the goal is ahead
        # one neighbour (drone 1) is within 10 m; the other two slots are zero padding
        self.assertEqual(obs[-12:], (0.0,) * 12)
        self.assertNotEqual(obs[-18:-12], (0.0,) * 6)
        self.assertTrue(all(isinstance(v, float) for v in obs))

    def test_observe_groups(self):
        env = AeroEnv(scenario(), observe=("goal", "own"), k_neighbours=0)
        obs, _ = env.reset()
        self.assertEqual(len(obs), 9 + 4)
        env = AeroEnv(scenario(), observe=("goal", "ranges"))
        self.assertEqual(len(env.reset()[0]), 12)
        with self.assertRaises(ValueError):
            AeroEnv(scenario(), observe=("nope",))
        with self.assertRaises(ValueError):
            AeroEnv(scenario(), observe=())

    def test_no_range_sensor_means_no_beams(self):
        s = scenario()
        del s["drone_types"]["quad"]["sensors"]["range"]
        self.assertEqual(len(AeroEnv(s).reset()[0]), 9 + 4 + 18)

    def test_action_space_and_clamp(self):
        env = AeroEnv(scenario())
        self.assertEqual(env.action_space.shape, (3,))
        self.assertEqual(env.action_space.low, (-5.0, -5.0, -2.0))
        self.assertEqual(env.action_space.high, (5.0, 5.0, 3.0))
        env.reset(seed=3)
        a = env.step((1000.0, -1000.0, 1000.0))[0]
        env.reset(seed=3)
        b = env.step((5.0, -5.0, 3.0))[0]
        self.assertEqual(a, b)
        with self.assertRaises(ValueError):
            env.step((1.0, 2.0))
        with self.assertRaises(ValueError):
            env.step((1.0, float("nan"), 0.0))

    def test_discrete_actions(self):
        env = AeroEnv(scenario(), action="discrete")
        self.assertEqual(env.action_space.n, len(DISCRETE_MOVES))
        env.reset(seed=1)
        for _ in range(100):
            obs, *_ = env.step(1)                     # +x
        self.assertGreater(obs[3], 1.5)               # vx towards 0.5 * max_speed
        with self.assertRaises(ValueError):
            env.step(99)
        with self.assertRaises(ValueError):
            env.step((1.0, 0.0, 0.0))

    def test_random_episodes_and_determinism(self):
        env = AeroEnv(scenario(time_limit=6))
        for seed in (1, 2):
            rng = random.Random(seed)
            actions = [env.action_space.sample(rng) for _ in range(1000)]
            first = rollout(env, seed, actions)
            second = rollout(env, seed, actions)
            self.assertEqual(first, second)
            self.assertEqual(len(first) - 1, 300)           # 6 s at 50 Hz, then truncated
            self.assertTrue(first[-1][3])
            self.assertFalse(first[-1][2])
        # another seed: other sensor noise
        self.assertNotEqual(rollout(env, 1, actions)[1], rollout(env, 2, actions)[1])

    def test_reset_without_seed_goes_on_to_the_next_episode(self):
        env = AeroEnv(scenario(), seed=4)
        first = env.reset()[0]
        again = env.reset()[0]
        self.assertNotEqual(first, again)               # seed 4, then seed 5
        self.assertEqual(env.reset(seed=4)[0], first)
        self.assertEqual(AeroEnv(scenario(), seed=5).reset()[0], again)

    def test_hand_policy_reaches_the_goal(self):
        env = AeroEnv(scenario())
        steps, total, info, _ = env_proof.episode(env, 0, env_proof.go_to_goal)
        self.assertTrue(info["terminated"])
        self.assertFalse(info["truncated"])
        self.assertEqual(info["metrics"]["waypoints_reached"], 1)
        self.assertEqual(info["metrics"]["collisions"], 0)
        self.assertGreater(total, 50)                    # the bonus plus the progress
        self.assertLess(steps, 700)
        with self.assertRaises(RuntimeError):            # the episode is over
            env.step((0, 0, 0))
        self.assertEqual(len(env.reset()[0]), env.observation_space.shape[0])

    def test_time_limit_truncates(self):
        env = AeroEnv(scenario(time_limit=1))
        env.reset()
        for i in range(50):
            _, _, terminated, truncated, info = env.step((0, 0, 0))
            self.assertEqual(truncated, i == 49)
            self.assertFalse(terminated)
        self.assertEqual(info["metrics"]["end_reason"], "time_limit")

    def test_crash_terminates_with_the_penalty(self):
        s = scenario(obstacles=[{"type": "rect", "x": 20, "y": 10, "w": 4, "h": 20}])
        env = AeroEnv(s)
        env.reset(seed=1)
        total, info = 0.0, None
        for _ in range(1500):
            _, reward, terminated, truncated, info = env.step((5.0, 0.0, 0.0))
            total += reward
            if terminated or truncated:
                break
        self.assertTrue(info["crashed"])
        self.assertTrue(info["terminated"])
        self.assertEqual(info["metrics"]["waypoints_reached"], 0)
        self.assertGreaterEqual(info["metrics"]["collisions"], 1)
        self.assertLess(reward, -90)

    def test_custom_reward_hook_gets_the_step_info(self):
        seen = []

        def reward(info):
            seen.append(info)
            return 7.5

        env = AeroEnv(scenario(), reward=reward)
        env.reset()
        _, r, *_ = env.step((1.0, 0.0, 0.0))
        self.assertEqual(r, 7.5)
        info = seen[0]
        for key in ("obs", "truth", "events", "time", "dt", "reached", "progress",
                    "goal_distance", "crashed", "terminated", "truncated"):
            self.assertIn(key, info)
        self.assertAlmostEqual(info["time"], 0.02)
        self.assertAlmostEqual(info["dt"], 0.02)

    def test_default_reward_terms(self):
        base = {"progress": 0.0, "reached": 0, "crashed": False}
        self.assertLess(default_reward(base), 0)                        # time costs
        self.assertGreater(default_reward({**base, "progress": 0.2}), default_reward(base))
        self.assertGreater(default_reward({**base, "reached": 1}), 10)
        self.assertLess(default_reward({**base, "crashed": True}), -50)

    def test_other_drone_can_be_the_learner(self):
        s = scenario()
        s["mission"]["waypoints"].append({"drone": 1, "x": 12.0, "y": 36.0, "z": 5.0,
                                          "radius": 1.5})
        env = AeroEnv(s, drone=1)
        env.reset()
        for _ in range(300):
            obs, _, terminated, _, info = env.step((0.0, 4.0, 0.0))
            if terminated:
                break
        self.assertTrue(terminated)
        self.assertEqual(info["metrics"]["waypoints_reached"], 1)
        with self.assertRaises(ValueError):
            AeroEnv(s, drone=9)

    def test_needs_a_model_3_scenario(self):
        s = scenario()
        s["model"] = 2
        s["world"].pop("ceiling")
        for d in s["drones"]:
            d.pop("z")
        for w in s["mission"]["waypoints"]:
            w.pop("z")
        s["drone_types"]["quad"].pop("baro_noise")
        with self.assertRaises(ValueError):
            AeroEnv(s)

    def test_render_writes_a_run_folder(self):
        with tempfile.TemporaryDirectory() as runs:
            env = AeroEnv(scenario(), render_mode="run", runs_dir=runs)
            self.assertIsNone(AeroEnv(scenario()).render())
            env.reset(seed=2)
            steps = 0
            for _ in range(40):
                env.step((2.0, 0.0, 0.0))
                steps += 1
            path = env.render()
            frames = [json.loads(line) for line in
                      (path / "frames.jsonl").read_text(encoding="utf-8").splitlines()]
            self.assertEqual(len(frames), steps + 1)
            self.assertEqual(len(frames[0]["truth"]), 2)
            self.assertEqual(len(frames[0]["truth"][0]), 10)        # 3D rows
            meta = json.loads((path / "meta.json").read_text(encoding="utf-8"))
            self.assertEqual((meta["model"], meta["dims"], meta["seed"]), (3, 3, 2))
            self.assertTrue((path / "metrics.json").exists())
            self.assertTrue((path / "events.jsonl").exists())
            env.close()

    def test_close(self):
        env = AeroEnv(scenario())
        env.reset()
        env.close()
        with self.assertRaises(RuntimeError):
            env.step((0, 0, 0))
        env.close()


class PolicyControllerTests(unittest.TestCase):
    def test_flies_like_the_env(self):
        s = scenario()
        env = AeroEnv(s)
        steps, _, info, _ = env_proof.episode(env, 0, env_proof.go_to_goal)
        with tempfile.TemporaryDirectory() as runs:
            result = run(s, lambda: PolicyController(env_proof.go_to_goal), seed=0,
                         runs_dir=runs, record_obs=True)
            frames = [json.loads(line) for line in
                      (result.path / "frames.jsonl").read_text(encoding="utf-8").splitlines()]
        self.assertEqual(result.verdict, "pass")
        self.assertEqual(result.metrics["steps"], steps)
        # the last frame holds the true state the env ended in
        row = next(r for r in frames[-1]["truth"] if r[0] == 0)
        truth = info["truth"]
        self.assertEqual(tuple(row[2:5]), (truth.x, truth.y, truth.z))

    def test_same_vector_and_command_as_the_env(self):
        seen_env, seen_run = [], []

        def recording(log):
            def policy(vec):
                log.append(vec)
                return env_proof.go_to_goal(vec)
            return policy

        s = scenario(time_limit=2)
        env = AeroEnv(s)
        obs, _ = env.reset(seed=0)
        policy = recording(seen_env)
        for _ in range(100):
            obs, *_ = env.step(policy(obs))
        made = []

        def factory():                  # one controller per drone, drone 0 first
            made.append(None)
            return PolicyController(recording(seen_run if len(made) == 1 else []))

        with tempfile.TemporaryDirectory() as runs:
            run(s, factory, seed=0, runs_dir=runs)
        self.assertEqual(len(seen_run), 100)
        self.assertEqual(seen_env[:100], seen_run)

    def test_discrete_policy_and_options(self):
        s = scenario(time_limit=2)
        seen = []

        def policy(vec):
            seen.append(len(vec))
            return 1

        with tempfile.TemporaryDirectory() as runs:
            run(s, lambda: PolicyController(policy, observe=("own", "goal"),
                                            action="discrete"), runs_dir=runs)
        self.assertEqual(set(seen), {13})

    def test_state_protocol(self):
        c = PolicyController(env_proof.go_to_goal)
        c.reset(0, {"scenario": scenario(), "drone_type": scenario()["drone_types"]["quad"]})
        state = c.get_state()
        c.set_state(copy.deepcopy(state))
        self.assertEqual(c.get_state(), state)

    def test_needs_a_callable(self):
        with self.assertRaises(TypeError):
            PolicyController(3)


class GymnasiumShimTests(unittest.TestCase):
    @unittest.skipIf(HAVE_GYM, "gymnasium is installed")
    def test_without_gymnasium_nothing_changes(self):
        self.assertFalse(register_gymnasium())
        with self.assertRaises(ImportError):
            gymnasium_env(scenario())

    @unittest.skipUnless(HAVE_GYM, "gymnasium is not installed")
    def test_with_gymnasium(self):
        import gymnasium
        env = gymnasium.make("AeroWeave-v0", scenario=scenario())
        obs, _ = env.reset(seed=0)
        self.assertTrue(env.observation_space.contains(obs))
        obs, reward, terminated, truncated, _ = env.step(env.action_space.sample())
        self.assertTrue(env.observation_space.contains(obs))


if __name__ == "__main__":
    unittest.main()

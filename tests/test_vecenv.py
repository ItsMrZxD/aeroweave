"""P3b (docs/p3-spec.md): the vectorised env, AeroVecEnv / VecEnv, and the IMU group in
the AeroEnv observation. Needs the engine DLL (build it first: build.ps1)."""

import copy
import math
import pathlib
import random
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples"):
    sys.path.insert(0, str(ROOT / folder))

import env_proof
from aeroweave import AeroEnv, AeroVecEnv, VecEnv
from aeroweave.vecenv import SEED_STRIDE
from slow_tests import slow


def scenario(**changes):
    changes.setdefault("time_limit", 3)       # short episodes: many auto-resets
    changes.setdefault("collisions", "crash")  # so that hitting the wall below ends one
    changes.setdefault("obstacles", [{"type": "rect", "x": 14, "y": 18, "w": 3, "h": 4,
                                      "z1": 20}])
    return env_proof.simple_scenario(**changes)


def action_plan(n, steps, seed=11):
    """A fixed list of actions per env. Env 1 flies into the wall (a crash, so its
    episodes end at a different time than the others, which time out)."""
    rng = random.Random(seed)
    plan = []
    for i in range(n):
        if i == 1:
            plan.append([(5.0, 0.0, 0.0)] * steps)        # into the wall
        else:
            plan.append([(rng.uniform(-5, 5), rng.uniform(-5, 5), rng.uniform(-2, 2))
                         for _ in range(steps)])
    return plan


def single_trace(sc, seed, actions, **kwargs):
    """One AeroEnv played through the actions with the usual reset on episode end:
    [(obs, reward, terminated, truncated, final_observation or None)]."""
    env = AeroEnv(sc, seed=seed, **kwargs)
    env.reset()
    rows = []
    for action in actions:
        obs, reward, terminated, truncated, _ = env.step(action)
        final = None
        if terminated or truncated:
            final = obs
            obs, _ = env.reset()
        rows.append((obs, reward, terminated, truncated, final))
    env.close()
    return rows


def vec_traces(venv, plan):
    """The same, from a vector env: one list of rows per env."""
    venv.reset()
    traces = [[] for _ in plan]
    for t in range(len(plan[0])):
        obs, rewards, terminated, truncated, infos = venv.step([p[t] for p in plan])
        for i in range(len(plan)):
            traces[i].append((obs[i], rewards[i], terminated[i], truncated[i],
                              infos[i].get("final_observation")))
    return traces


class VecEnvTests(unittest.TestCase):
    N, STEPS, SEED = 4, 420, 7

    def test_proof_a_n_episodes_match_n_single_envs_step_for_step(self):
        sc = scenario()
        plan = action_plan(self.N, self.STEPS)
        with AeroVecEnv(sc, self.N, seed=self.SEED) as venv:
            vec = vec_traces(venv, plan)
        episodes = identical = 0
        for i in range(self.N):
            single = single_trace(sc, self.SEED + i * SEED_STRIDE, plan[i])
            self.assertEqual(vec[i], single, f"env {i} differs from its single env")
            identical += len(single)
            episodes += sum(1 for row in single if row[2] or row[3])
        crashed = sum(1 for row in vec[1] if row[2])
        print(f"vector env: {self.N} envs x {self.STEPS} steps = {identical} steps "
              f"identical to {self.N} single AeroEnvs; {episodes} auto-resets "
              f"({crashed} crash, {episodes - crashed} time-out)")
        self.assertGreater(episodes, self.N)             # every env reset at least once
        self.assertGreater(crashed, 0)
        self.assertTrue(any(row[3] for trace in vec for row in trace))

    def test_the_run_is_repeatable(self):
        plan = action_plan(3, 200)
        runs = []
        for _ in range(2):
            with AeroVecEnv(scenario(), 3, seed=2) as venv:
                runs.append(vec_traces(venv, plan))
        self.assertEqual(runs[0], runs[1])

    def test_envs_get_distinct_seeds_and_distinct_readings(self):
        with AeroVecEnv(scenario(), 3, seed=5) as venv:
            obs, infos = venv.reset()
        seeds = [info["seed"] for info in infos]
        self.assertEqual(seeds, [5, 5 + SEED_STRIDE, 5 + 2 * SEED_STRIDE])
        self.assertEqual(len(set(obs)), 3)               # noisy sensors, other seeds

    def test_auto_reset_hands_back_the_final_observation_and_new_start(self):
        with AeroVecEnv(scenario(), 2, seed=1) as venv:
            first, _ = venv.reset()
            for _ in range(200):
                obs, _, terminated, truncated, infos = venv.step([(5.0, 0.0, 0.0),
                                                                 (0.0, 0.0, 0.0)])
                if terminated[0]:
                    break
            self.assertTrue(terminated[0])
            self.assertFalse(terminated[1] or truncated[1])
            self.assertNotIn("final_observation", infos[1])
            info = infos[0]
            self.assertEqual(len(info["final_observation"]), len(obs[0]))
            self.assertNotEqual(info["final_observation"], obs[0])
            self.assertEqual(info["reset_info"]["seed"], 1 + 1)  # the next episode's seed
            self.assertTrue(info["crashed"] and info["metrics"]["steps"] > 0)
            # The new episode starts afresh and flies on without a reset() call.
            obs, _, terminated, _, infos = venv.step([(0.0, 0.0, 0.0)] * 2)
            self.assertFalse(terminated[0])
            self.assertEqual(infos[0]["metrics"]["steps"], 1)

    def test_reset_with_a_seed_restarts_every_env(self):
        with AeroVecEnv(scenario(), 2, seed=1) as venv:
            first, _ = venv.reset(seed=9)
            venv.step([(1.0, 0.0, 0.0)] * 2)
            again, infos = venv.reset(seed=9)
        self.assertEqual(first, again)
        self.assertEqual([i["seed"] for i in infos], [9, 9 + SEED_STRIDE])

    def test_wrapping_envs_you_made_yourself(self):
        sc = scenario()
        envs = [AeroEnv(sc, seed=s) for s in (3, 4)]
        with VecEnv(envs) as venv:
            self.assertEqual(venv.num_envs, 2)
            obs, _ = venv.reset()
            obs2, rewards, *_ = venv.step([(1.0, 0.0, 0.0)] * 2)
        ref = [AeroEnv(sc, seed=s) for s in (3, 4)]
        self.assertEqual(obs, [e.reset()[0] for e in ref])
        self.assertEqual(obs2, [e.step((1.0, 0.0, 0.0))[0] for e in ref])

    def test_spaces_and_sizes(self):
        with AeroVecEnv(scenario(), 3, seed=0) as venv:
            self.assertEqual(len(venv), 3)
            self.assertEqual(venv.single_action_space.shape, (3,))
            obs, _ = venv.reset()
            self.assertTrue(all(len(o) == venv.single_observation_space.shape[0]
                                for o in obs))
        with AeroVecEnv(scenario(), 2, action="discrete") as venv:
            venv.reset()
            _, rewards, *_ = venv.step([0, 3])
            self.assertEqual(len(rewards), 2)

    def test_bad_use_is_refused(self):
        with AeroVecEnv(scenario(), 2) as venv:
            with self.assertRaises(RuntimeError):
                venv.step([(0, 0, 0)] * 2)               # before reset
            venv.reset()
            with self.assertRaises(ValueError):
                venv.step([(0, 0, 0)])                   # wrong count
            with self.assertRaises(ValueError):
                venv.reset(seed="x")
        with self.assertRaises(RuntimeError):
            venv.reset()                                 # closed
        for bad in (0, -1, True, 1.5):
            with self.assertRaises(ValueError):
                AeroVecEnv(scenario(), bad)
        with self.assertRaises(ValueError):
            AeroVecEnv(scenario(), 2, seed="a")
        with self.assertRaises(ValueError):
            VecEnv([])

    @slow
    def test_worker_processes_give_the_same_results(self):
        sc = scenario()
        plan = action_plan(3, 200)
        with AeroVecEnv(sc, 3, seed=4) as venv:
            serial = vec_traces(venv, plan)
        with AeroVecEnv(sc, 3, seed=4, processes=2) as venv:
            parallel = vec_traces(venv, plan)
        self.assertEqual(serial, parallel)
        with self.assertRaises(ValueError):
            AeroVecEnv(sc, 2, processes=1, engine=object())


class ImuObservationTests(unittest.TestCase):
    def imu_scenario(self, **type_changes):
        sc = scenario(time_limit=10)
        sc["drone_types"]["quad"]["imu"] = True
        sc["drone_types"]["quad"].update(type_changes)
        return sc

    def test_without_an_imu_the_observation_is_exactly_as_before(self):
        env = AeroEnv(scenario())
        self.assertEqual(env.observation_space.shape, (9 + 4 + 8 + 18,))
        with self.assertRaises(ValueError):
            AeroEnv(scenario(), observe=("own", "imu"))
        env.close()

    def test_with_an_imu_six_numbers_are_appended_in_order(self):
        env = AeroEnv(self.imu_scenario())
        self.assertEqual(env.observation_space.shape, (9 + 4 + 8 + 18 + 6,))
        env.reset(seed=1)
        for _ in range(60):
            vec, _, _, _, info = env.step((4.0, 1.0, 0.5))
        o = info["obs"]
        self.assertEqual(vec[-6:], (o.ax, o.ay, o.az, o.roll_rate, o.pitch_rate, o.yaw_rate))
        self.assertTrue(any(abs(x) > 1e-6 for x in vec[-6:]))
        env.close()

    def test_groups_can_pick_the_imu_alone_or_leave_it_out(self):
        sc = self.imu_scenario()
        env = AeroEnv(sc, observe=("imu",))
        self.assertEqual(env.observation_space.shape, (6,))
        env.close()
        env = AeroEnv(sc, observe=("own",))
        self.assertEqual(env.observation_space.shape, (9,))
        env.close()

    def test_the_imu_vector_matches_in_a_vector_env(self):
        sc = self.imu_scenario(imu_accel_noise=0.2, imu_gyro_noise=0.02)
        plan = action_plan(2, 120)
        with AeroVecEnv(sc, 2, seed=3) as venv:
            vec = vec_traces(venv, plan)
        for i in range(2):
            self.assertEqual(vec[i], single_trace(sc, 3 + i * SEED_STRIDE, plan[i]))


if __name__ == "__main__":
    unittest.main()

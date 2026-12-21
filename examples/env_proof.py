"""P3a proof (docs/p3-spec.md): the training environment works end to end.

    python examples/env_proof.py

1. a random policy runs full episodes through AeroEnv, and reset(seed) with the same
   actions gives a byte-identical episode twice
2. a hand-written policy (proportional navigation to the waypoint) reaches the goal
   through the env loop
3. the same policy in a PolicyController, flown by run(), reaches the goal too and
   flies the same path as the env
"""

import argparse
import hashlib
import json
import random
import tempfile

import common  # also puts python/ on the import path

from aeroweave import AeroEnv, PolicyController, run


def simple_scenario(**changes):
    """One quad, one waypoint 40 m away, a wall of obstacles to see on the range beams."""
    scenario = {
        "format": 1, "name": "env-proof", "model": 3,
        "world": {"width": 60, "height": 40, "ceiling": 20},
        "control_hz": 50, "time_limit": 30,
        "drone_types": {"quad": {
            "commands": "velocity", "radius": 0.3, "max_speed": 5, "max_accel": 6,
            "response_time": 0.2, "drag": 0.1, "baro_noise": 0.1,
            "sensors": {"position_noise": 0.3, "velocity_noise": 0.1,
                        "heading_noise": 0.02, "neighbour_range": 10,
                        "range": {"beams": 8, "fov": 6.28, "max_range": 15}}}},
        "drones": [{"id": 0, "type": "quad", "x": 5.0, "y": 20.0, "z": 5.0, "heading": 0.0},
                   {"id": 1, "type": "quad", "x": 12.0, "y": 24.0, "z": 5.0, "heading": 0.0}],
        "mission": {"waypoints": [{"drone": 0, "x": 45.0, "y": 20.0, "z": 5.0,
                                   "radius": 1.5}]},
        "end": {"on_mission_done": True},
        "pass": {"all_waypoints": True, "max_collisions": 0},
    }
    scenario.update(changes)
    return scenario


GOAL = 9      # the goal group starts here in the default observation: ux, uy, uz, distance


def go_to_goal(vec, gain=1.0, speed=4.0):
    """Proportional navigation: fly at the goal, slower when close."""
    ux, uy, uz, dist = vec[GOAL:GOAL + 4]
    s = min(speed, gain * dist)
    return (ux * s, uy * s, uz * s)


def episode(env, seed, policy):
    """Play one episode; returns (steps, total reward, final info, sha256 of the trace)."""
    obs, _ = env.reset(seed=seed)
    trace, total, steps = [list(obs)], 0.0, 0
    while True:
        obs, reward, terminated, truncated, info = env.step(policy(obs))
        trace.append([list(obs), reward])
        total += reward
        steps += 1
        if terminated or truncated:
            digest = hashlib.sha256(json.dumps(trace).encode()).hexdigest()
            return steps, total, info, digest


def main():
    argparse.ArgumentParser(description=__doc__.splitlines()[0]).parse_args()
    scenario = simple_scenario()
    env = AeroEnv(scenario)
    print("1. random policy, determinism")
    for seed in (1, 2, 3):
        rng = random.Random(seed)
        random_policy = lambda obs: env.action_space.sample(rng)      # noqa: E731
        steps, total, info, first = episode(env, seed, random_policy)
        rng = random.Random(seed)
        again = episode(env, seed, random_policy)
        print(f"   seed {seed}: {steps} steps, return {total:.2f}, end "
              f"{info['metrics']['end_reason']}, identical twice: {first == again[3]} "
              f"({first[:12]})")
    print("2. hand policy through the env loop")
    steps, total, info, _ = episode(env, 0, go_to_goal)
    m = info["metrics"]
    print(f"   {steps} steps, return {total:.1f}, waypoints {m['waypoints_reached']}/"
          f"{m['waypoints_total']}, terminated {info['terminated']}, "
          f"collisions {m['collisions']}, t={m['sim_time']:.2f} s, "
          f"final position ({info['truth'].x:.2f}, {info['truth'].y:.2f}, "
          f"{info['truth'].z:.2f})")
    print("3. same policy, PolicyController through run()")
    with tempfile.TemporaryDirectory() as runs:
        result = run(scenario, lambda: PolicyController(go_to_goal), seed=0, runs_dir=runs)
    r = result.metrics
    print(f"   verdict {result.verdict}, waypoints {r['waypoints_reached']}/"
          f"{r['waypoints_total']}, collisions {r['collisions']}, t={r['sim_time']:.2f} s, "
          f"steps {r['steps']} (env: {steps})")
    return 0 if (m["waypoints_reached"] == 1 and result.verdict == "pass"
                 and r["steps"] == steps) else 1


if __name__ == "__main__":
    raise SystemExit(common.main(main))

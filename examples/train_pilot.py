"""Train a pilot from scratch, in pure stdlib (docs/p3-spec.md, P3c).

    python examples/train_pilot.py                       # a few minutes
    python examples/train_pilot.py --generations 10 --pop 24 --out /tmp/p.json

A cross-entropy-method (CEM) learner over a small policy (by default a linear map; --hidden N
adds one tanh hidden layer; lists only, no numpy, no torch, no gradients):

    each generation:
      1. draw N weight vectors around the current mean (Gaussian, per-weight std)
      2. fly one episode with each, all N side by side in an AeroVecEnv
         (the return is the sum of the env's reward over the episode)
      3. keep the best few (the elites); the new mean / std are theirs

It learns to fly scenarios/3d/pilot-course.json: one quad, one pillar between it and
the goal, from the observation (goal direction + distance, eight range beams) to a
velocity command. Same --seed, same result, byte for byte. The trained policy goes to
models/<name>.json (see tools/load_policy.py); examples/fly_pilot.py flies it.
"""

import argparse
import math
import random
import sys
import time
from pathlib import Path

import common  # also puts python/ on the import path

sys.path.insert(0, str(common.ROOT / "tools"))

from aeroweave import AeroEnv, AeroVecEnv
from load_policy import Policy, save_policy

DEFAULT_SCENARIO = common.ROOT / "scenarios" / "3d" / "pilot-course.json"
DEFAULT_OUT = common.ROOT / "models" / "pilot-course.json"
OBSERVE = ("goal", "ranges")        # what the pilot sees; no neighbours on this course
K_NEIGHBOURS = 0
GOAL_DISTANCE_SCALE = 1 / 40        # the goal distance (m) is scaled to about 0..1


def policy_setup(scenario):
    """Sizes and scales for a pilot of this scenario: (n_in, n_out, input_scale,
    output_scale, env block)."""
    probe = AeroEnv(scenario, observe=OBSERVE, k_neighbours=K_NEIGHBOURS)
    n_in = probe.observation_space.shape[0]
    n_out = probe.action_space.shape[0]
    spec = probe._spec
    probe.close()
    input_scale = [1.0, 1.0, 1.0, GOAL_DISTANCE_SCALE] + [1.0 / spec.max_range] * spec.beams
    if len(input_scale) != n_in:
        raise ValueError("train_pilot expects an observation of goal + ranges only")
    low, high = probe.action_space.low, probe.action_space.high
    output_scale = [max(abs(lo), abs(hi)) for lo, hi in zip(low, high)]
    env = {"observe": list(OBSERVE), "k_neighbours": K_NEIGHBOURS, "action": "velocity"}
    return n_in, n_out, input_scale, output_scale, env


def evaluate(venv, policies, seed):
    """One episode per policy, side by side. Returns [(return, waypoints reached,
    collisions)]. Envs whose episode has ended hold still until the slowest is done."""
    n = len(policies)
    obs, _ = venv.reset(seed=seed)
    total = [0.0] * n
    result = [None] * n
    still = (0.0, 0.0, 0.0)
    while any(r is None for r in result):
        actions = [policies[i](obs[i]) if result[i] is None else still for i in range(n)]
        obs, rewards, terminated, truncated, infos = venv.step(actions)
        for i in range(n):
            if result[i] is None:
                total[i] += rewards[i]
                if terminated[i] or truncated[i]:
                    m = infos[i]["metrics"]
                    result[i] = (total[i], m["waypoints_reached"], m["collisions"])
    return result


def train(scenario=DEFAULT_SCENARIO, *, hidden=0, pop=64, elite_frac=0.2, generations=40,
          seed=0, init_std=0.3, noise_floor=0.05, name="pilot-course", log=None):
    """Cross-entropy-method training. Returns (Policy, history); history has one dict
    per generation: gen, mean (average return of the population), best, elite (average
    of the elites), mean_policy (return of the current mean weights), reached (how many
    of the population reached the goal), crashed, seconds.

    scenario: path or dict (model 3, one learning drone 0). Deterministic from seed.
    log: a function(str) called with one line per generation, or None."""
    n_in, n_out, input_scale, output_scale, env = policy_setup(scenario)
    sizes = Policy.sizes(n_in, hidden, n_out)
    dim = Policy.flat_length(sizes)
    n_elite = max(2, int(round(pop * elite_frac)))
    rng = random.Random(seed)
    mean = [0.0] * dim
    std = [init_std] * dim
    history = []

    def make(flat):
        return Policy.from_flat(flat, sizes, input_scale, output_scale, env)

    with AeroVecEnv(scenario, pop + 1, seed=seed, observe=OBSERVE,
                    k_neighbours=K_NEIGHBOURS) as venv:
        for gen in range(generations):
            started = time.time()
            noise_std = [math.sqrt(s * s + noise_floor * noise_floor) for s in std]
            candidates = [mean] + [[m + g * rng.gauss(0.0, 1.0) for m, g in zip(mean, noise_std)]
                                   for _ in range(pop)]
            scores = evaluate(venv, [make(c) for c in candidates], seed * 100_000 + gen)
            returns = [s[0] for s in scores]
            order = sorted(range(1, pop + 1), key=lambda i: -returns[i])
            elites = [candidates[i] for i in order[:n_elite]]
            mean = [sum(e[k] for e in elites) / n_elite for k in range(dim)]
            std = [math.sqrt(sum((e[k] - mean[k]) ** 2 for e in elites) / n_elite)
                   for k in range(dim)]
            body = returns[1:]
            row = {"gen": gen + 1, "mean": sum(body) / pop, "best": returns[order[0]],
                   "elite": sum(returns[i] for i in order[:n_elite]) / n_elite,
                   "mean_policy": returns[0],
                   "reached": sum(1 for s in scores[1:] if s[1] >= 1),
                   "crashed": sum(1 for s in scores[1:] if s[2] > 0),
                   "seconds": time.time() - started}
            history.append(row)
            if log:
                log(f"gen {row['gen']:3d}  mean {row['mean']:8.1f}  elite {row['elite']:8.1f}  "
                    f"best {row['best']:8.1f}  mean-policy {row['mean_policy']:8.1f}  "
                    f"reached {row['reached']:3d}/{pop}  crashed {row['crashed']:3d}  "
                    f"{row['seconds']:.1f}s")
    policy = make(mean)
    policy.name = name
    scenario_path = None
    if isinstance(scenario, (str, bytes)) or hasattr(scenario, "__fspath__"):
        path = Path(scenario).resolve()
        try:
            scenario_path = path.relative_to(common.ROOT).as_posix()
        except ValueError:
            scenario_path = path.as_posix()
    policy.scenario = scenario_path
    policy.training = {
        "method": "cross-entropy method", "seed": seed, "population": pop,
        "elite_fraction": elite_frac, "generations": generations, "hidden": hidden,
        "init_std": init_std, "noise_floor": noise_floor, "parameters": dim,
        "return_per_generation": [round(h["mean"], 3) for h in history],
        "mean_policy_return_per_generation": [round(h["mean_policy"], 3) for h in history]}
    return policy, history


def main():
    p = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    p.add_argument("scenario", nargs="?", default=str(DEFAULT_SCENARIO))
    p.add_argument("--generations", type=int, default=40)
    p.add_argument("--pop", type=int, default=64, help="candidates per generation")
    p.add_argument("--hidden", type=int, default=0,
                   help="hidden units (0 = a linear map, no hidden layer; the default)")
    p.add_argument("--elite-frac", type=float, default=0.2)
    p.add_argument("--init-std", type=float, default=0.3, help="starting weight spread")
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--out", default=str(DEFAULT_OUT), help="where the policy JSON goes")
    p.add_argument("--name", default="pilot-course")
    args = p.parse_args()
    started = time.time()
    print(f"training '{args.name}' on {args.scenario}: pop {args.pop}, hidden {args.hidden}, "
          f"{args.generations} generations, seed {args.seed}")
    policy, history = train(args.scenario, hidden=args.hidden, pop=args.pop,
                            elite_frac=args.elite_frac, generations=args.generations,
                            seed=args.seed, init_std=args.init_std, name=args.name,
                            log=print)
    policy.training["train_seconds"] = round(time.time() - started, 1)
    save_policy(policy, args.out)
    print(f"saved {args.out} ({policy.training['parameters']} weights) after "
          f"{time.time() - started:.0f} s; final mean-policy return "
          f"{history[-1]['mean_policy']:.1f} (first generation {history[0]['mean']:.1f})")
    return 0


if __name__ == "__main__":
    raise SystemExit(common.main(main))

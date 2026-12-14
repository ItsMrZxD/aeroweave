"""Save, load and fly a trained pilot (docs/p3-spec.md, P3c). Pure stdlib.

A saved policy is a plain JSON file: the weights of a small network (a linear map or
one tanh hidden layer, done with lists) plus the observe / action settings needed to
rebuild it. Nothing else is needed to fly it:

    from load_policy import load_policy, as_controller
    policy = load_policy("models/pilot-course.json")
    action = policy(obs_vector)                         # obs vector -> (vx, vy, vz)
    run("scenarios/3d/pilot-course.json", as_controller(policy))

`obs_vector` is exactly what AeroEnv gives (same observe / k_neighbours as the file's
"env" block). The policy scales the input, runs the layers (tanh between them), and
the last layer's tanh is multiplied by "output_scale" to give an action in m/s.

File layout (format 1):

    {"format": 1, "kind": "aeroweave-policy", "name": ..., "scenario": ...,
     "env": {"observe": [...], "k_neighbours": 0, "action": "velocity"},
     "input_scale": [one number per observation place],
     "layers": [{"weights": [[...], ...], "bias": [...]}, ...],
     "output_scale": [one number per action place],
     "training": {free-form notes: seed, generations, return curve, ...}}
"""

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import PolicyController

FORMAT = 1
KIND = "aeroweave-policy"


class Policy:
    """policy(obs_vector) -> action tuple. layers: [(weights, bias)], weights a list
    of rows (one per output). tanh after every layer; the last one's tanh times
    output_scale."""

    def __init__(self, layers, input_scale, output_scale, env, name="policy",
                 scenario=None, training=None):
        self.layers = [([list(map(float, row)) for row in w], list(map(float, b)))
                       for w, b in layers]
        self.input_scale = [float(s) for s in input_scale]
        self.output_scale = [float(s) for s in output_scale]
        self.env = dict(env)
        self.name = name
        self.scenario = scenario
        self.training = dict(training or {})
        self._check()

    def _check(self):
        size = len(self.input_scale)
        for w, b in self.layers:
            if len(w) != len(b) or any(len(row) != size for row in w):
                raise ValueError("policy layers do not fit together")
            size = len(b)
        if size != len(self.output_scale):
            raise ValueError("output_scale does not match the last layer")

    def __call__(self, obs):
        if len(obs) != len(self.input_scale):
            raise ValueError(f"policy takes {len(self.input_scale)} numbers, got {len(obs)}")
        x = [o * s for o, s in zip(obs, self.input_scale)]
        for w, b in self.layers:
            x = [math.tanh(sum(wi * xi for wi, xi in zip(row, x)) + bi)
                 for row, bi in zip(w, b)]
        return tuple(y * s for y, s in zip(x, self.output_scale))

    # -- the weights as one flat list (what a trainer searches over) -----------------

    @staticmethod
    def sizes(n_in, hidden, n_out):
        """Layer widths: [n_in, n_out] for a linear map, [n_in, hidden, n_out] else."""
        return [n_in, n_out] if not hidden else [n_in, hidden, n_out]

    @staticmethod
    def flat_length(sizes):
        return sum((a + 1) * b for a, b in zip(sizes, sizes[1:]))

    @classmethod
    def from_flat(cls, flat, sizes, input_scale, output_scale, env, **notes):
        layers, at = [], 0
        for a, b in zip(sizes, sizes[1:]):
            w = [flat[at + r * a: at + (r + 1) * a] for r in range(b)]
            at += a * b
            layers.append((w, flat[at: at + b]))
            at += b
        return cls(layers, input_scale, output_scale, env, **notes)

    def flat(self):
        out = []
        for w, b in self.layers:
            for row in w:
                out += row
            out += b
        return out

    # -- files ------------------------------------------------------------------------

    def to_dict(self):
        return {"format": FORMAT, "kind": KIND, "name": self.name,
                "scenario": self.scenario, "env": self.env,
                "input_scale": self.input_scale,
                "layers": [{"weights": w, "bias": b} for w, b in self.layers],
                "output_scale": self.output_scale, "training": self.training}


def save_policy(policy, path):
    """Write a policy as JSON (floats keep every digit, so it flies identically)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(policy.to_dict(), indent=1) + "\n", encoding="utf-8")
    return path


def policy_from_dict(data):
    if data.get("kind") != KIND or data.get("format") != FORMAT:
        raise ValueError(f'not a policy file (needs "kind": "{KIND}", "format": {FORMAT})')
    return Policy([(layer["weights"], layer["bias"]) for layer in data["layers"]],
                  data["input_scale"], data["output_scale"], data["env"],
                  name=data.get("name", "policy"), scenario=data.get("scenario"),
                  training=data.get("training"))


def load_policy(path):
    """Read a saved policy: returns a callable policy(obs_vector) -> action_vector."""
    return policy_from_dict(json.loads(Path(path).read_text(encoding="utf-8")))


def as_controller(policy):
    """A factory for run(): flies the policy with the observe / action settings it
    was trained with. run(scenario, as_controller(policy))."""
    env = policy.env
    return lambda: PolicyController(policy, observe=env.get("observe"),
                                    k_neighbours=env.get("k_neighbours", 3),
                                    action=env.get("action", "velocity"))

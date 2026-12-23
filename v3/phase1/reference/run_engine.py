"""Fly flights.json on the C++ engine, through the public Python package.

    python run_engine.py [-o engine.json] [--only NAME ...]
    python compare.py engine.json

The default output is build/v3/reference/engine.json. Positions come from
aw_truth3 (World.truth) and attitude and rates from aw_truth4 (World.truth4).
Commands take effect as in reference.fly(): at the first control step at or
after their time.

A flight the engine cannot fly is written as {"skipped": why}.
"""

import argparse
import copy
import json
import math
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import CEngine, Command, EngineError  # noqa: E402

COMMANDS = {
    "velocity": lambda c: Command.velocity(c["a"], c["b"]),
    "velocity3": lambda c: Command.velocity(c["a"], c["b"], c["c"]),
    "attitude": lambda c: Command.attitude(c["a"], c["b"], c["c"], c["d"]),
    "rates": lambda c: Command.rates(c["a"], c["b"], c["c"], c["d"]),
    "motors": lambda c: Command.motors(c["a"], c["b"], c["c"], c["d"]),
}


def trajectory(engine, scenario, commands, seconds):
    """One flight, sampled at 50 Hz in the format of reference.fly()."""
    control = int(scenario.get("control_hz", 50))
    if control != 50:
        raise ValueError("the samples are 50 Hz, so control_hz must be 50")
    due = {}
    for c in commands:
        due.setdefault(math.ceil(c["t"] * control - 1e-9), []).append(c)
    world = engine.create(scenario, seed=scenario.get("seed", 1))
    try:
        if world.model_version() != 4:
            raise ValueError(f"the engine flew model {world.model_version()}, not 4")
        out = {"hz": 50, "t": [], "drones": {}}

        def record():
            out["t"].append(world.time())
            for state, body in zip(world.truth(), world.truth4()):
                rows = out["drones"].setdefault(str(state.drone_id),
                                                {"pos": [], "quat": [], "rates": []})
                rows["pos"].append([state.x, state.y, state.z])
                rows["quat"].append(list(body.q))
                rows["rates"].append(list(body.rates))

        record()
        for step in range(round(seconds * control)):
            world.step({c["drone"]: COMMANDS[c["kind"]](c) for c in due.get(step, [])})
            record()
        return out
    finally:
        world.close()


def reads_waves(engine, flight):
    """Does the engine use wind.waves? An unknown key may be silently ignored, so
    fly one second with the list and with every wave turned upside down."""
    turned = copy.deepcopy(flight["scenario"])
    for wave in turned["wind"]["waves"]:
        wave["amp"] = -wave["amp"]
    first, second = (trajectory(engine, s, flight["commands"], 1.0)
                     for s in (flight["scenario"], turned))
    return first["drones"] != second["drones"]


NO_WAVES = ("the engine does not use wind.waves. Needed: read the list from the scenario "
            "(wind.waves: [{k: [3], e: [3], amp, phase, omega}], u = sum amp e cos(k.(x - U t) "
            "+ phase + omega t)), or a call that returns the engine's own 48 waves so that "
            "they can be written into the reference's scenario")


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("-o", "--output", type=Path,
                        default=ROOT / "build" / "v3" / "reference" / "engine.json")
    parser.add_argument("--only", nargs="+", metavar="NAME", help="these flights only")
    parser.add_argument("--flights", type=Path, default=HERE / "flights.json")
    args = parser.parse_args(argv)

    engine = CEngine()
    print(f"engine {engine.version()}, API {engine.api_version()}: {engine.build_info()}")
    results = {}
    for flight in json.loads(args.flights.read_text(encoding="utf-8"))["flights"]:
        name = flight["name"]
        if args.only and name not in args.only:
            continue
        try:
            if "waves" in flight["scenario"].get("wind", {}) and not reads_waves(engine, flight):
                results[name] = {"skipped": NO_WAVES}
            else:
                results[name] = trajectory(engine, flight["scenario"], flight["commands"],
                                           flight["seconds"])
        except (EngineError, ValueError) as error:
            results[name] = {"skipped": str(error)}
        state = results[name].get("skipped")
        print(f"  {name:15s}{'skipped: ' + state if state else 'flown'}")

    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps({"flights": results}), encoding="utf-8")
    print(f"written to {args.output}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

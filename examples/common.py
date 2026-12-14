"""What the examples share: engine choice, command line, printing a result."""

import argparse
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave import CEngine, EngineError, ToyEngine

ENGINES = {"c": CEngine, "toy": ToyEngine}


def parser(description, scenario=None):
    """The usual arguments. scenario: default file name in scenarios/, if any."""
    p = argparse.ArgumentParser(description=description)
    if scenario:
        p.add_argument("scenario", nargs="?", default=str(ROOT / "scenarios" / scenario))
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--cheat", action="store_true", help="noise-free sensors")
    p.add_argument("--engine", choices=ENGINES, default="c",
                   help="c = C++ core (default), toy = plain Python")
    p.add_argument("--runs-dir", default=str(ROOT / "runs"))
    return p


def make_engine(name):
    return ENGINES[name]()


def show(result):
    m = result.metrics
    print(f"run folder: {result.path}")
    print(f"verdict:    {result.verdict}" + "".join(f"\n  {r}" for r in m["failed_rules"]))
    print(f"end:        {m['end_reason']} at {m['sim_time']:.2f} s ({m['steps']} steps)")
    print(f"waypoints:  {m['waypoints_reached']} of {m['waypoints_total']}")
    print(f"collisions: {m['collisions']} ({m['drones_lost']} drones lost)")
    if m["min_separation"] is not None:
        print(f"min gap:    {m['min_separation']:.2f} m")
    if m["messages_sent"]:
        print(f"radio:      {m['messages_sent']} sent, "
              f"{m['messages_delivered']} delivered")
    print(f"speed:      {m['realtime_factor']:.0f}x real time")


def main(run_it):
    """Run an example's work and turn the usual errors into a message and exit code 2."""
    try:
        return run_it()
    except (EngineError, OSError, ValueError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 2

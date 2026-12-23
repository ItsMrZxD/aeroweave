"""Pass mark 11: how far the engine's flights are from the reference's.

    python compare.py engine.json [--integral] [--only NAME ...]

engine.json holds one trajectory per flight of flights.json, each in the format
of reference.fly(): {"flights": {name: {"hz": 50, "t": [...], "drones": {id:
{"pos", "quat", "rates"}}}}}. run_engine.py writes it. A flight the engine could
not fly may be given as {"skipped": "why"}.

--integral compares with the reference's integral controller (amendment 6).

Exit code: 0 all within 1 mm, 1 a position is further apart than that, 2 nothing
is too far apart but some flight could not be compared.
"""

import argparse
import json
import math
import sys
from multiprocessing import Pool
from pathlib import Path

import reference as ref

LIMIT = 0.001  # m
FLIGHTS = Path(__file__).resolve().parent / "flights.json"


def attitude_angle(q1, q2):
    """The angle of the rotation from one attitude to the other, rad. atan2 keeps
    it accurate for tiny angles, and q and -q are the same attitude."""
    d = ref.q_mul(ref.q_conj(q1), q2)
    return 2.0 * math.atan2(math.sqrt(d[1] ** 2 + d[2] ** 2 + d[3] ** 2), abs(d[0]))


def differences(mine, theirs):
    """The largest difference of each kind and where it is, over all drones and
    samples. Returns {kind: (value, time, drone)} and the first time (and drone)
    the positions are more than the limit apart."""
    times = mine["t"]
    if len(theirs["t"]) != len(times) or any(
            abs(a - b) > 1e-9 for a, b in zip(times, theirs["t"])):
        raise ValueError(f"time samples differ: {len(times)} in the reference, "
                         f"{len(theirs['t'])} from the engine")
    if set(mine["drones"]) != set(theirs["drones"]):
        raise ValueError(f"drones differ: {sorted(mine['drones'])} and {sorted(theirs['drones'])}")
    measures = {
        "pos": ("pos", math.dist),
        "attitude": ("quat", attitude_angle),
        "rates": ("rates", math.dist),
    }
    worst = {kind: (0.0, 0.0, None) for kind in measures}
    first = None
    for ident, rows in mine["drones"].items():
        other = theirs["drones"][ident]
        for kind, (key, measure) in measures.items():
            if len(other[key]) != len(times):
                raise ValueError(f"drone {ident}: {len(other[key])} rows of {key}")
            for t, a, b in zip(times, rows[key], other[key]):
                value = measure(a, b)
                if not value <= worst[kind][0]:  # this way round, NaN counts as worst
                    worst[kind] = (value, t, ident)
                if kind == "pos" and not value <= LIMIT and (first is None or t < first[0]):
                    first = (t, ident)
    return worst, first


def reference_flight(job):
    flight, integral = job
    ref.INTEGRAL_CONTROLLER = integral
    return ref.fly(flight["scenario"], flight["commands"], flight["seconds"])


def main(argv):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("engine", type=Path, help="JSON written by run_engine.py")
    parser.add_argument("--integral", action="store_true", help="amendment 6 controller")
    parser.add_argument("--only", nargs="+", metavar="NAME", help="these flights only")
    parser.add_argument("--flights", type=Path, default=FLIGHTS)
    args = parser.parse_args(argv)

    engine = json.loads(args.engine.read_text(encoding="utf-8"))
    engine = engine.get("flights", engine)
    flights = json.loads(args.flights.read_text(encoding="utf-8"))["flights"]
    if args.only:
        flights = [f for f in flights if f["name"] in args.only]
    wanted = [f for f in flights if "drones" in engine.get(f["name"], {})]
    with Pool() as pool:
        mine = dict(zip((f["name"] for f in wanted),
                        pool.map(reference_flight, [(f, args.integral) for f in wanted])))

    print(f"reference controller: {'integral (amendment 6)' if args.integral else 'estimates (amendment 13)'}")
    print(f"{'flight':15s}{'position':>13s}{'at':>8s}{'attitude':>12s}{'at':>8s}"
          f"{'rates':>13s}{'at':>8s}   over 1 mm from")
    too_far = missing = False
    for flight in flights:
        name = flight["name"]
        theirs = engine.get(name)
        if theirs is None or "drones" not in theirs:
            why = (theirs or {}).get("skipped", "not in the engine file")
            print(f"{name:15s}not compared: {why}")
            missing = True
            continue
        try:
            worst, first = differences(mine[name], theirs)
        except ValueError as error:
            print(f"{name:15s}not compared: {error}")
            missing = True
            continue
        (p, tp, dp), (a, ta, _), (w, tw, _) = worst["pos"], worst["attitude"], worst["rates"]
        over = "-" if first is None else f"{first[0]:.2f} s, drone {first[1]}"
        many = f" (drone {dp})" if len(mine[name]["drones"]) > 1 and dp is not None else ""
        print(f"{name:15s}{1000 * p:10.4f} mm{tp:7.2f}s{math.degrees(a):8.4f} deg{ta:7.2f}s"
              f"{w:9.5f} rad/s{tw:7.2f}s   {over}{many}")
        too_far = too_far or first is not None
    return 1 if too_far else 2 if missing else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

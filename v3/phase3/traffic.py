"""Places, traffic and one flight (docs/rulebook.md).

Everything random comes from the place and the seed, so every arm gets the same
starts, minds, faults and wind. Locked places, minds and seeds are refused outside
the exam.
"""

import math
import random
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

from rules import ROOT, Ruled  # noqa: E402  (sets the paths up)

sys.path.append(str(ROOT / "v3" / "phase1" / "rules"))

from aeroweave import CEngine, run  # noqa: E402
from brains import OrcaBrain, Stopper, Straight  # noqa: E402
from flight import Arrivals  # noqa: E402
from retest import body4  # noqa: E402

DISCOVERY = ("open", "low", "streets")
LOCKED = ("roundabout", "corridor")
MINDS = ("straight", "orca", "stopper")
LOCKED_MINDS = ("pusher", "drifter")
EXAM_SEEDS = {"roundabout": range(30001, 30201), "corridor": range(31001, 31201)}
PRACTICE_FROM = 90001

DRONES = 16             # a flight; 2 of them ignore all rules, 2 have a sensor fault
SIZE, CENTRE = 220.0, 110.0
MIN_GAP = 3.0           # m between any two starts
TIME_LIMIT = 90.0
GOAL_RADIUS = 2.0       # m, level
CEILING = {"open": 60.0, "low": 12.0, "streets": 25.0, "roundabout": 30.0, "corridor": 25.0}
MIDDLE = {"open": 20.0, "low": 6.5, "streets": 12.0, "roundabout": 14.0, "corridor": 11.0}
STREET = 7.0            # m, half the width of a street
# How crowded: (largest distance from the line, half the height band, nearest and farthest
# start from the centre), loosest first. Calibration picks one per place.
LADDER = ((5.0, 2.5, 40.0, 90.0), (4.0, 1.5, 40.0, 80.0), (3.0, 1.0, 40.0, 75.0),
          (2.0, 0.75, 40.0, 70.0), (1.5, 0.5, 40.0, 65.0), (1.0, 0.3, 40.0, 62.0))


class LockedAway(RuntimeError):
    """Something from the exam was asked for outside the exam."""


def check_allowed(place, seed, book, final):
    if place not in LOCKED:
        if place not in DISCOVERY:
            raise ValueError(f"unknown place {place!r}")
        return
    if final and seed in EXAM_SEEDS[place]:
        return
    if final or seed < PRACTICE_FROM or book:
        raise LockedAway(f"{place}, seed {seed}: only the exam may fly this")


def layout(place):
    """(obstacles, lines); a line is (from x, from y, to x, to y), directions from the centre."""
    cross = [(math.cos(a), math.sin(a), -math.cos(a), -math.sin(a))
             for a in (0.0, math.pi / 2, math.pi, 3 * math.pi / 2)]
    if place in ("open", "low"):
        return [], cross
    if place == "streets":
        far = 55.0
        blocks = [{"type": "rect", "x": CENTRE + (STREET if sx > 0 else -STREET - far),
                   "y": CENTRE + (STREET if sy > 0 else -STREET - far), "w": far, "h": far,
                   "z0": 0.0, "z1": CEILING[place] + 5.0} for sx in (-1, 1) for sy in (-1, 1)]
        return blocks, cross
    import locked
    return (locked.roundabout(CENTRE, CEILING[place]) if place == "roundabout"
            else locked.corridor(CENTRE))


def _dealt(rng, items, count):
    dealt = [items[i % len(items)] for i in range(count)]
    rng.shuffle(dealt)
    return dealt


def _places(rng, ways, middle, crowding):
    """A start and a goal for each way, starts at least MIN_GAP apart."""
    lateral, half, near, far = crowding
    for _ in range(200):                    # start over if it fills up badly
        starts, goals = [], []
        for fx, fy, tx, ty in ways:
            for _ in range(200):
                out, off = rng.uniform(near, far), rng.uniform(-lateral, lateral)
                p = (round(CENTRE + out * fx - off * fy, 3), round(CENTRE + out * fy + off * fx, 3),
                     round(middle + rng.uniform(-half, half), 3))
                if all(math.dist(p, q) >= MIN_GAP for q in starts):
                    break
            else:
                break
            starts.append(p)
            goals.append((round(CENTRE + out * tx + off * ty, 3),
                          round(CENTRE + out * ty - off * tx, 3)))
        if len(starts) == len(ways):
            return starts, goals
    raise RuntimeError(f"no room for {len(ways)} starts with {crowding}")


def make_world(place, seed, level, ignoring=2):
    """(scenario, minds by id, ids that ignore the rules, ids with a sensor fault)."""
    obstacles, lines = layout(place)
    rng = random.Random(f"aeroweave-rulebook/{place}/{seed}")
    pool = MINDS + LOCKED_MINDS if place in LOCKED else MINDS
    minds = _dealt(rng, pool, DRONES)
    ways = _dealt(rng, lines, DRONES)
    order = list(range(DRONES))
    rng.shuffle(order)
    ignore, faulty = frozenset(order[2:2 + ignoring]), tuple(order[:2])
    starts, goals = _places(rng, ways, MIDDLE[place], LADDER[level])
    types, drones, waypoints = {}, [], []
    for i, mind in enumerate(minds):
        kind = body4("straight" if mind == "drifter" else mind)
        name = mind
        if i == faulty[0]:
            name, kind["sensors"] = mind + "-drifting-gps", {**kind["sensors"],
                                                             "position_drift": 1.0}
        elif i == faulty[1]:
            name, kind["sensors"] = mind + "-misses-others", {**kind["sensors"],
                                                              "neighbour_miss": 0.3}
        types[name] = kind
        (x, y, z), (gx, gy) = starts[i], goals[i]
        drones.append({"id": i, "type": name, "x": x, "y": y, "z": z,
                       "heading": round(math.atan2(gy - y, gx - x), 4)})
        waypoints.append({"drone": i, "x": gx, "y": gy, "radius": GOAL_RADIUS})
    scenario = {
        "format": 1, "name": f"rulebook-{place}", "model": 4,
        "world": {"width": SIZE, "height": SIZE, "ceiling": CEILING[place]},
        "control_hz": 50, "time_limit": TIME_LIMIT, "collisions": "crash",
        "wind": {"gust_strength": 0.5, "gust_time": 4.0}, "obstacles": obstacles,
        "drone_types": types, "drones": drones, "mission": {"waypoints": waypoints},
        "end": {"on_mission_done": True}}
    return scenario, minds, ignore, faulty


def _mind(name):
    if name in LOCKED_MINDS:
        if name == "drifter":
            from locked import Drifter
            return Drifter()
        from pusher import Pusher
        return Pusher()
    return {"straight": Straight, "orca": OrcaBrain, "stopper": Stopper}[name]()


_engine = None


def fly(place, seed, level, book=(), ignoring=2, all_orca=False, final=False, hooks=()):
    """One flight, one dict: what became of each drone, by id. "fate" has a letter per
    drone: a arrived, c crashed, t still under way at the end."""
    global _engine
    check_allowed(place, seed, book or all_orca, final)
    if _engine is None:
        _engine = CEngine()
    scenario, minds, ignore, faulty = make_world(place, seed, level, ignoring)
    if all_orca:
        make = lambda i: OrcaBrain()  # noqa: E731
    else:
        make = lambda i: _mind(minds[i])  # noqa: E731
    arrivals = Arrivals()
    result = run(scenario, lambda: Ruled(make, book, lambda i: i not in ignore), seed,
                 engine=_engine, hooks=[arrivals, *hooks], record=False, blackbox_seconds=0.02,
                 explain_window=0.02, blackbox_max_files=0)
    if result.error:
        raise RuntimeError(f"{place} seed {seed}: {result.error}")
    fate, times = "", []
    for i in range(DRONES):
        arrived = arrivals.times.get(i)
        fate += ("a" if arrived is not None else
                 "c" if result.drones[i].lost_cause == "crash" else "t")
        times.append(None if arrived is None else round(arrived, 3))
    hits = [result.drones[i].hit or "" if f == "c" else "" for i, f in enumerate(fate)]
    return {"fate": fate, "times": times, "hits": hits, "minds": [m[0] for m in minds],
            "ignore": sorted(ignore), "faulty": list(faulty)}

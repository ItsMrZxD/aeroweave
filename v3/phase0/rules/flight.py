"""Fly one seed with one arm and say what became of every drone.

A drone that arrives leaves the traffic: the step after it reaches its goal its
battery is emptied (a fault the engine already has), so it lands, stops being a
neighbour and can no longer collide. The engine counts that as a drone lost to
its battery, so "lost" here means lost to a crash, and the two are kept apart.
"""

from brains import make_brain
from rule import Ruled
from world import check_allowed

from aeroweave import CEngine, EV_GOAL_REACHED, run

LAND_STRENGTH = 1e9     # times the normal drain: empty within one physics tick

_engine = None


def engine():
    """One per process."""
    global _engine
    if _engine is None:
        _engine = CEngine()
    return _engine


class Arrivals:
    """Hook: notes who reached the goal and when, and takes them out of the air."""

    def reset(self, info):
        self.times = {}         # drone id -> s
        self.pending = []

    def before_step(self, t, world_view):
        for drone_id in self.pending:
            world_view.inject("battery_drain", drone_id, strength=LAND_STRENGTH)
        self.pending = []

    def after_step(self, t, truth, events):
        for event in events:
            if event.type == EV_GOAL_REACHED and event.drone_id not in self.times:
                self.times[event.drone_id] = event.time
                self.pending.append(event.drone_id)


def run_world(world, rule, stage, final=False, hooks=(), on_obs=None):
    """(RunResult, Arrivals) of one flight."""
    check_allowed(stage, world.layout, world.kinds, world.seed, final)

    def brain(drone_id):
        return make_brain(world.kinds[drone_id], stage)

    arrivals = Arrivals()
    result = run(world.scenario, lambda: Ruled(brain, rule, on_obs), world.seed,
                 engine=engine(), record=False, blackbox_seconds=0.02,
                 explain_window=0.02, blackbox_max_files=0, hooks=[arrivals, *hooks])
    if result.error:
        raise RuntimeError(f"seed {world.seed}: {result.error}")
    return result, arrivals


def per_drone(world, result, arrivals):
    """One dict per drone, by id.

    lost: it crashed before arriving. hit: "drone", "ground" or what else it ran
    into. other: the drone it hit. edge: it only touched the edge of the world,
    which stops a drone but never loses it.
    """
    drones = []
    for i, kind in enumerate(world.kinds):
        outcome = result.drones[i]
        arrived = i in arrivals.times
        lost = outcome.lost_cause == "crash" and not arrived
        hit, _, other = (outcome.hit or "").partition(" ")
        drones.append({
            "kind": kind,
            "lost": lost,
            "hit": (hit or None) if lost else None,
            "other": int(other) if lost and other else None,
            "lost_at": outcome.lost_at if lost else None,
            "arrived": arrived,
            "time": arrivals.times.get(i),
            "edge": outcome.hit == "edge",
        })
    return drones


def fly(world, rule, stage, final=False):
    result, arrivals = run_world(world, rule, stage, final)
    return {"seed": world.seed, "layout": world.layout,
            "drones": per_drone(world, result, arrivals)}

"""M6: radio outcomes and exact link metrics, controller notes, the black box,
failure explanations and their aggregation (no DLL), then the real engine
(build it first: build.ps1)."""

import functools
import json
import math
import pathlib
import random
import sys
import tempfile
import unittest
from dataclasses import replace
from unittest import mock

ROOT = pathlib.Path(__file__).resolve().parents[1]
for folder in ("python", "examples", "tests"):
    sys.path.insert(0, str(ROOT / folder))

from aeroweave import (CAUSE_BASE_LOSS, CAUSE_FAULT, CAUSE_JAMMING, DRONE_ACTIVE,
                       LINK_RADIO, OBS_POSITION, OUT_DELIVERED, OUT_LOST, OUT_OUT_OF_RANGE,
                       CEngine, Command, DroneController, FleetController, RadioOutcome,
                       State, ToyEngine, experiment, explain, run)
from aeroweave.blackbox import Step, _Sample
from aeroweave.cengine import DEFAULT_DLL
from aeroweave.explain import CAUSES, FACTORS, PRIORITY, primary_cause
from aeroweave.metrics import deterministic
from fake_engine import FakeEngine
from flocking import Flocking
from go_to_waypoint import GoToWaypoint
from orca import Orca, orca_line, solve, solve_checked

SCENARIOS = ROOT / "scenarios"
EAST = Command.velocity(1, 0)
GROUND = {"x": 0, "y": 0, "range": 150, "loss": 0.0, "delay": 0.1}


def scenario(drones=((10, 10), (14, 10)), kind=None, sensors=None, **changes):
    """Drones at these places, 10 Hz, 4 s, neighbour sensor of 10 m."""
    quad = {"max_speed": 10, "max_accel": 100,
            "sensors": {"neighbour_range": 10, **(sensors or {})}, "radio": {"range": 50}}
    base = {
        "format": 1, "name": "m6", "world": {"width": 100, "height": 100},
        "control_hz": 10, "time_limit": 4,
        "drone_types": {"quad": {**quad, **(kind or {})}},
        "drones": [{"id": i, "type": "quad", "x": x, "y": y}
                   for i, (x, y) in enumerate(drones)],
    }
    base.update(changes)
    return base


class East(DroneController):
    def step(self, obs):
        return EAST


class Closing(DroneController):
    """Drone 0 flies east at 1 m/s, the others west."""

    def step(self, obs):
        return Command.velocity(1 if obs.drone_id == 0 else -1, 0)


class Talk(DroneController):
    """Broadcasts every step."""

    def step(self, obs):
        return Command.velocity(1, 0, [(-1, 1)])


class Fleet(FleetController):
    def step(self, fleet_obs):
        return {i: EAST for i in fleet_obs}


class Inject:
    """Injects one fault when the time comes."""

    def __init__(self, at, fault, drone, duration=0.0):
        self.fault = (at, fault, drone, duration)
        self.done = False

    def before_step(self, t, world_view):
        at, fault, drone, duration = self.fault
        if not self.done and t >= at - 1e-9:
            self.done = True
            world_view.inject(fault, drone, duration)


def head_on(step=35, **kw):
    """An engine in which drones 0 and 1 collide after `step` steps."""
    return FakeEngine(crash={step: [(0, 1)]}, **kw)


def blind(observer, other, from_step=0, to_step=10 ** 9):
    """A sense tamper: `observer` does not see `other` for these senses."""
    def sense(step, observations):
        if not from_step <= step < to_step:
            return observations
        return [replace(o, neighbours=tuple(n for n in o.neighbours
                                            if n.other_id != other))
                if o.drone_id == observer else o for o in observations]
    return sense


def tamper(drone, change, from_step=0):
    """A sense tamper: change(obs) -> obs for one drone."""
    def sense(step, observations):
        return [change(o) if o.drone_id == drone and step >= from_step else o
                for o in observations]
    return sense


def factors(failure):
    return {f["name"]: f for f in failure["factors"]}


def present(failure):
    return [f["name"] for f in failure["factors"] if f["present"]]


class Base(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.temp = pathlib.Path(temp.name)
        self.runs = self.temp / "runs"

    def run_it(self, sc=None, controller=East, engine=None, seed=0, **kw):
        return run(sc or scenario(), controller, seed, engine=engine or FakeEngine(),
                   runs_dir=self.runs, **kw)

    def failure(self, result, drone=0):
        return next(f for f in result.failures if f["drone"] == drone)

    @staticmethod
    def read(path):
        return json.loads(path.read_text(encoding="utf-8"))

    @staticmethod
    def lines(path):
        return [json.loads(line) for line in path.read_text(encoding="utf-8").splitlines()]


# --- radio outcomes ------------------------------------------------------------

class TestRadioMetrics(Base):
    def test_names(self):
        o = RadioOutcome(1.0, 1.0, LINK_RADIO, 3, 0, 1, OUT_LOST,
                         CAUSE_BASE_LOSS | CAUSE_JAMMING)
        self.assertEqual((o.link_name, o.outcome_name, o.causes),
                         ("radio", "lost", ("base", "jamming")))

    def test_radio_counts_per_receiver_and_message(self):
        def fate(link, from_id, to_id, step):
            if to_id == 1:
                return OUT_LOST, CAUSE_BASE_LOSS | CAUSE_FAULT
            if to_id == 2:
                return OUT_OUT_OF_RANGE, 0
            return None

        sc = scenario(((10, 10), (20, 10), (30, 10)), time_limit=0.5)
        m = self.run_it(sc, Talk, FakeEngine(radio=fate)).metrics
        # 5 steps, 3 senders, 2 receivers each.
        self.assertEqual(m["radio"], {
            "sent": 30, "delivered": 10, "out_of_range": 10, "lost": 10,
            "receiver_gone": 0, "sender_gone": 0,
            "lost_by_cause": {"base": 10, "fault": 10, "jamming": 0},
            "delivery_rate": 1 / 3})
        # The old keys count as before: envelopes, and messages nobody got.
        self.assertEqual((m["messages_sent"], m["messages_delivered"],
                          m["messages_lost"]), (15, 10, 5))

    def test_no_radio_block_without_messages_or_outcomes(self):
        self.assertNotIn("radio", self.run_it().metrics)
        self.assertNotIn("radio", self.run_it(scenario(time_limit=0.5), Talk,
                                              ToyEngine()).metrics)

    def test_ground_link_rates_are_exact(self):
        def fate(link, from_id, to_id, step):
            if to_id == 1:                       # the uplink to drone 1
                return OUT_LOST, CAUSE_FAULT
            return None

        m = self.run_it(scenario(ground=GROUND), Fleet(),
                        FakeEngine(lag=0, radio=fate)).metrics
        link = m["ground_link"]
        self.assertEqual(link["downlink_delivery_rate"], 1.0)
        self.assertEqual(link["uplink_delivery_rate"], 0.5)
        self.assertNotIn("radio", m)


# --- notes ----------------------------------------------------------------------

class Noter(DroneController):
    def reset(self, drone_id, info):
        self.note("in_reset", 1)
        self.count = 0

    def step(self, obs):
        self.count += 1
        if obs.drone_id == 0:
            self.note("count", self.count)
            self.note("pair", (obs.x, 2))
            self.note("text", "hi")
            self.note("nothing", None)
        return EAST


class TestNotes(Base):
    def test_values(self):
        controller = East()
        for key, value in (("a", 1), ("b", 1.5), ("c", True), ("d", None), ("e", "x"),
                           ("f", [1] * 16), ("g", (1.0, 2))):
            controller.note(key, value)
        notes = controller._take_notes()
        self.assertEqual((notes["f"], notes["g"]), ([1] * 16, [1.0, 2]))
        self.assertIsNone(controller._take_notes())

    def test_limits(self):
        controller = East()
        for bad in ([1] * 17, {"a": 1}, ["text"], [True], math.nan, [math.inf],
                    object(), [[1]]):
            with self.assertRaises(ValueError, msg=repr(bad)):
                controller.note("k", bad)
        with self.assertRaises(ValueError):
            controller.note(1, 1)
        for i in range(32):
            controller.note(f"k{i}", i)
        controller.note("k0", 5)                  # a key it has: fine
        with self.assertRaisesRegex(ValueError, "more than 32"):
            controller.note("one more", 1)

    def test_fleet_limit_is_per_drone(self):
        fleet = Fleet()
        for i in range(32):
            fleet.note(0, f"k{i}", i)
        fleet.note(1, "other", 1)
        with self.assertRaises(ValueError):
            fleet.note(0, "one more", 1)
        with self.assertRaises(ValueError):
            fleet.note("0", "k", 1)
        self.assertEqual(sorted(fleet._take_notes()), [0, 1])

    def test_too_many_notes_are_a_controller_error(self):
        class Chatty(East):
            def step(self, obs):
                for i in range(33):
                    self.note(f"k{i}", i)
                return EAST

        result = self.run_it(controller=Chatty)
        self.assertEqual(result.verdict, "error")
        self.assertIn("more than 32", result.error)

    def test_frames_only_when_asked(self):
        frames = self.lines(self.run_it(controller=Noter, record_notes=True).path
                            / "frames.jsonl")
        self.assertEqual(frames[0]["notes"], {})
        self.assertEqual(frames[1]["notes"],
                         {"0": {"count": 1, "pair": [10.0, 2], "text": "hi",
                                "nothing": None}})
        self.assertEqual(frames[2]["notes"]["0"]["count"], 2)

    def test_frames_are_unchanged_without_record_notes(self):
        noted = self.run_it(controller=Noter).path / "frames.jsonl"
        plain = self.run_it(controller=East).path / "frames.jsonl"
        self.assertEqual(noted.read_bytes(), plain.read_bytes())

    def test_fleet_notes(self):
        class Noting(Fleet):
            def step(self, fleet_obs):
                self.note(1, "seen", len(fleet_obs))
                return super().step(fleet_obs)

        frames = self.lines(self.run_it(controller=Noting(), record_notes=True).path
                            / "frames.jsonl")
        self.assertEqual(frames[1]["notes"], {"1": {"seen": 2}})

    def test_orca_notes_and_the_same_commands(self):
        engine = FakeEngine()
        result = self.run_it(controller=Orca, engine=engine, record_notes=True,
                             sc=scenario(mission={"waypoints": [
                                 {"drone": 0, "x": 40, "y": 10}]}))
        note = self.lines(result.path / "frames.jsonl")[1]["notes"]["0"]
        self.assertEqual(sorted(note), ["chosen", "half_planes", "infeasible",
                                        "nearest", "preferred"])
        self.assertEqual((note["half_planes"], note["infeasible"], note["nearest"]),
                         (1, False, 4.0))
        sent = engine.worlds[0].commands_seen[0][0]
        self.assertEqual(note["chosen"], [sent.a, sent.b])

    def test_orca_infeasible_flag(self):
        # Boxed in: neighbours overlapping on both sides.
        lines = [orca_line((0, 0), (x, 0), (0, 0), 3.0, 2.0, 0.1) for x in (0.5, -0.5)]
        velocity, infeasible = solve_checked(lines, 1.0, (1.0, 0.0))
        self.assertTrue(infeasible)
        self.assertEqual(velocity, solve(lines, 1.0, (1.0, 0.0)))
        self.assertEqual(solve_checked([], 5, (3.0, 0.0)), ((3.0, 0.0), False))

    def test_flocking_notes_add_up_to_the_command(self):
        engine = FakeEngine()
        sc = scenario(((10, 10), (11, 10.5), (14, 12)),
                      mission={"waypoints": [{"drone": 0, "x": 40, "y": 10}]})
        result = self.run_it(sc, Flocking, engine, record_notes=True)
        note = self.lines(result.path / "frames.jsonl")[1]["notes"]["0"]
        self.assertEqual(sorted(note), ["alignment", "cohesion", "goal", "separation"])
        sent = engine.worlds[0].commands_seen[0][0]
        total = [sum(vector[axis] for vector in note.values()) for axis in (0, 1)]
        scale = min(1.0, 10 / math.hypot(*total))
        self.assertAlmostEqual(total[0] * scale, sent.a)
        self.assertAlmostEqual(total[1] * scale, sent.b)
        self.assertNotEqual(note["separation"], [0.0, 0.0])


# --- the black box -------------------------------------------------------------

class TestBlackBox(Base):
    def index(self, result):
        return self.read(result.path / "blackbox" / "index.json")

    def entries(self, result, name):
        return self.lines(result.path / "blackbox" / name)

    def test_nothing_without_a_trigger(self):
        result = self.run_it()
        self.assertFalse((result.path / "blackbox").exists())
        said = self.read(result.path / "explanations.json")
        self.assertEqual(said.pop("normal_windows"), list(result.normal_windows))
        self.assertEqual(said, {"format": 1, "window": 3.0, "failures": []})
        self.assertEqual(result.metrics["failure_causes"], {})

    def test_collision_writes_both_drones_and_merges(self):
        sc = scenario(((10, 10), (14, 10), (80, 80)), time_limit=8)
        result = self.run_it(sc, Talk, head_on(60))
        self.assertEqual(self.index(result), [
            {"drone": 0, "t": 6.0, "event": "collision", "file": "d0_t6.00.jsonl"},
            {"drone": 1, "t": 6.0, "event": "collision", "file": "d1_t6.00.jsonl"}])
        self.assertEqual(sorted(p.name for p in (result.path / "blackbox").iterdir()),
                         ["d0_t6.00.jsonl", "d1_t6.00.jsonl", "index.json"])
        # One failure each: the drone_lost of a crash is part of the collision.
        self.assertEqual([(f["drone"], f["event"], f["other"]) for f in result.failures],
                         [(0, "collision", 1), (1, "collision", 0)])
        entries = self.entries(result, "d0_t6.00.jsonl")
        # The last 5 s, up to the step it crashed in.
        self.assertEqual(len(entries), 50)
        self.assertAlmostEqual(entries[0]["t"], 1.0)
        self.assertAlmostEqual(entries[-1]["t"], 5.9)

    def test_entry_contents(self):
        sc = scenario(((10, 10), (14, 10), (80, 80)),
                      kind={"sensors": {"neighbour_range": 10,
                                        "range": {"beams": 3, "max_range": 9}}})
        result = self.run_it(sc, Talk, head_on(20), hooks=[Inject(1.0, "gps_noise", 0)])
        entry = self.entries(result, "d0_t2.00.jsonl")[15]
        self.assertEqual(list(entry), ["t", "truth", "obs", "cmd", "send", "notes",
                                       "radio", "faults", "others"])
        self.assertEqual(entry["truth"]["status"], 0)
        self.assertAlmostEqual(entry["truth"]["x"], 11.5)
        obs = entry["obs"]
        self.assertEqual(obs["fresh"], ["position", "velocity", "heading", "battery"])
        self.assertEqual([n[0] for n in obs["neighbours"]], [1, 2])
        self.assertEqual(obs["ranges"], [9, -1, 9])
        self.assertEqual(len(obs["messages"]), 2)
        self.assertEqual((entry["cmd"], entry["send"]), ([1, 1.0, 0.0], [-1]))
        self.assertEqual(entry["faults"], ["gps_noise"])
        # Sent by it or to it: its broadcast to two, and one from each of the others.
        self.assertEqual(sorted((r[4], r[5], r[6]) for r in entry["radio"]),
                         [(0, 1, "delivered"), (0, 2, "delivered"),
                          (1, 0, "delivered"), (2, 0, "delivered")])
        # Within 1.5 x 10 m only.
        self.assertEqual([o[0] for o in entry["others"]], [1])
        self.assertEqual(self.entries(result, "d0_t2.00.jsonl")[5]["faults"], [])

    def test_radius_without_a_neighbour_sensor(self):
        sc = scenario(((10, 10), (29, 10), (31, 10)),
                      kind={"sensors": {}})
        result = self.run_it(sc, engine=FakeEngine(collide_at=[5]))
        entry = self.entries(result, "d0_t0.50.jsonl")[0]
        self.assertEqual([o[0] for o in entry["others"]], [1])

    def test_a_drone_that_flies_on_is_recorded_one_second_more(self):
        result = self.run_it(engine=FakeEngine(collide_at=[10]))
        entries = self.entries(result, "d0_t1.00.jsonl")
        self.assertAlmostEqual(entries[-1]["t"], 1.9)
        self.assertEqual(len(entries), 20)

    def test_triggers_in_one_window_merge(self):
        result = self.run_it(engine=FakeEngine(collide_at=[10, 15, 30]))
        self.assertEqual([(e["drone"], e["t"]) for e in self.index(result)],
                         [(0, 1.0), (1, 1.0), (0, 3.0), (1, 3.0)])
        self.assertEqual(len(result.failures), 6)

    def test_end_of_run_writes_what_waits(self):
        result = self.run_it(engine=FakeEngine(collide_at=[38]))
        self.assertAlmostEqual(self.entries(result, "d0_t3.80.jsonl")[-1]["t"], 3.9)

    def test_blackbox_seconds(self):
        result = self.run_it(engine=head_on(30), blackbox_seconds=1.0)
        self.assertEqual(len(self.entries(result, "d0_t3.00.jsonl")), 10)
        # The explanation still looks back its own window.
        self.assertAlmostEqual(
            factors(self.failure(result))["saw_it_coming"]["value"], 3.0)

    def test_controller_error(self):
        class Boom(East):
            def step(self, obs):
                self.note("about to", "fail")
                if obs.drone_id == 1 and obs.x > 14.9:
                    raise RuntimeError("boom")
                return EAST

        result = self.run_it(controller=Boom)
        self.assertEqual([(e["drone"], e["event"]) for e in self.index(result)],
                         [(1, "controller_error")])
        last = self.entries(result, self.index(result)[0]["file"])[-1]
        self.assertEqual((last["cmd"], last["notes"]), (None, {"about to": "fail"}))
        (failure,) = result.failures
        self.assertEqual(failure["primary"], "controller_error")
        self.assertIn("RuntimeError: boom", failure["summary"])
        self.assertEqual(result.metrics["failure_causes"], {"controller_error": 1})

    def test_error_in_reset_and_of_a_fleet(self):
        class Unready(East):
            def reset(self, drone_id, info):
                raise ValueError("no")

        class Broken(Fleet):
            def step(self, fleet_obs):
                raise ValueError("no")

        (failure,) = self.run_it(controller=Unready).failures
        self.assertEqual((failure["drone"], failure["primary"]), (0, "controller_error"))
        result = self.run_it(controller=Broken())
        (failure,) = result.failures
        self.assertEqual(failure["drone"], -1)
        self.assertEqual(present(failure), ["controller_error"])
        self.assertTrue(failure["summary"].startswith("The fleet controller raised"))
        self.assertFalse((result.path / "blackbox").exists())

    def test_budget_overrun_only_triggers_in_skip_mode(self):
        log = self.run_it(compute_budget_ms=0)
        self.assertFalse((log.path / "blackbox").exists())
        skip = self.run_it(compute_budget_ms=0, budget_mode="skip")
        # Every step is over: one file per drone and second.
        self.assertEqual([(e["drone"], e["event"]) for e in self.index(skip)],
                         [(0, "budget_overrun"), (1, "budget_overrun")] * 4)
        self.assertEqual(skip.failures, ())

    def test_only_the_first_failures_get_files(self):
        engine = FakeEngine(collide_at=[5, 25])
        sc = scenario(((10, 10), (14, 10), (18, 10)))
        result = self.run_it(sc, engine=engine, blackbox_max_files=4)
        # Drones 0, 1, 2 at 0.5 s, then only drone 0 at 2.5 s.
        self.assertEqual([(e["drone"], e["t"]) for e in self.index(result)],
                         [(0, 0.5), (1, 0.5), (2, 0.5), (0, 2.5)])
        self.assertEqual(len(result.failures), 6)
        none = self.run_it(sc, engine=FakeEngine(collide_at=[5]), blackbox_max_files=0)
        self.assertFalse((none.path / "blackbox").exists())
        self.assertEqual(len(none.failures), 3)
        # Ten by default.
        many = self.run_it(scenario(time_limit=8), engine=FakeEngine(
            collide_at=range(5, 80, 12)))
        self.assertEqual(len(self.index(many)), 10)
        self.assertEqual(len(many.failures), 14)

    def test_overruns_do_not_use_up_the_failures_files(self):
        result = self.run_it(engine=head_on(), compute_budget_ms=0, budget_mode="skip",
                             blackbox_max_files=2)
        self.assertEqual([(e["drone"], e["t"], e["event"]) for e in self.index(result)],
                         [(0, 0.0, "budget_overrun"), (1, 0.0, "budget_overrun"),
                          (0, 3.5, "collision"), (1, 3.5, "collision")])

    def test_record_off_writes_nothing_but_explains(self):
        result = self.run_it(engine=head_on(), record=False)
        self.assertIsNone(result.path)
        self.assertFalse(self.runs.exists())
        self.assertEqual(len(result.failures), 2)
        self.assertEqual(result.metrics["failure_causes"], {"saw_it_coming": 2})

    def test_same_bytes_again(self):
        def go():
            result = self.run_it(controller=Talk, engine=head_on(), record_notes=True,
                                 compute_budget_ms=1000)
            files = sorted((result.path / "blackbox").iterdir())
            files.append(result.path / "explanations.json")
            return [(p.name, p.read_bytes()) for p in files]

        self.assertEqual(go(), go())

    def test_ground_age(self):
        sc = scenario(ground=GROUND)
        result = self.run_it(sc, Fleet(), head_on(30, lag=2, deaf=[1]))
        entries = self.entries(result, "d0_t3.00.jsonl")
        self.assertAlmostEqual(entries[-1]["ground_age"], 0.2)
        self.assertEqual(entries[-1]["obs"]["neighbours"][0][0], 1)   # its own sensors
        self.assertIsNone(self.entries(result, "d1_t3.00.jsonl")[-1]["ground_age"])

    def test_bad_options(self):
        for key in ("blackbox_seconds", "explain_window"):
            for bad in (0, -1, math.inf, None, "5"):
                with self.assertRaisesRegex(ValueError, key):
                    self.run_it(**{key: bad})
        for bad in (-1, 1.5, None, True):
            with self.assertRaisesRegex(ValueError, "blackbox_max_files"):
                self.run_it(blackbox_max_files=bad)


# --- windows of normal flight ----------------------------------------------------

def swarm(count=10, **changes):
    """Drones 20 m apart in a row."""
    return scenario(tuple((10 + 20 * i, 10) for i in range(count)), **changes)


class InjectOn:
    """Injects one fault on several drones at once."""

    def __init__(self, at, fault, drones, duration=0.0):
        self.hooks = [Inject(at, fault, drone, duration) for drone in drones]

    def before_step(self, t, world_view):
        for hook in self.hooks:
            hook.before_step(t, world_view)


def drones_for(windows, number):
    return [w["drone"] for w in windows if w["for_failure"] == number]


class TestNormalWindows(Base):
    def test_three_other_drones_at_the_same_moment(self):
        engine = FakeEngine(crash={50: [(0, 1)], 80: [(2, 3)]})
        result = self.run_it(swarm(time_limit=12), engine=engine)
        windows = result.normal_windows
        self.assertEqual([w["for_failure"] for w in windows],
                         [0] * 3 + [1] * 3 + [2] * 3 + [3] * 3)
        for number, failure in enumerate(result.failures):
            drones = drones_for(windows, number)
            self.assertEqual(drones, sorted(set(drones)))
            gone = {0, 1} | ({2, 3} if failure["t"] > 6 else {failure["drone"]})
            self.assertFalse(gone & set(drones), (number, drones))
        for w in windows:
            self.assertTrue(w["matched"])
            self.assertEqual(w["t"], result.failures[w["for_failure"]]["t"])
            self.assertEqual(list(w), ["drone", "t", "factors", "matched", "for_failure"])
        saved = self.read(result.path / "explanations.json")["normal_windows"]
        self.assertEqual(saved, list(windows))

    def test_a_drone_that_fails_within_a_second_is_not_matched(self):
        def go(at):
            return self.run_it(swarm(4, time_limit=12), engine=head_on(50),
                               hooks=[Inject(at, "drone_failure", 2)])

        soon = go(5.5)
        self.assertEqual([drones_for(soon.normal_windows, n) for n in range(3)],
                         [[3], [3], [3]])
        later = go(6.5)
        self.assertEqual([drones_for(later.normal_windows, n) for n in range(2)],
                         [[2, 3], [2, 3]])

    def test_a_random_window_where_no_drone_can_be_matched(self):
        result = self.run_it(scenario(time_limit=12), engine=head_on(80))
        windows = result.normal_windows
        self.assertEqual([(w["for_failure"], w["matched"]) for w in windows],
                         [(0, False), (1, False)])
        for w in windows:
            # A whole window, over a second before the drones were lost at 8 s.
            self.assertTrue(3.0 - 1e-9 <= w["t"] < 7.0, w)

    def test_none_at_all(self):
        self.assertEqual(self.run_it(swarm()).normal_windows, ())       # no failure
        # Lost at 2 s: nobody else, and no whole window before that.
        self.assertEqual(self.run_it(engine=head_on(20)).normal_windows, ())

    def test_the_seed_decides(self):
        def go(seed):
            return self.run_it(swarm(), engine=head_on(), seed=seed,
                               record=False).normal_windows

        self.assertEqual(go(1), go(1))
        self.assertGreater(len({str(go(seed)) for seed in range(6)}), 1)

    def test_factors_are_computed_in_them(self):
        sc = swarm(4, wind={"steady": [3, 0]})
        result = self.run_it(sc, engine=head_on(), hooks=[Inject(0.0, "radio_loss", 2)])
        self.assertEqual(len(result.normal_windows), 4)
        for w in result.normal_windows:
            expected = ["fault_active", "wind"] if w["drone"] == 2 else ["wind"]
            self.assertEqual(w["factors"], expected)

    def fault_rates(self, faulty):
        """fault_active of three crashes, with a harmless fault on the `faulty`
        drones from 4 s to 5.5 s: just when they happen."""
        engine = FakeEngine(crash={50: [(0, 1), (2, 3), (4, 5)]})
        result = self.run_it(swarm(12, time_limit=9), engine=engine,
                             hooks=[InjectOn(4.0, "radio_loss", faulty, 1.5)])
        job = dict.fromkeys(("scenario", "variant", "controller", "seed"), 0)
        line = experiment._line(job, result.verdict, None, None, result.metrics,
                                result.failures, result.normal_windows)
        return experiment.why([line])["factor_rates"]["fault_active"]

    def test_a_fault_everyone_has_just_then_does_not_stand_out(self):
        rates = self.fault_rates(range(12))
        self.assertEqual((rates["failures"], rates["normal"], rates["stands_out"]),
                         (1.0, 1.0, False))
        # The same fault on the drones that crashed, and only them, does.
        rates = self.fault_rates(range(6))
        self.assertEqual((rates["failures"], rates["normal"], rates["stands_out"]),
                         (1.0, 0.0, True))

    def test_the_sample_is_fair(self):
        counts = [0] * 50
        for seed in range(4000):
            sample = _Sample(5, seed)
            for first in range(0, 50, 7):           # offered in uneven lots
                sample.offer(list(range(first, min(first + 7, 50))), lambda c: c)
            self.assertEqual(len(set(sample.items)), 5)
            for item in sample.items:
                counts[item] += 1
        # Each of the 50 is expected 400 times (standard deviation about 19).
        self.assertTrue(all(320 < n < 480 for n in counts), counts)


# --- the factors ----------------------------------------------------------------

class TestFactors(Base):
    def crash(self, sc=None, controller=East, **kw):
        engine = {key: kw.pop(key) for key in ("radio", "sense", "slow", "lag", "deaf")
                  if key in kw}
        return self.run_it(sc, controller, head_on(**engine), **kw)

    def test_saw_it_coming(self):
        failure = self.failure(self.crash())
        self.assertEqual((failure["primary"], present(failure)),
                         ("saw_it_coming", ["saw_it_coming"]))
        self.assertEqual([f["name"] for f in failure["factors"]], list(FACTORS))
        self.assertEqual((failure["t"], failure["other"], failure["event"]),
                         (3.5, 1, "collision"))
        self.assertEqual(failure["summary"], "Drone 0 hit drone 1 at 3.50 s; first flagged factor: it had seen "
                                             "drone 1 for 3.0 s and still hit it.")

    def test_seen_too_briefly_is_unexplained(self):
        # A window of 0.2 s cannot hold a quarter of a second of seeing.
        failure = self.failure(self.crash(explain_window=0.2))
        self.assertEqual((failure["primary"], present(failure)), ("unexplained", []))
        self.assertIn("none of the checked factors", failure["summary"])

    def test_saw_it_coming_needs_half_the_steps_in_range(self):
        # Steps 0.5 to 3.4 s are in the window; seen from step 20 on: half of them.
        half = self.failure(self.crash(sense=blind(0, 1, 0, 20)))
        self.assertEqual(present(half), ["saw_it_coming"])
        self.assertAlmostEqual(factors(half)["saw_it_coming"]["value"], 1.5)
        less = self.failure(self.crash(sense=blind(0, 1, 0, 21)))
        self.assertEqual((less["primary"], present(less)), ("unexplained", []))

    def closing(self, unseen=(), engine=None, other=1, sc=None):
        """Drones 0 and 1 fly at each other from 10.05 m apart, 1 m/s each, and
        collide at 3.5 s. Drone 0 does not see `other` at the `unseen` senses.
        They are under 2 s from contact at senses 28 to 34."""
        sc = sc or scenario(((10, 10), (20.05, 10)))

        def sense(step, observations):
            if step in unseen:
                return blind(0, other)(0, observations)
            return observations

        engine = engine or head_on(sense=sense)
        return self.failure(self.run_it(sc, Closing, engine))

    def test_missed_neighbour_it_hit(self):
        failure = self.closing(range(28, 35))
        found = factors(failure)["missed_neighbour"]
        self.assertEqual((failure["primary"], found["value"]),
                         ("missed_neighbour",
                          {"missed": 7, "critical": 7, "longest_gap": 7}))
        self.assertEqual(found["detail"],
                         "it did not see drone 1 (the drone it hit) at 7 of the 7 steps "
                         "in which they were less than 2 s from contact (longest gap 7 "
                         "steps)")
        self.assertFalse(factors(failure)["saw_it_coming"]["present"])

    def test_missed_needs_two_critical_steps(self):
        def missed(*unseen):
            found = factors(self.closing(unseen))["missed_neighbour"]
            return found["present"], found["value"]["missed"], found["value"]["longest_gap"]

        self.assertEqual(missed(30), (False, 1, 1))
        self.assertEqual(missed(30, 33), (True, 2, 1))
        self.assertEqual(missed(30, 31), (True, 2, 2))
        # While there was still more than 2 s to go it does not matter.
        self.assertEqual(missed(*range(5, 28)), (False, 0, 0))

    def test_scattered_misses_are_seen(self):
        chance = random.Random(1)

        def sense(step, observations):
            if chance.random() < 0.3:
                return blind(0, 1)(0, observations)
            return observations

        failure = self.closing(engine=head_on(175, sense=sense),
                               sc=scenario(((10, 10), (20.05, 10)), control_hz=50))
        value = factors(failure)["missed_neighbour"]["value"]
        self.assertEqual(failure["primary"], "missed_neighbour")
        self.assertTrue(2 <= value["missed"] < value["critical"] / 2, value)
        self.assertLess(value["longest_gap"], 8, value)

    def test_only_a_drone_that_closes_in_can_be_missed(self):
        # Side by side: blind to it all along, but never on the way to contact.
        failure = self.failure(self.crash(sense=blind(0, 1)))
        self.assertEqual(factors(failure)["missed_neighbour"]["value"]["critical"], 0)
        self.assertNotIn("missed_neighbour", present(failure))

    def test_in_a_crash_only_the_drone_it_hit_counts(self):
        sc = scenario(((10, 10), (20.05, 10), (19, 11)))
        failure = self.closing(range(20, 35), other=2, sc=sc)
        self.assertNotIn("missed_neighbour", present(failure))

    def test_otherwise_the_drone_nearest_to_contact_counts(self):
        # Drone 2 flies at drone 0 too, but from further away.
        sc = scenario(((10, 10), (20.05, 10), (23, 10)))

        def lost(other):
            engine = FakeEngine(collide_at=[35], sense=blind(0, other))
            return self.closing(engine=engine, sc=sc)

        near = lost(1)
        self.assertEqual(near["primary"], "missed_neighbour")
        self.assertNotIn("the drone it hit", near["summary"])
        self.assertNotIn("missed_neighbour", present(lost(2)))

    def test_out_of_range_is_not_missed(self):
        sc = scenario(((10, 10), (20.05, 10)), sensors={"neighbour_range": 3})
        failure = self.closing(range(0, 35), sc=sc)
        self.assertEqual(present(failure), [])

    def test_degraded_sensors_are_context(self):
        sc = scenario(sensors={"neighbour_miss": 0.3, "velocity_bias": 0.1,
                               "heading_drift": 0, "position_rate": 5,
                               "range": {"beams": 2, "p_short": 0.02, "p_max": 0}})
        failure = self.failure(self.crash(sc))
        found = factors(failure)["degraded_sensors"]
        self.assertEqual(found["value"], ["neighbour_miss=0.3", "velocity_bias=0.1",
                                          "position_rate=5", "p_short=0.02"])
        # Never the primary cause, and no bar to saw_it_coming.
        self.assertEqual((failure["primary"], present(failure)),
                         ("saw_it_coming", ["degraded_sensors", "saw_it_coming"]))
        alone = self.failure(self.crash(sc, explain_window=0.2))
        self.assertEqual((alone["primary"], present(alone)),
                         ("unexplained", ["degraded_sensors"]))
        fine = self.failure(self.crash(scenario(sensors={"position_rate": 10})))
        self.assertEqual(factors(fine)["degraded_sensors"]["value"], [])
        self.assertNotIn("degraded_sensors", present(fine))
        self.assertEqual(
            experiment.scenario_conditions(sc) - {"neighbour_sensor", "radio"},
            {"neighbour_miss", "velocity_bias", "slow_position", "range_finder",
             "range_errors"})

    def test_neighbour_error(self):
        def wrong(obs):
            return replace(obs, neighbours=tuple(n._replace(dy=n.dy + 2.0)
                                                 for n in obs.neighbours))

        failure = self.failure(self.crash(sense=tamper(0, wrong)))
        self.assertEqual(failure["primary"], "neighbour_error")
        self.assertAlmostEqual(factors(failure)["neighbour_error"]["value"], 2.0)
        # Noisier sensors are allowed more.
        sc = scenario(sensors={"neighbour_noise": 1.1})
        failure = self.failure(self.crash(sc, sense=tamper(0, wrong)))
        self.assertNotIn("neighbour_error", present(failure))

    def test_a_single_bad_reading_averages_out(self):
        def spike(step, observations):
            if step != 30:
                return observations
            return [replace(o, x=o.x + 8, neighbours=tuple(
                n._replace(dy=n.dy + 8) for n in o.neighbours)) for o in observations]

        failure = self.failure(self.crash(sense=spike))
        # Gone from the mean, but not from the spread.
        self.assertEqual(present(failure), ["gps_noisy"])
        # 8 m once in the ten readings of a second.
        self.assertAlmostEqual(factors(failure)["gps_error"]["value"]["error"], 0.8)
        self.assertAlmostEqual(factors(failure)["neighbour_error"]["value"], 0.8)

    def test_white_noise_is_not_a_factor(self):
        noise = random.Random(5)

        def white(step, observations):
            made = []
            for o in observations:
                near = tuple(n._replace(dx=n.dx + noise.gauss(0, 0.3),
                                        dy=n.dy + noise.gauss(0, 0.3))
                             for n in o.neighbours)
                made.append(replace(o, x=o.x + noise.gauss(0, 0.5),
                                    y=o.y + noise.gauss(0, 0.5), neighbours=near))
            return made

        # 0 and 1 fly at each other; four more fly along, far away.
        far = tuple((30 + 20 * i, 60) for i in range(4))
        sc = scenario(((10, 10), (20.05, 10), *far), control_hz=50, time_limit=12)
        result = self.run_it(sc, Closing, head_on(175, sense=white))
        wrong = {"gps_error", "gps_noisy", "neighbour_error", "missed_neighbour",
                 "degraded_sensors"}
        self.assertEqual(len(result.failures), 2)
        for failure in result.failures:
            self.assertEqual(present(failure), ["saw_it_coming"])
            self.assertGreater(
                factors(failure)["missed_neighbour"]["value"]["critical"], 20)
        self.assertEqual(len(result.normal_windows), 6)
        for w in result.normal_windows:
            self.assertEqual(wrong & set(w["factors"]), set())

    def test_gps_error(self):
        sense = tamper(0, lambda o: replace(o, x=o.x + 2.5), 20)
        sc = scenario(sensors={"position_noise": 0.5})
        failure = self.failure(self.crash(sc, sense=sense))
        self.assertEqual(failure["primary"], "gps_error")
        self.assertAlmostEqual(factors(failure)["gps_error"]["value"]["error"], 2.5)
        sc = scenario(sensors={"position_noise": 1.5})
        self.assertNotIn("gps_error", present(self.failure(self.crash(sc, sense=sense))))

    def test_no_fresh_position(self):
        def stale(obs):
            return replace(obs, flags=obs.flags & ~OBS_POSITION, x=0.0, y=0.0)

        failure = self.failure(self.crash(sense=tamper(0, stale, 20)))
        value = factors(failure)["gps_error"]["value"]
        self.assertEqual(failure["primary"], "gps_error")
        self.assertEqual(value["error"], 0.0)             # stale readings are not errors
        self.assertAlmostEqual(value["gap"], 1.5)         # fresh at 1.9, crash step 3.4
        self.assertIn("no fresh position", failure["summary"])
        # A gap of one second is allowed.
        short = self.failure(self.crash(sense=tamper(0, stale, 26)))
        self.assertNotIn("gps_error", present(short))

    def test_messages_lost(self):
        def fate(link, from_id, to_id, step):
            if to_id == 0:
                return (OUT_LOST, CAUSE_FAULT) if step % 2 else (OUT_OUT_OF_RANGE, 0)
            return None

        result = self.crash(controller=Talk, radio=fate)
        failure = self.failure(result)
        self.assertEqual(failure["primary"], "messages_lost")
        value = factors(failure)["messages_lost"]["value"]
        self.assertEqual(sum(value["by_outcome"].values()), 30)
        self.assertEqual(value["by_cause"], {"fault": value["by_outcome"]["lost"]})
        # Only what was addressed to the drone itself.
        self.assertNotIn("messages_lost", present(self.failure(result, 1)))

    def test_stale_ground_info(self):
        sc = scenario(ground=GROUND)
        failure = self.failure(self.crash(sc, Fleet(), lag=15))
        self.assertEqual(failure["primary"], "stale_ground_info")
        self.assertAlmostEqual(factors(failure)["stale_ground_info"]["value"], 1.5)
        # Never heard at all: as old as the run.
        failure = self.failure(self.crash(sc, Fleet(), deaf=[0]))
        self.assertAlmostEqual(factors(failure)["stale_ground_info"]["value"], 3.4)
        self.assertIn("messages_lost", FACTORS)
        fresh = self.failure(self.crash(sc, Fleet()))
        self.assertNotIn("stale_ground_info", present(fresh))
        # Without a fleet controller there is no link to be stale.
        self.assertNotIn("stale_ground_info",
                         present(self.failure(self.crash(sc, lag=15))))

    def test_command_not_followed(self):
        failure = self.failure(self.crash(slow={0: 0.1}))          # 0.9 m/s off
        self.assertNotIn("command_not_followed", present(failure))

        class Fast(East):
            def step(self, obs):
                return Command.velocity(40, 0)       # more than max_speed 10

        failure = self.failure(self.crash(controller=Fast, slow={0: 0.2}))
        found = factors(failure)["command_not_followed"]
        self.assertEqual(failure["primary"], "command_not_followed")
        self.assertAlmostEqual(found["value"], 2.0)          # asked 10, flew 8

    def test_commanded_speed_is_clamped(self):
        class TooFast(East):
            def step(self, obs):
                return Command.velocity(40, 0)

        # The fake flies 40 m/s although max_speed is 10: compared with 10.
        failure = self.failure(self.crash(controller=TooFast))
        self.assertAlmostEqual(
            factors(failure)["command_not_followed"]["value"], 30.0)

    def test_fault_active_names_both_drones(self):
        result = self.crash(hooks=[Inject(1.0, "radio_loss", 1),
                                   Inject(0.0, "motor_weak", 0, 0.2)],
                            explain_window=2.0)
        failure = self.failure(result)
        found = factors(failure)["fault_active"]
        self.assertEqual(found["value"], ["radio_loss"])     # motor_weak was over
        self.assertEqual((failure["primary"], found["detail"]),
                         ("fault_active", "radio_loss on drone 1"))
        self.assertEqual(failure["summary"], "Drone 0 hit drone 1 at 3.50 s; first "
                         "flagged factor: a fault was active: radio_loss on drone 1.")
        self.assertIs(failure["correlational"], True)
        both = factors(self.failure(self.crash(
            hooks=[Inject(1.0, "radio_loss", 1), Inject(0.0, "motor_weak", 0)])))
        self.assertEqual(both["fault_active"]["value"], ["radio_loss", "motor_weak"])

    def test_the_sentence_names_active_faults(self):
        result = self.run_it(scenario(((10, 10), (20.05, 10))), Closing,
                             head_on(sense=blind(0, 1, 28)),
                             hooks=[Inject(1.0, "gps_dropout", 0)])
        self.assertEqual(
            self.failure(result)["summary"],
            "Drone 0 hit drone 1 at 3.50 s; first flagged factor: it did not see drone "
            "1 (the drone it hit) at 7 of the 7 steps in which they were less than 2 s "
            "from contact (longest gap 7 steps) (gps_dropout fault active).")

    def test_wind(self):
        zone = {"shape": {"type": "polygon",
                          "points": [[0, 0], [30, 0], [30, 30], [0, 30]]},
                "wind": [0, 4]}
        sc = scenario(wind={"steady": [3, 0], "zones": [zone]})
        failure = self.failure(self.crash(sc))
        self.assertAlmostEqual(factors(failure)["wind"]["value"], 5.0)
        # Context only: never the primary cause, and no bar to saw_it_coming.
        self.assertEqual((failure["primary"], present(failure)),
                         ("saw_it_coming", ["wind", "saw_it_coming"]))
        alone = self.failure(self.crash(sc, explain_window=0.2))
        self.assertEqual((alone["primary"], present(alone)), ("unexplained", ["wind"]))
        calm = scenario(wind={"steady": [2, 0], "zones": [
            {"shape": {"type": "rect", "x": 50, "y": 50, "w": 9, "h": 9},
             "wind": [9, 9]}]})
        self.assertNotIn("wind", present(self.failure(self.crash(calm))))

    def test_budget_overrun(self):
        failure = self.failure(self.crash(compute_budget_ms=0))
        self.assertEqual((failure["primary"], factors(failure)["budget_overrun"]["value"]),
                         ("budget_overrun", 30))

    def test_drone_failure(self):
        result = self.run_it(hooks=[Inject(2.0, "drone_failure", 1)])
        (failure,) = result.failures
        self.assertEqual((failure["event"], failure["drone"], failure["other"],
                          failure["primary"]), ("drone_lost", 1, -1, "drone_failure"))
        self.assertEqual(present(failure), ["drone_failure", "fault_active"])
        self.assertEqual(failure["summary"], "Drone 1 failed at 2.00 s; first flagged "
                         "factor: a drone_failure fault stopped it.")

    def test_battery_empty(self):
        sc = scenario(((10, 10),), kind={"battery": {"hover_drain": 0.5}})
        result = self.run_it(sc)
        (failure,) = result.failures
        self.assertEqual((failure["primary"], present(failure)),
                         ("battery_empty", ["battery_empty"]))
        self.assertIn("ran out of battery", failure["summary"])
        self.assertEqual(result.metrics["failure_causes"], {"battery_empty": 1})

    def test_turn_drones_compare_speed_and_turn_rate(self):
        sc = scenario(((10, 10),), kind={"commands": "turn", "min_speed": 4,
                                         "max_speed": 6, "max_turn_rate": 1.0})
        scene = explain.Scene(sc, 0.1, 3.0)
        failure = explain.Failure(1.0, 0, "collision", what=0)

        def told(speed, rate, flown, turned):
            """Ten steps told (speed, rate), flown at `flown`, turning `turned`."""
            steps = []
            for k in range(10):
                before = State(0, DRONE_ACTIVE, 10, 10, flown, 0, 0.1 * k * turned, 0.3, 1)
                after = replace(before, heading=0.1 * (k + 1) * turned)
                steps.append(Step(0.1 * k, {0: before}, {}, {}, {0: Command.turn(speed, rate)},
                                  {}, {0: after}, [], {}, None, False))
            return factors(explain.explain(failure, steps, scene))["command_not_followed"]

        # Asked for more than it can: compared with 6 m/s and 1 rad/s.
        good = told(20, 5, 6, 1.0)
        self.assertFalse(good["present"], good)
        slow = told(6, 0, 4, 0)
        self.assertTrue(slow["present"])
        self.assertAlmostEqual(slow["value"]["speed"], 2.0)
        straight = told(5, -1, 5, 0.5)
        self.assertTrue(straight["present"])
        self.assertAlmostEqual(straight["value"]["turn_rate"], 1.5)

    def test_priority(self):
        self.assertEqual(sorted(PRIORITY + ("wind", "degraded_sensors")),
                         sorted(FACTORS))
        self.assertEqual(CAUSES, PRIORITY + ("unexplained",))
        for i, name in enumerate(PRIORITY):
            self.assertEqual(primary_cause(set(PRIORITY[i:])), name)
        self.assertEqual(primary_cause(set()), "unexplained")
        self.assertEqual(primary_cause({"wind", "fault_active"}), "fault_active")
        self.assertEqual(primary_cause({"wind"}), "unexplained")


# --- experiments ------------------------------------------------------------------

def line(seed, *primaries, controller="a", normal=()):
    failures = [{"t": 1.0, "drone": i, "event": "collision", "primary": p,
                 "factors": [] if p == "unexplained" else list(dict.fromkeys([p, "wind"]))}
                for i, p in enumerate(primaries)]
    counts = {p: primaries.count(p) for p in primaries}
    return {"scenario": "s", "variant": "base", "controller": controller, "seed": seed,
            "verdict": "fail" if failures else "pass", "error": None, "run": None,
            "metrics": {"success": not failures, "failure_causes": counts},
            "failure_causes": counts, "failures": failures,
            "normal_windows": [{"drone": 0, "t": 5.0, "factors": list(f)}
                               for f in normal]}


class TestWhy(Base):
    def test_why(self):
        why = experiment.why([line(1, "messages_lost", "gps_error"), line(2),
                              line(3, "gps_error", "unexplained")])
        self.assertEqual((why["failures"], why["normal_windows"]), (4, 0))
        self.assertEqual(list(why["primary"]),
                         ["gps_error", "messages_lost", "unexplained"])
        top = why["primary"]["gps_error"]
        self.assertEqual((top["count"], top["share"]), (2, 0.5))
        self.assertAlmostEqual(top["ci_low"], 0.15004, places=4)
        self.assertAlmostEqual(top["ci_high"], 0.84996, places=4)
        self.assertEqual(list(why["factor_rates"]), list(FACTORS))
        # Without normal flight to compare with, nothing stands out.
        gps = why["factor_rates"]["gps_error"]
        self.assertEqual((gps["failures"], gps["normal"], gps["normal_ci"],
                          gps["stands_out"]), (0.5, None, None, False))
        self.assertAlmostEqual(gps["failures_ci"][0], 0.15004, places=4)
        self.assertEqual(why["factor_rates"]["wind"]["failures"], 0.75)
        self.assertEqual(why["factor_rates"]["battery_empty"]["failures"], 0.0)

    def test_stands_out(self):
        # In all 20 failures: gps_error and wind. In 40 normal windows: wind always,
        # gps_error in 2.
        usual = [("wind", "gps_error")] * 2 + [("wind",)] * 38
        why = experiment.why([line(1, *["gps_error"] * 20, normal=usual)])
        self.assertEqual(why["normal_windows"], 40)
        rates = why["factor_rates"]
        self.assertEqual({name for name, d in rates.items() if d["stands_out"]},
                         {"gps_error"})
        gps = rates["gps_error"]
        self.assertEqual((gps["failures"], gps["normal"]), (1.0, 0.05))
        self.assertGreater(gps["failures_ci"][0], gps["normal_ci"][1])
        self.assertEqual((rates["wind"]["failures"], rates["wind"]["normal"]), (1.0, 1.0))
        # Too few failures to tell: the intervals overlap.
        few = experiment.why([line(1, "gps_error", normal=usual[:4])])
        self.assertFalse(few["factor_rates"]["gps_error"]["stands_out"])

    def test_no_failures(self):
        self.assertEqual(experiment.why([line(1, normal=[("wind",)]), {"metrics": {}}]),
                         {"failures": 0, "normal_windows": 1, "primary": {},
                          "factor_rates": {}})

    def test_report_and_thoroughness(self):
        results = [line(1, "gps_error", normal=[("wind",)] * 5),
                   line(2, "gps_error", "unexplained"), line(1, controller="b")]
        definition = {"name": "x", "rules": [],
                      "controllers": [{"name": "a"}, {"name": "b"}]}
        summary = experiment.summarise(definition, results)
        self.assertEqual(summary["groups"][0]["why"]["failures"], 3)
        self.assertNotIn("failure_causes", summary["groups"][0]["metrics"])
        covered = experiment.thoroughness([], results)
        self.assertEqual(covered["causes"]["covered"], ["gps_error", "unexplained"])
        self.assertIn("fault_active", covered["causes"]["not_covered"])
        self.assertNotIn("wind", covered["causes"]["not_covered"])
        shown = {"name": "x", "start_time": "now", "workers": 1, "python": "3",
                 "git_commit": None, "engine": {"name": "fake", "version": "0"},
                 "scenarios": [{}], "variants": [{}], "controllers": [{}, {}],
                 "seeds": [1, 2], "benchmark": None, "cheat": False,
                 "compute_budget_ms": None, "budget_mode": "log", "rules": []}
        text = experiment.report.text(shown, results, summary, covered)
        section = text[text.index("## Why runs failed"):text.index("## Rules")]
        self.assertIn("### s / base / a", section)
        self.assertIn("3 failures in 2 of 2 runs; 5 windows of normal flight "
                      "(0 not matched in time).", section)
        self.assertIn("| gps_error | 2 | 67% [21, 94] |", section)
        self.assertIn("| factor | in failures | in normal flight (same moments) | "
                      "stands out |", section)
        self.assertIn("| gps_error | 67% [21, 94] | 0% [0, 43] | no |", section)
        self.assertIn("| wind | 67% [21, 94] | 100% [57, 100] | no |", section)
        self.assertIn("Factors show what was going on, not proof of cause; compare "
                      "variants to see cause.", section)
        self.assertIn("No failures: s / base / b.", section)
        self.assertIn("| failure causes | gps_error, unexplained |", text)

    def test_a_job_line_carries_the_failures(self):
        (self.temp / "ctl.py").write_text(
            "from aeroweave import Command, DroneController\n"
            "class Hold(DroneController):\n"
            "    def step(self, obs):\n"
            "        return Command.hold()\n", encoding="utf-8")
        definition = experiment.load_definition({
            "format": 1, "name": "why", "scenarios": [str(self.write(scenario()))],
            "controllers": [{"name": "hold", "file": str(self.temp / "ctl.py"),
                             "class": "Hold"}], "seeds": [1], "record": "all"})
        (job,) = experiment.make_jobs(definition)
        with mock.patch.object(experiment, "_engine",
                               functools.partial(head_on, 20)):
            result = experiment.run_job(job, str(self.runs))
        self.assertEqual(result["failure_causes"], {"saw_it_coming": 2}, result)
        self.assertEqual(result["failures"][0],
                         {"t": 2.0, "drone": 0, "event": "collision",
                          "primary": "saw_it_coming", "factors": ["saw_it_coming"]})
        broken = experiment._failed_job(job, ValueError("x"))
        self.assertEqual((broken["failure_causes"], broken["failures"],
                          broken["normal_windows"]), ({}, [], []))

    def test_blackbox_files(self):
        definition = {"format": 1, "name": "why", "seeds": [1], "record": "all",
                      "scenarios": [str(self.write(scenario()))],
                      "controllers": [{"name": "east",
                                       "file": "examples/go_to_waypoint.py",
                                       "class": "GoToWaypoint"}]}
        for asked, files in ((None, 2), (1, 1), (0, 0)):
            if asked is not None:
                definition["blackbox_files"] = asked
            (job,) = experiment.make_jobs(experiment.load_definition(definition))
            self.assertEqual(job["blackbox_files"], files)
            with mock.patch.object(experiment, "_engine", functools.partial(
                    FakeEngine, collide_at=[5, 25])):
                result = experiment.run_job(job, str(self.runs / str(files)))
            folder = self.runs / str(files) / pathlib.Path(result["run"]).name
            self.assertEqual(len(list((folder / "blackbox").glob("d*.jsonl"))), files)
            self.assertEqual(len(result["failures"]), 4)
        for bad in (-1, 1.5, "2"):
            with self.assertRaisesRegex(experiment.ExperimentError, "blackbox_files"):
                experiment.load_definition({**definition, "blackbox_files": bad})

    def write(self, sc):
        path = self.temp / "scenario.json"
        path.write_text(json.dumps(sc), encoding="utf-8")
        return path


# --- the real engine ------------------------------------------------------------

@unittest.skipUnless(DEFAULT_DLL.exists(),
                     "engine not built (run build.ps1)")
class Real(Base):
    @classmethod
    def setUpClass(cls):
        cls.engine = CEngine()


class TestRealRadio(Real):
    def test_outcomes_add_up(self):
        sc = scenario(((10, 10), (20, 10), (90, 90)), time_limit=2,
                      kind={"radio": {"range": 30, "loss": 0.5}})
        m = self.run_it(sc, Talk, self.engine, seed=1).metrics
        radio = m["radio"]
        # Every message has 2 receivers.
        self.assertEqual(radio["sent"], radio["delivered"] + radio["out_of_range"]
                         + radio["lost"] + radio["receiver_gone"] + radio["sender_gone"])
        self.assertEqual(radio["sent"], 2 * m["messages_sent"])
        self.assertEqual(radio["delivered"], m["messages_delivered"])
        self.assertEqual(radio["lost_by_cause"]["base"], radio["lost"])
        self.assertEqual(radio["out_of_range"], radio["sent"] * 2 // 3)
        self.assertGreater(radio["lost"], 0)

    def test_outcome_objects_and_reading_removes(self):
        sc = scenario(ground=GROUND)
        with self.engine.create(sc) as world:
            world.send([(1, 0, 1)])
            world.step({})
            found = world.radio_outcomes()
            self.assertTrue(all(isinstance(o, RadioOutcome) for o in found))
            sent = [o for o in found if o.link == LINK_RADIO]
            self.assertEqual([(o.msg_id, o.from_id, o.to_id, o.outcome) for o in sent],
                             [(1, 0, 1, OUT_DELIVERED)])
            self.assertEqual(world.radio_outcomes(), [])


class TestRealWhy(Real):
    def test_naive_crossing_is_explained_the_same_twice(self):
        def go():
            result = self.run_it(SCENARIOS / "swarm-crossing.json", GoToWaypoint,
                                 self.engine, seed=1, record_every=50)
            files = sorted((result.path / "blackbox").iterdir())
            files.append(result.path / "explanations.json")
            return result, [(p.name, p.read_bytes()) for p in files]

        result, first = go()
        self.assertEqual(first, go()[1])
        self.assertEqual(len(result.failures), result.metrics["collisions"])
        self.assertEqual(sum(result.metrics["failure_causes"].values()), 20)
        # Nothing but white noise and nothing in the way: mostly it saw the other
        # and flew into it.
        causes = result.metrics["failure_causes"]
        self.assertGreater(causes.get("saw_it_coming", 0), 15, causes)

    def test_white_noise_is_not_a_factor(self):
        wrong = {"gps_error", "gps_noisy", "neighbour_error", "missed_neighbour",
                 "degraded_sensors"}
        for seed in (1, 2, 3):
            result = self.run_it(SCENARIOS / "swarm-crossing.json", GoToWaypoint,
                                 self.engine, seed=seed, record=False)
            for failure in result.failures:
                self.assertEqual(wrong & set(present(failure)), set(), failure)
            self.assertTrue(result.normal_windows)
            for w in result.normal_windows:
                self.assertEqual(wrong & set(w["factors"]), set(), w)

    def test_recording_off_gives_the_same_explanations(self):
        def go(**kw):
            return self.run_it(SCENARIOS / "faults-flock.json", Flocking, self.engine,
                               seed=2, record_every=50, **kw)

        on, off = go(), go(record=False)
        self.assertEqual(on.failures, off.failures)
        self.assertEqual(deterministic(on.metrics), deterministic(off.metrics))
        self.assertTrue(on.failures)


if __name__ == "__main__":
    unittest.main()

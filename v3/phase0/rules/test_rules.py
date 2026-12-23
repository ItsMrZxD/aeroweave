"""Tests of Test 3. Needs the built engine (build.ps1).

    python -m unittest discover -s v3/phase0/rules -v

Flights here use seeds from 90001 up, outside every range of the spec.
"""

import io
import json
import math
import pathlib
import subprocess
import sys
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout

HERE = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))

import brains
import campaign
import flight
import rule as rules
import stats
import world as worlds
from rule import Rule, Ruled, act, closest, gives_way, meeting_angle, most_urgent
from world import LADDER, ExamOnly, World, make_world

from aeroweave import (DRONE_LANDED, EV_COLLISION, EV_DRONE_LOST, Command, Neighbour, Obs)

LOOSE = LADDER[0]
SEED = 90001


def seen(other=1, dx=0.0, dy=0.0, dvx=0.0, dvy=0.0, dz=0.0, dvz=0.0, heading=0.0):
    return Neighbour(other, dx, dy, dvx, dvy, heading, dz, dvz)


def own(*neighbours, vx=5.0, vy=0.0, heading=0.0):
    return Obs(0, 31, 0.0, 0.0, vx, vy, heading, 1.0, tuple(neighbours), z=20.0,
               altitude=20.0)


def head_on(distance=20.0, **changes):
    """Own flies +x at 5 m/s, the other comes back along the same line."""
    values = {"dx": distance, "dvx": -10.0, "heading": math.pi, **changes}
    return seen(**values)


def coming_from(degrees, miss=0.0, seconds=1.5, speed=5.0, other=1):
    """A neighbour whose heading differs by this many degrees and that meets us."""
    a = math.radians(degrees)
    dvx, dvy = speed * math.cos(a) - 5.0, speed * math.sin(a)
    length = math.hypot(dvx, dvy)
    return seen(other, -dvx * seconds - miss * dvy / length,
                -dvy * seconds + miss * dvx / length, dvx, dvy, heading=a)


class Geometry(unittest.TestCase):
    def test_closest_approach(self):
        t, level, height = closest(head_on(20.0, dy=3.0, dz=-1.0))
        self.assertAlmostEqual(t, 2.0)
        self.assertAlmostEqual(level, 3.0)
        self.assertAlmostEqual(height, 1.0)

    def test_height_miss_is_at_the_closest_approach(self):
        t, level, height = closest(head_on(20.0, dz=4.0, dvz=-2.0))
        self.assertGreater(t, 1.9)
        self.assertLess(height, 1.0)

    def test_drawing_apart_is_not_due(self):
        behind = seen(dx=-5.0, dvx=-3.0)
        self.assertLess(closest(behind)[0], 0.0)
        for r in rules.all_rules():
            self.assertIsNone(most_urgent(r, own(behind)))

    def test_when_time_and_miss(self):
        def found(within, n):
            return most_urgent(Rule(within, "any", "both", "stop"), own(n)) is not None

        self.assertTrue(found(2.0, head_on(19.0)))          # 1.9 s
        self.assertFalse(found(2.0, head_on(30.0)))         # 3 s
        self.assertTrue(found(4.0, head_on(30.0)))
        self.assertFalse(found(4.0, head_on(50.0)))
        self.assertTrue(found(2.0, head_on(10.0, dy=3.9)))
        self.assertFalse(found(2.0, head_on(10.0, dy=4.1)))
        self.assertTrue(found(2.0, head_on(10.0, dz=2.4)))
        self.assertFalse(found(2.0, head_on(10.0, dz=2.6)))
        self.assertFalse(found(2.0, head_on(10.0, dz=-2.6)))

    def test_heading_difference(self):
        obs = own()
        for degrees in (0, 44, 46, 90, 134, 136, 180):
            n = coming_from(degrees, speed=7.0)
            self.assertAlmostEqual(meeting_angle(obs, n), degrees, places=6)
            self.assertEqual(rules.is_meeting("head-on", obs, n), degrees > 135)
            self.assertEqual(rules.is_meeting("crossing", obs, n), 45 <= degrees <= 135)
            self.assertTrue(rules.is_meeting("any", obs, n))

    def test_a_hovering_drone_points_along_its_compass(self):
        # Standing, nose north. A drone flying south meets it head-on.
        obs = own(vx=0.05, vy=-0.02, heading=math.pi / 2)
        south = seen(dy=8.0, dvx=-0.05, dvy=-4.0, heading=-math.pi / 2)
        self.assertAlmostEqual(meeting_angle(obs, south), 180.0, delta=1.0)
        # The other one standing: its heading is used.
        obs = own()
        standing = seen(dx=8.0, dvx=-5.0, heading=math.pi / 2)
        self.assertAlmostEqual(meeting_angle(obs, standing), 90.0, places=6)
        # East of a drone that stands nose north is on its right.
        obs = own(vx=0.0, vy=0.0, heading=math.pi / 2)
        self.assertTrue(gives_way("right", obs, seen(dx=3.0)))
        self.assertFalse(gives_way("left", obs, seen(dx=3.0)))

    def test_who(self):
        obs = own()                                 # flying +x
        right, left = seen(dx=5.0, dy=-3.0), seen(dx=5.0, dy=3.0)
        self.assertTrue(gives_way("right", obs, right))
        self.assertFalse(gives_way("left", obs, right))
        self.assertTrue(gives_way("left", obs, left))
        above, below = seen(dz=1.0), seen(dz=-1.0)
        self.assertTrue(gives_way("lower", obs, above))
        self.assertFalse(gives_way("lower", obs, below))
        self.assertTrue(gives_way("higher", obs, below))
        self.assertTrue(gives_way("slower", obs, seen(dvx=2.0)))
        self.assertFalse(gives_way("slower", obs, seen(dvx=-2.0)))
        self.assertTrue(gives_way("both", obs, above))

    def test_the_other_drone_sees_the_mirror(self):
        # Both on a crossing: one sees the other on its right, the other on its left.
        a = own(coming_from(90))
        b = Obs(1, 31, 0.0, 0.0, 0.0, 5.0, math.pi / 2, 1.0,
                (seen(0, -a.neighbours[0].dx, -a.neighbours[0].dy, 5.0, -5.0),))
        sides = [gives_way("right", a, a.neighbours[0]), gives_way("right", b, b.neighbours[0])]
        self.assertEqual(sorted(sides), [False, True])

    def test_most_urgent_matching_neighbour(self):
        late = head_on(30.0, other=1)
        soon = head_on(10.0, other=2, dz=1.0)
        r = Rule(4.0, "any", "both", "stop")
        self.assertEqual(most_urgent(r, own(late, soon)).other_id, 2)
        # The sooner one is not below us, so the rule for the higher takes the other.
        higher = Rule(4.0, "any", "higher", "stop")
        below = head_on(30.0, other=3, dz=-1.0)
        self.assertEqual(most_urgent(higher, own(soon, below)).other_id, 3)

    def test_actions(self):
        command = Command.velocity(3.0, 0.0, 0.5)
        cos, sin = math.cos(math.radians(40)), math.sin(math.radians(40))
        expected = {"slow": (1.2, 0.0, 0.5), "stop": (0.0, 0.0, 0.5),
                    "climb": (3.0, 0.0, 2.0), "descend": (3.0, 0.0, -2.0),
                    "turn-right": (3 * cos, -3 * sin, 0.5), "turn-left": (3 * cos, 3 * sin, 0.5)}
        for what, (a, b, c) in expected.items():
            got = act(what, command)
            self.assertEqual(got.kind, command.kind)
            for x, y in zip((got.a, got.b, got.c), (a, b, c)):
                self.assertAlmostEqual(x, y, msg=what)

    def test_wrapper_changes_the_command_only_on_a_match(self):
        class Brain:
            def reset(self, drone_id, info):
                pass

            def step(self, obs):
                return Command.velocity(2.0, 0.0)

        drone = Ruled(lambda i: Brain(), Rule(2.0, "any", "both", "stop"))
        drone.reset(0, {})
        self.assertEqual(drone.step(own(head_on(10.0))).a, 0.0)
        self.assertEqual(drone.step(own(head_on(90.0))).a, 2.0)
        self.assertEqual(drone.step(own()).a, 2.0)


class Sentences(unittest.TestCase):
    def test_216_rules_with_their_own_ids_and_sentences(self):
        every = rules.all_rules()
        self.assertEqual(len(every), 216)
        self.assertEqual(len({r.id for r in every}), 216)
        texts = [rules.sentence(r) for r in every]
        self.assertEqual(len(set(texts)), 216)
        for text in texts:
            self.assertTrue(text.startswith("When two drones"), text)
            self.assertTrue(text.endswith("."), text)
            self.assertTrue(text.isascii(), text)
        self.assertIn(rules.BOTH_TURN_RIGHT, every)
        self.assertEqual(
            rules.sentence(Rule(2.0, "head-on", "right", "turn-right")),
            "When two drones will be closest within 2 seconds, less than 4 m apart level "
            "and 2.5 m in height, when the two meet head-on, the drone that sees the other "
            "on its right turns 40 degrees right.")


class Worlds(unittest.TestCase):
    def test_same_seed_same_world(self):
        self.assertEqual(make_world(SEED, LOOSE, "screen"), make_world(SEED, LOOSE, "confirm"))
        self.assertNotEqual(make_world(SEED, LOOSE, "screen").scenario,
                            make_world(SEED + 1, LOOSE, "screen").scenario)

    def test_starts_kinds_and_goals_follow_the_spec(self):
        for stage in ("screen", "exam"):
            for level, tight in enumerate(LADDER):
                for seed in range(SEED, SEED + 30):
                    w = make_world(seed, tight, stage)
                    drones = w.scenario["drones"]
                    self.assertEqual(len(drones), 12 if stage == "screen" else 14)
                    pool = worlds.EXAM_KINDS if stage == "exam" else worlds.DISCOVERY_KINDS
                    self.assertEqual(set(w.kinds), set(pool), (stage, level, seed))
                    points = [(d["x"], d["y"], d["z"]) for d in drones]
                    for i, a in enumerate(points):
                        for b in points[i + 1:]:
                            self.assertGreaterEqual(math.dist(a, b), 3.99)
                    angles = worlds.STREAMS[w.layout]
                    for (x, y, z), goal in zip(points, w.scenario["mission"]["waypoints"]):
                        dx, dy = x - worlds.CENTRE, y - worlds.CENTRE
                        # Some stream has it 40 to 90 m out and at most 6 m off.
                        self.assertTrue(any(
                            39.99 <= dx * math.cos(a) + dy * math.sin(a) <= 90.01
                            and abs(dy * math.cos(a) - dx * math.sin(a)) <= 6.01
                            for a in map(math.radians, angles)))
                        self.assertTrue(18.0 <= z <= 22.0)
                        self.assertAlmostEqual(goal["x"] + x, worlds.SIZE, places=6)
                        self.assertAlmostEqual(goal["y"] + y, worlds.SIZE, places=6)

    def test_the_exam_splits_the_seeds_between_its_layouts(self):
        layouts = [worlds.layout_of(seed, "exam") for seed in worlds.SEEDS["exam"]]
        self.assertEqual(layouts.count("three-120"), 100)
        self.assertEqual(layouts.count("two-60"), 100)


class ExamGuard(unittest.TestCase):
    def test_the_exam_kind_is_refused_elsewhere(self):
        for stage in ("calibrate", "screen", "confirm"):
            with self.assertRaises(ExamOnly):
                brains.make_brain("pusher", stage)
            for seed in range(SEED, SEED + 100):
                self.assertNotIn("pusher", make_world(seed, LOOSE, stage).kinds)

    def test_an_exam_world_cannot_be_flown_as_another_stage(self):
        exam = make_world(SEED, LOOSE, "exam")
        for stage in ("calibrate", "screen", "confirm"):
            with self.assertRaises(ExamOnly):
                flight.fly(exam, None, stage)
        # Neither layout nor kind alone gets through.
        for layout in worlds.EXAM_LAYOUTS:
            with self.assertRaises(ExamOnly):
                worlds.check_allowed("screen", layout, ("orca",), SEED)
        with self.assertRaises(ExamOnly):
            worlds.check_allowed("confirm", "four-90", ("orca", "pusher"), SEED)

    def test_exam_seeds_need_final(self):
        with self.assertRaises(ExamOnly):
            make_world(9001, LOOSE, "exam")
        worlds.check_allowed("exam", "two-60", ("pusher",), 9001, final=True)

    def test_discovery_never_loads_the_exam_brain(self):
        code = (f"import sys; sys.path.insert(0, {str(HERE)!r})\n"
                "import campaign, flight, world, rule\n"
                f"for stage in ('calibrate', 'screen', 'confirm'):\n"
                f"    flight.fly(world.make_world({SEED}, world.LADDER[0], stage), None, stage)\n"
                "assert 'pusher' not in sys.modules\n")
        done = subprocess.run([sys.executable, "-c", code], capture_output=True, text=True)
        self.assertEqual(done.returncode, 0, done.stderr)


class Watch:
    """Hook: true states, events and when each drone landed."""

    def __init__(self):
        self.truth = []
        self.events = []
        self.down = set()

    def after_step(self, t, truth, events):
        self.truth.append({s.drone_id: s for s in truth})
        self.events += events
        self.down |= {s.drone_id for s in truth if s.status == DRONE_LANDED}


class Flights(unittest.TestCase):
    def test_the_same_flight_twice(self):
        w = make_world(SEED, LOOSE, "screen")
        r = Rule(4.0, "any", "right", "turn-right")
        self.assertEqual(flight.fly(w, r, "screen"), flight.fly(w, r, "screen"))

    def test_arms_are_paired(self):
        """Same starts, and the same sensor noise step for step, rule or not."""
        errors, firsts, ends = [], [], []
        for r in (None, Rule(4.0, "any", "both", "climb")):
            w = make_world(SEED, LOOSE, "screen")
            watch, seen_obs = Watch(), []
            result, arrivals = flight.run_world(w, r, "screen", hooks=[watch],
                                                on_obs=seen_obs.append)
            mine = [o for o in seen_obs if o.drone_id == 0]
            firsts.append(seen_obs[:12])
            # The reading at step k is made from the true state after step k - 1.
            errors.append([(o.x - s[0].x, o.y - s[0].y, o.vx - s[0].vx, o.altitude - s[0].z)
                           for o, s in zip(mine[1:301], watch.truth)])
            ends.append(flight.per_drone(w, result, arrivals))
        self.assertEqual(firsts[0], firsts[1])
        self.assertEqual(len(errors[0]), 300)
        for a, b in zip(*errors):
            for x, y in zip(a, b):
                self.assertAlmostEqual(x, y, places=9)
        self.assertNotEqual(ends[0], ends[1])       # the rule did something

    def test_what_became_of_each_drone_matches_the_engine(self):
        total_lost = total_arrived = 0
        for seed in range(SEED, SEED + 4):
            for r in (None, Rule(2.0, "any", "lower", "climb")):
                w = make_world(seed, LOOSE, "screen")
                watch = Watch()

                def no_ghosts(obs):
                    # A drone that has landed is nobody's neighbour.
                    self.assertFalse(watch.down & {n.other_id for n in obs.neighbours})

                result, arrivals = flight.run_world(w, r, "screen", hooks=[watch],
                                                    on_obs=no_ghosts)
                drones = flight.per_drone(w, result, arrivals)
                lost = sum(d["lost"] for d in drones)
                arrived = sum(d["arrived"] for d in drones)
                total_lost, total_arrived = total_lost + lost, total_arrived + arrived
                metrics = result.metrics
                self.assertEqual(metrics["drones_lost_by"]["crash"], lost)
                self.assertEqual(metrics["drones_lost_by"]["battery"], arrived)
                self.assertEqual(metrics["waypoints_reached"], arrived)
                self.assertLessEqual(metrics["sim_time"], worlds.TIME_LIMIT)
                gone = {e.drone_id: e.time for e in watch.events if e.type == EV_DRONE_LOST}
                for i, d in enumerate(drones):
                    self.assertFalse(d["lost"] and d["arrived"])
                    if d["arrived"]:
                        self.assertEqual(watch.truth[-1][i].status, DRONE_LANDED)
                        self.assertLess(gone[i] - d["time"], 0.05)     # down at once
                        for e in watch.events:
                            if e.type == EV_COLLISION and i in (e.drone_id, e.other_id):
                                self.assertLess(e.time, d["time"])
                    if d["lost"]:
                        self.assertEqual(d["lost_at"], gone[i])
                        hits = [e for e in watch.events
                                if e.type == EV_COLLISION and e.drone_id == i]
                        self.assertTrue(hits)
                        if d["hit"] == "drone":
                            self.assertIn(d["other"], [e.other_id for e in hits])
        self.assertGreater(total_lost, 0)
        self.assertGreater(total_arrived, 0)

    def test_an_undisturbed_slow_drone_needs_under_half_the_time(self):
        far, off = 90.0, 6.0
        x, y = worlds.CENTRE + far, worlds.CENTRE + off
        base = make_world(SEED, LOOSE, "screen").scenario
        scenario = {**base,
                    "drones": [{"id": 0, "type": "stopper", "x": x, "y": y, "z": 20.0}],
                    "mission": {"waypoints": [{"drone": 0, "x": worlds.SIZE - x,
                                               "y": worlds.SIZE - y,
                                               "radius": worlds.GOAL_RADIUS}]}}
        result, arrivals = flight.run_world(
            World(scenario, ("stopper",), "four-90", SEED), None, "screen")
        self.assertIn(0, arrivals.times)
        self.assertLess(arrivals.times[0], 0.45 * worlds.TIME_LIMIT)
        self.assertEqual(result.metrics["sim_time"], result.metrics["time_to_finish"])


class Statistics(unittest.TestCase):
    def test_identical_arms(self):
        got = stats.compare_counts([3, 0, 2, 5], [3, 0, 2, 5], resamples=500)
        self.assertEqual(got["reduction"], 0.0)
        self.assertEqual(got["fewer_per_seed_interval"], [0.0, 0.0])

    def test_half_as_many(self):
        got = stats.compare_counts([4, 2, 6, 4] * 10, [2, 1, 3, 2] * 10, resamples=500)
        self.assertEqual(got["reduction"], 0.5)
        self.assertEqual(got["reduction_interval"], [0.5, 0.5])
        self.assertGreater(got["fewer_per_seed_interval"][0], 0)
        self.assertEqual(got["fewer_per_seed"], 2.0)

    def test_repeatable_and_no_base_losses(self):
        a, b = [1, 5, 0, 2, 3], [2, 1, 0, 2, 1]
        self.assertEqual(stats.compare_counts(a, b), stats.compare_counts(a, b))
        self.assertIsNone(stats.compare_counts([0, 0], [0, 0])["reduction"])

    def test_trip_times_only_of_drones_that_arrive_in_both(self):
        got = stats.trip_times([[10.0, 20.0, None]], [[11.0, None, 5.0]])
        self.assertEqual(got["both_arrived"], 1)
        self.assertAlmostEqual(got["ratio"], 1.1)


def fake_flights(lost_pushers, lost_others, time):
    """20 seeds, 4 pushers and 10 others each."""
    drones = []
    for kind, total, lost in (("pusher", 4, lost_pushers), ("orca", 10, lost_others)):
        drones += [{"kind": kind, "lost": i < lost, "hit": None, "edge": False,
                    "arrived": i >= lost, "time": None if i < lost else time}
                   for i in range(total)]
    return [{"drones": drones} for _ in range(20)]


class Verdict(unittest.TestCase):
    def test_pass_and_fail_of_each_mark(self):
        base = fake_flights(2, 4, 20.0)
        good = campaign.exam_verdict(base, fake_flights(1, 2, 22.0), base)
        self.assertTrue(good["passed"])
        slow = campaign.exam_verdict(base, fake_flights(1, 2, 24.0), base)
        self.assertFalse(slow["marks"]["d_trips_not_much_longer"]["pass"])
        same_pushers = campaign.exam_verdict(base, fake_flights(2, 1, 20.0), base)
        self.assertTrue(same_pushers["marks"]["a_fewer_lost"]["pass"])
        self.assertFalse(same_pushers["marks"]["b_fewer_pusher_lost"]["pass"])
        little = campaign.exam_verdict(base, fake_flights(1, 4, 20.0), base)
        self.assertFalse(little["marks"]["a_fewer_lost"]["pass"])      # only 17 % fewer
        self.assertFalse(little["passed"])


class CommandLine(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.out = pathlib.Path(temp.name)

    def main(self, *argv):
        with redirect_stdout(io.StringIO()), redirect_stderr(io.StringIO()) as errors:
            code = campaign.main(list(argv))
        return code, errors.getvalue()

    def prepare(self):
        winner = Rule(4.0, "any", "right", "turn-right")
        (self.out / "calibration.json").write_text(json.dumps(
            {"tightness": list(LOOSE), "in_target": True}), encoding="utf-8")
        (self.out / "confirm.json").write_text(json.dumps(
            {"practice": True, "tightness": list(LOOSE),
             "winner": {"rule": list(winner)}}), encoding="utf-8")

    def test_the_exam_is_locked_after_one_go(self):
        self.prepare()
        args = ["exam", "--out", str(self.out), "--seeds", "90001-90002", "--jobs", "1"]
        code, said = self.main(*args)
        self.assertEqual(code, 2)
        self.assertIn("--final", said)
        self.assertFalse((self.out / "exam.lock").exists())
        self.assertEqual(self.main(*args, "--final")[0], 0)
        self.assertTrue((self.out / "exam.lock").exists())
        data = json.loads((self.out / "exam.json").read_text(encoding="utf-8"))
        self.assertEqual(set(data["marks"]), {"a_fewer_lost", "b_fewer_pusher_lost",
                                              "c_arrivals_not_lower",
                                              "d_trips_not_much_longer"})
        self.assertIn("against_both_turn_right", data)
        code, said = self.main(*args, "--final")
        self.assertEqual(code, 2)
        self.assertIn("flown already", said)

    def test_an_existing_lock_refuses_before_anything_flies(self):
        self.prepare()
        (self.out / "exam.lock").write_text("x", encoding="utf-8")
        code, _ = self.main("exam", "--out", str(self.out), "--seeds", "90001", "--final")
        self.assertEqual(code, 2)
        self.assertFalse((self.out / "exam.json").exists())

    def test_practice_cannot_touch_the_real_folder_or_seeds(self):
        for argv in (["screen", "--seeds", "90001"], ["exam", "--final", "--seeds", "90001"],
                     ["screen", "--rules", "4s-any-both-stop"],
                     ["screen", "--out", str(self.out), "--seeds", "1001"],
                     ["exam", "--final", "--out", str(self.out), "--seeds", "9001"],
                     ["exam", "--final", "--out", str(self.out)]):
            code, said = self.main(*argv)
            self.assertEqual(code, 2, argv)
            self.assertIn("refused", said)

    def test_screen_then_confirm(self):
        self.prepare()
        (self.out / "confirm.json").unlink()
        common = ["--out", str(self.out), "--jobs", "1"]
        chosen = "4s-any-right-turn-right,4s-any-both-slow"
        self.assertEqual(self.main("screen", "--seeds", "90001", "--rules", chosen,
                                   *common)[0], 0)
        screen = json.loads((self.out / "screen.json").read_text(encoding="utf-8"))
        self.assertEqual([a["id"] for a in screen["arms"]], ["none", *chosen.split(",")])
        self.assertEqual(screen["arms"][0]["trip"]["ratio"], 1.0)
        self.assertEqual(self.main("confirm", "--seeds", "90002", *common)[0], 0)
        confirm = json.loads((self.out / "confirm.json").read_text(encoding="utf-8"))
        self.assertIn("winner", confirm)
        for arm in confirm["arms"][1:]:
            self.assertIn("fewer_per_seed_interval", arm["against_none"])


if __name__ == "__main__":
    unittest.main()

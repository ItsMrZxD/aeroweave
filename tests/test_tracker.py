"""The tracker (docs/p4c-spec.md, P4c)."""

import itertools
import math
import pathlib
import random
import sys
import unittest
from dataclasses import replace

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
sys.path.insert(0, str(ROOT / "examples"))

from aeroweave import Detection, Tracker, TrackerConfig
from aeroweave.tracker import _convert, _hungarian, _inverse, _matmul, _polar_of

import track_proof as proof

INF = math.inf


def seen(x, y, z=0.0, sensor="s", t=0.0):
    """A noiseless detection of (x, y, z) from a sensor at the origin."""
    return Detection(t, sensor, None, math.atan2(y, x),
                     math.atan2(z, math.hypot(x, y)), math.hypot(x, y, z), False)


def flat(**config):
    return Tracker({"s": (0, 0, 0)}, TrackerConfig(dim=2, dt=0.1, **config))


class TestHungarian(unittest.TestCase):
    def test_against_brute_force(self):
        rng = random.Random(1)
        for _ in range(300):
            rows, cols = rng.randint(1, 5), rng.randint(1, 5)
            cost = [[INF if rng.random() < 0.3 else rng.uniform(0, 10)
                     for _ in range(cols)] for _ in range(rows)]
            best = (0, 0.0)             # (-pairs, total)
            for size in range(1, min(rows, cols) + 1):
                for r in itertools.combinations(range(rows), size):
                    for c in itertools.permutations(range(cols), size):
                        total = sum(cost[i][j] for i, j in zip(r, c))
                        if total < INF:
                            best = min(best, (-size, total))
            got = _hungarian(cost)
            self.assertEqual(len({i for i, _ in got}), len(got))
            self.assertEqual(len({j for _, j in got}), len(got))
            self.assertEqual(-len(got), best[0], cost)
            self.assertAlmostEqual(sum(cost[i][j] for i, j in got), best[1])

    def test_ties_and_empty(self):
        self.assertEqual(_hungarian([[1.0], [1.0]]), [(0, 0)])
        self.assertEqual(_hungarian([[1.0, 1.0]]), [(0, 0)])
        self.assertEqual(_hungarian([[1.0, 1.0], [1.0, 1.0]]), [(0, 0), (1, 1)])
        self.assertEqual(_hungarian([]), [])
        self.assertEqual(_hungarian([[INF]]), [])


class TestMaths(unittest.TestCase):
    def test_inverse(self):
        for a in ([[4.0, 1.0], [1.0, 3.0]],
                  [[4.0, 1.0, 0.5], [1.0, 3.0, 0.2], [0.5, 0.2, 2.0]]):
            for i, row in enumerate(_matmul(a, _inverse(a))):
                for j, value in enumerate(row):
                    self.assertAlmostEqual(value, float(i == j))

    def test_jacobians_against_differences(self):
        origin = (1.0, 2.0, 3.0)
        polar = [20.0, 0.7, 0.4]
        position, cov = _convert(origin, *polar, 0.5, 0.02, 3)
        back, h = _polar_of(position, origin)
        for a, b in zip(back, polar):
            self.assertAlmostEqual(a, b)
        step = 1e-6
        j = [[(_convert(origin, *[v + (step if m == k else 0) for m, v in
                                  enumerate(polar)], 0.5, 0.02, 3)[0][i]
               - position[i]) / step for k in range(3)] for i in range(3)]
        for i in range(3):
            for k in range(3):
                want = sum(j[i][m] * (0.25, 0.0004, 0.0004)[m] * j[k][m]
                           for m in range(3)) + (0.05 ** 2 if i == k else 0.0)
                self.assertAlmostEqual(cov[i][k], want, places=5)
                moved = list(position)
                moved[k] += step
                self.assertAlmostEqual(h[i][k], (_polar_of(moved, origin)[0][i]
                                                 - back[i]) / step, places=5)


class TestLifecycle(unittest.TestCase):
    def test_confirm_coast_delete(self):
        t = flat(n_confirm=3, m_window=4, max_coast=5)
        out = [t.step(k * 0.1, [seen(10 + 0.5 * k, 5)]) for k in range(20)]
        self.assertEqual([len(o) for o in out[:3]], [0, 0, 1])
        track = out[-1][0]
        self.assertEqual((track.id, track.status, track.hits, track.misses),
                         (1, "confirmed", 20, 0))
        self.assertAlmostEqual(track.velocity[0], 5.0, delta=0.2)
        self.assertEqual(len(track.position), 2)
        gone = [t.step(k * 0.1, []) for k in range(20, 26)]
        self.assertEqual([o[0].misses for o in gone[:5]], [1, 2, 3, 4, 5])
        self.assertEqual(gone[5], ())
        self.assertEqual(t.tracks, [])

    def test_a_lone_detection_dies(self):
        t = flat(n_confirm=3, m_window=4)
        self.assertEqual(t.step(0.0, [seen(10, 5)]), ())
        for k in range(1, 3):
            t.step(k * 0.1, [])
            self.assertEqual(len(t.tracks), 1)
        t.step(0.3, [])
        self.assertEqual(t.tracks, [])

    def test_two_drones_two_ids(self):
        t = flat()
        for k in range(40):
            found = [seen(10 + 0.5 * k, 5), seen(30 - 0.5 * k, 15)]
            if k % 2:
                found.reverse()         # the order must not matter
            out = t.step(k * 0.1, found)
        self.assertEqual([o.id for o in out], [1, 2])
        self.assertAlmostEqual(out[0].position[0], 29.5, delta=0.2)
        self.assertAlmostEqual(out[1].position[0], 10.5, delta=0.2)

    def test_copies(self):
        t = flat(n_confirm=1, m_window=1)
        first, = t.step(0.0, [seen(10, 5)])
        before = list(first.state)
        t.step(0.1, [seen(11, 5)])
        self.assertEqual(first.state, before)

    def test_bad_input(self):
        t = flat()
        t.step(1.0, [])
        with self.assertRaises(ValueError):
            t.step(0.5, [])
        with self.assertRaises(ValueError):
            t.step(2.0, [seen(1, 1, sensor="other")])
        for bad in ({"dim": 4}, {"measurement": "ukf"}, {"n_confirm": 7}):
            with self.assertRaises(ValueError):
                Tracker({}, TrackerConfig(**bad))


class TestProof(unittest.TestCase):
    def test_1_and_3_follows_through_noise_and_a_gap(self):
        for seed in range(1, 6):
            s = proof.follow(seed)
            self.assertEqual((s["tracks"], s["switches"], s["lost_steps"]), (1, 0, 0))
            self.assertLess(s["confirmed_at"], 0.5)
            self.assertLess(s["worst"], 2.5)
            self.assertLess(s["error"], 0.6 * s["raw"])
            self.assertLess(s["spread"], 3.0)

    def test_the_gap_is_coasted(self):
        steps, _ = proof.record([proof.POST], 1, proof.GAP)
        log = proof.tracker([proof.POST]).run(steps)
        inside = [tracks for t, tracks in log if proof.GAP[0] <= t < proof.GAP[1]]
        self.assertGreater(len(inside), 15)
        self.assertEqual({tuple(k.id for k in tracks) for tracks in inside}, {(1,)})
        self.assertEqual(inside[-1][0].misses, len(inside))

    def test_2_clutter(self):
        for seed in range(1, 11):
            alarms, made, confirmed = proof.clutter(seed)
            self.assertGreater(alarms, 100)
            self.assertGreater(made, 100)
            self.assertEqual(confirmed, 0)

    def test_4_same_bytes(self):
        self.assertTrue(proof.same(1))

    def test_truth_labels_are_not_read(self):
        steps, _ = proof.record([proof.POST], 2)
        blind = [(t, [replace(d, drone="?", false=None) for d in found])
                 for t, found in steps]
        follower = proof.tracker([proof.POST])
        self.assertEqual(proof.dump(follower.run(steps)),
                         proof.dump(follower.run(blind)))

    def test_5_ekf(self):
        s = proof.follow(1, "ekf")
        self.assertEqual((s["tracks"], s["switches"], s["lost_steps"]), (1, 0, 0))
        self.assertLess(s["error"], 0.6 * s["raw"])

    def test_two_sensors_one_track(self):
        other = {**proof.POST, "id": "second", "x": 30, "y": 70,
                 "bearing": -math.pi / 2}
        s = proof.follow(1, sensors=(proof.POST, other))
        self.assertEqual((s["tracks"], s["switches"]), (1, 0))

    def test_cfar_sensor(self):
        post = {**proof.POST, "detection": "cfar", "range_ref": 50,
                "angle_noise": 0.05, "range_noise": 1.5}
        s = proof.follow(1, sensors=(post,))
        self.assertEqual((s["tracks"], s["switches"]), (1, 0))
        self.assertLess(s["error"], s["raw"])


if __name__ == "__main__":
    unittest.main()

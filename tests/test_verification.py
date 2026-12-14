"""Independent-reference verification tests (review 2, docs/review-2-response.md C7)."""

import itertools
import math
import pathlib
import random
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))

from aeroweave.tracker import _hungarian


def brute_force(cost):
    r = len(cost)
    c = len(cost[0])
    best_pairs = set()
    best_count = -1
    best_cost = math.inf

    if r <= c:
        for cols in itertools.permutations(range(c), r):
            pairs = [
                (i, cols[i])
                for i in range(r)
                if math.isfinite(cost[i][cols[i]])
            ]
            count = len(pairs)
            total = sum(cost[i][j] for i, j in pairs)
            if count > best_count or (
                count == best_count and total < best_cost
            ):
                best_pairs = set(pairs)
                best_count = count
                best_cost = total
    else:
        for rows in itertools.permutations(range(r), c):
            pairs = [
                (rows[j], j)
                for j in range(c)
                if math.isfinite(cost[rows[j]][j])
            ]
            count = len(pairs)
            total = sum(cost[i][j] for i, j in pairs)
            if count > best_count or (
                count == best_count and total < best_cost
            ):
                best_pairs = set(pairs)
                best_count = count
                best_cost = total

    return best_pairs


def score(cost, pairs):
    return (len(pairs), sum(cost[i][j] for (i, j) in pairs))


class VerificationHungarian(unittest.TestCase):
    def test_matches_brute_force(self):
        for seed in range(50):
            rng = random.Random(seed)
            r = rng.randint(1, 5)
            c = rng.randint(1, 5)
            cost = [
                [round(rng.uniform(0, 10), 3) for _ in range(c)]
                for _ in range(r)
            ]
            got = set(_hungarian(cost))
            want = brute_force(cost)
            gn, gc = score(cost, got)
            wn, wc = score(cost, want)
            self.assertEqual(gn, wn, msg=(seed, cost))
            self.assertAlmostEqual(gc, wc, places=6, msg=(seed, cost))
            self.assertTrue(
                all(math.isfinite(cost[i][j]) for i, j in got),
                msg=(seed, cost),
            )

    def test_handles_inf(self):
        cost = [
            [1.0, math.inf, 2.0],
            [math.inf, math.inf, 3.0],
            [4.0, 5.0, math.inf],
        ]
        got = set(_hungarian(cost))
        self.assertFalse(any(cost[i][j] == math.inf for i, j in got))
        self.assertEqual(len(got), len(brute_force(cost)))


if __name__ == "__main__":
    unittest.main()
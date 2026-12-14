"""Monte-Carlo check of the converted-measurement covariance (review 2, docs/review-2-response.md C6/P4)."""
import math, pathlib, random, statistics, sys, unittest

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from aeroweave.tracker import _convert


class VerificationConvert(unittest.TestCase):
    def test_covariance_matches_monte_carlo(self):
        origin = (0.0, 0.0)
        r, bearing = 100.0, 0.3
        range_sigma, angle_sigma = 0.5, 0.02
        pos, cov = _convert(origin, r, bearing, 0.0, range_sigma, angle_sigma, 2)
        rng = random.Random(0)
        n = 40000
        xs, ys = [], []
        for _ in range(n):
            rr = rng.gauss(r, range_sigma)
            bb = rng.gauss(bearing, angle_sigma)
            xs.append(origin[0] + rr * math.cos(bb))
            ys.append(origin[1] + rr * math.sin(bb))
        mx, my = statistics.fmean(xs), statistics.fmean(ys)
        # Sample covariance (population form is fine at this n).
        sxx = statistics.fmean([(x - mx) ** 2 for x in xs])
        syy = statistics.fmean([(y - my) ** 2 for y in ys])
        sxy = statistics.fmean([(x - mx) * (y - my) for x, y in zip(xs, ys)])
        # The linearised mean should match the true point within a few cm.
        self.assertAlmostEqual(pos[0], origin[0] + r * math.cos(bearing), places=6)
        self.assertAlmostEqual(pos[1], origin[1] + r * math.sin(bearing), places=6)
        # Diagonal entries within 12% relative; off-diagonal within 0.05 absolute.
        # (_convert adds a tiny MIN_RANGE_SIGMA**2 floor, negligible here.)
        self.assertAlmostEqual(cov[0][0], sxx, delta=0.12 * sxx + 0.01)
        self.assertAlmostEqual(cov[1][1], syy, delta=0.12 * syy + 0.01)
        self.assertAlmostEqual(cov[0][1], sxy, delta=0.05 + 0.05 * abs(sxy))
        self.assertAlmostEqual(cov[1][0], cov[0][1], places=9)


if __name__ == "__main__":
    unittest.main()
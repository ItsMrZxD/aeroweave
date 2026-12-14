"""Independent-reference check of the lead-pursuit intercept (review 2, docs/review-2-response.md C7, P7)."""
import math, pathlib, sys, unittest
from types import SimpleNamespace

ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from aeroweave.defender import TeamDefender, _Body


def make():
    d = TeamDefender()
    d.tall = False          # 2D, so _dim == 2
    body = _Body(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 10.0)   # at origin, max_speed 10
    return d, body


class VerificationIntercept(unittest.TestCase):
    def test_head_on(self):
        # Target at (100,0) closing head-on at 5 m/s; responder 10 m/s.
        # 10*t = 100 - 5*t  ->  t = 100/15 = 20/3; point x = 100 - 5*t = 200/3.
        d, body = make()
        track = SimpleNamespace(position=(100.0, 0.0), velocity=(-5.0, 0.0))
        point, tau = d._intercept(body, track)
        self.assertAlmostEqual(tau, 20 / 3, places=6)
        self.assertAlmostEqual(point[0], 200 / 3, places=6)
        self.assertAlmostEqual(point[1], 0.0, places=6)

    def test_equal_speed_linear_branch(self):
        # Target closing head-on at exactly the responder speed (10): the quadratic
        # degenerates to linear, t = c / (-b) = 10000/2000 = 5; point x = 100-10*5 = 50.
        d, body = make()
        track = SimpleNamespace(position=(100.0, 0.0), velocity=(-10.0, 0.0))
        point, tau = d._intercept(body, track)
        self.assertAlmostEqual(tau, 5.0, places=6)
        self.assertAlmostEqual(point[0], 50.0, places=6)

    def test_no_solution_receding(self):
        # Target receding at 25 m/s, responder only 20: no positive root.
        d, body = make()
        body = _Body(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 20.0)
        track = SimpleNamespace(position=(100.0, 0.0), velocity=(25.0, 0.0))
        point, tau = d._intercept(body, track)
        self.assertIsNone(tau)
        self.assertEqual(tuple(point), (100.0, 0.0))


if __name__ == "__main__":
    unittest.main()
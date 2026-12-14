"""Independent-reference checks of the statistics helpers against hand-computed values (review 2, docs/review-2-response.md C7)."""

import math, pathlib, sys, unittest
ROOT = pathlib.Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "python"))
from aeroweave.stats import wilson, binomial_tail, mcnemar_exact, t_value

class VerificationStats(unittest.TestCase):
    def test_wilson(self):
        low, high = wilson(8, 10)
        self.assertAlmostEqual(low, 0.490162, places=4)
        self.assertAlmostEqual(high, 0.943318, places=4)
        self.assertEqual(wilson(0, 10)[0], 0.0)
        self.assertAlmostEqual(wilson(0, 10)[1], 3.8416 / 13.8416, places=4)

    def test_binomial_tail(self):
        # P(X>=5) for 10 fair coins = (252+210+120+45+10+1)/1024.
        self.assertAlmostEqual(binomial_tail(5, 10, 0.5), 638 / 1024, places=10)
        self.assertEqual(binomial_tail(0, 10, 0.5), 1.0)
        self.assertEqual(binomial_tail(11, 10, 0.5), 0.0)
        self.assertAlmostEqual(binomial_tail(10, 10, 0.5), 0.5 ** 10, places=12)

    def test_mcnemar(self):
        self.assertAlmostEqual(mcnemar_exact(9, 0), 2 / 2 ** 9, places=10)
        self.assertEqual(mcnemar_exact(0, 0), 1.0)
        self.assertAlmostEqual(mcnemar_exact(10, 2), 158 / 4096, places=10)
        self.assertEqual(mcnemar_exact(5, 5), 1.0)

    def test_t_value(self):
        self.assertEqual(t_value(1), 12.706)
        self.assertEqual(t_value(9), 2.262)
        self.assertEqual(t_value(30), 2.042)

if __name__ == "__main__":
    unittest.main()
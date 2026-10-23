import unittest
from evaluate_development import forecast_elapsed


class EvaluationClockTest(unittest.TestCase):
    def test_exact_deadline_uses_the_predictor_absolute_addition_order(self):
        self.assertEqual(1029.95+.05,1030.)
        self.assertEqual(forecast_elapsed(1029.95,.05),30.)
    def test_over_deadline_and_non_aligned_origin(self):
        self.assertGreater(forecast_elapsed(1029.95,.0501),30.)
        self.assertEqual(forecast_elapsed(1004.923,.071),(1004.923+.071)-1000.)


if __name__=='__main__':unittest.main()

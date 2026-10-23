import unittest
from fractions import Fraction as F
from evaluate_probe import decision, runs


class ExactWindowDecisionTest(unittest.TestCase):
    def test_separated_runs_are_not_bridged(self):
        cells = [dict(start=a, end=b, ideal_cell_sufficient=good,
                      inside_original_task=True, ideal_gap_budget_m=.004)
                 for a, b, good in [(0., .1, True), (.1, .2, False), (.2, .3, True)]]
        self.assertEqual(runs(cells), [[F(0), F(.1)], [F(.2), F(.3)]])
        self.assertLess(F(decision(cells, F(.15), F(.1))['maximum_remaining_after_old_source_exact']), F(.1))

    def test_exact_binary64_Tc_boundary(self):
        cell = dict(start=0., end=.3, ideal_cell_sufficient=True,
                    inside_original_task=True, ideal_gap_budget_m=.004)
        self.assertFalse(decision([cell], F(.2), F(.1))['old_source_delay_condition_retains_Tc'])
        self.assertTrue(decision([cell], F(.3)-F(.1), F(.1))['old_source_delay_condition_retains_Tc'])

    def test_empty_window_and_expired_window(self):
        cell = dict(start=0., end=.1, ideal_cell_sufficient=False,
                    inside_original_task=True, ideal_gap_budget_m=.006)
        self.assertEqual(decision([cell], F(0), F(.1))['longest_ideal_exact'], '0')
        cell['ideal_cell_sufficient'] = True
        self.assertEqual(decision([cell], F(.2), F(.1))['maximum_remaining_after_old_source_exact'], '0')


if __name__ == '__main__':
    unittest.main()

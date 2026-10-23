import copy
from fractions import Fraction as F
import unittest
import independent_kernel as k


class IndependentKernelTest(unittest.TestCase):
    def test_exact_restriction_from_collocation(self):
        values = [(F(1), F(1)), (F(0), F(0)), (F(0), F(0))]
        self.assertEqual(k.restricted_controls(values, F(1, 4), F(3, 4)),
                         [(F(9, 16), F(9, 16)), (F(3, 16), F(3, 16)), (F(1, 16), F(1, 16))])

    def test_reject_underbound_support_despite_valid_json(self):
        record = dict(input=dict(op="support", problem=dict(columns=1, a=[-1.], b=[-.5]),
                      controls=[[[-1., -1.]]], additive=[[0., 0.]]),
                      output=[dict(q_mid=[-1.], weights=[1.], objective_pad=0., support_bound=-.5,
                                   upper=-.5, unitbox=False)], not_source_or_control=True)
        k.check(record)
        for key in ["support_bound", "upper"]:
            bad = copy.deepcopy(record)
            bad["output"][0][key] -= .001
            with self.assertRaises(ValueError):
                k.check(bad)
        bad = copy.deepcopy(record)
        bad["output"][0]["weights"] = [-1.]
        with self.assertRaises(ValueError):
            k.check(bad)

    def test_reject_power_or_whole_subinterval_underbound(self):
        for record in [dict(input=dict(op="power", coefficients=[[1., 1.]], left=0., right=1.),
                            output=[[.999, .999]], not_source_or_control=True),
                       dict(input=dict(op="range", controls=[[1., 1.], [0., 0.], [0., 0.]],
                                       normalized=[.25, .75]), output=[.0625, .5], not_source_or_control=True)]:
            with self.assertRaises(ValueError):
                k.check(record)


if __name__ == "__main__":
    unittest.main()

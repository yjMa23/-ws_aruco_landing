"""Independent row/point rejection tests, including numeric-only infeasibility."""
from copy import deepcopy
import unittest
from reader import certificate, lower, upper
from wire import frames


def model():
    return dict(problem=dict(columns=2, a=[1., 0.], b=[.25]))


def proof():
    return dict(rows=[0], weights=[1.], residual=[[0., 0.], [0., 0.]], upper=.25)


def point():
    return dict(admitted=True, reason='STRICT_CURRENT_LOWER', phase_called=False, phase=None, bound_raw=[.25, 0.], point_interval=[[.25, .25], [0., 0.]],
                witness=dict(valid=True, numeric_gate=True, kind='POINT', point=[.25, 0.], center=[], tau=0., value=[.25, .25]))


class Reader(unittest.TestCase):
    def test_full_row_certificate(self):
        self.assertEqual(certificate(model(), dict(q=[1., 0.], constant_exact='0'), proof()), .25)

    def test_negative_weight_rejected(self):
        p = proof(); p['weights'] = [-1e-16]
        with self.assertRaises(ValueError):
            certificate(model(), dict(q=[1., 0.], constant_exact='0'), p)

    def test_unpublished_direction_residual_rejected(self):
        with self.assertRaises(ValueError):
            certificate(model(), dict(q=[1., 1.], constant_exact='0'), proof())

    def test_small_positive_current_residual_is_not_strict(self):
        p = point(); p['witness']['point'][0] += 1e-12
        with self.assertRaises(ValueError):
            lower(model(), dict(q=[1., 0.]), p)

    def test_changed_current_RHS_rejected(self):
        m = model(); m['problem']['b'][0] = .2
        with self.assertRaises(ValueError):
            lower(m, dict(q=[1., 0.]), point())

    def test_point_interval_must_enclose_same_exact_point(self):
        p = point(); p['point_interval'][0] = [0., 0.]
        with self.assertRaises(ValueError):
            lower(model(), dict(q=[1., 0.]), p)

    def test_exact_mix_is_current_P_feasible(self):
        p = point(); p['bound_raw'] = [.5, 0.]; p['witness'].update(kind='MIX', point=[.5, 0.], center=[0., 0.], tau=.5)
        self.assertEqual(lower(model(), dict(q=[1., 0.]), p)[0], .25)

    def test_raw_mix_point_cannot_be_replaced(self):
        p = point(); p['witness'].update(kind='MIX', point=[.5, 0.], center=[0., 0.], tau=.5)
        with self.assertRaises(ValueError):
            lower(model(), dict(q=[1., 0.]), p)

    def test_failed_original_query_cannot_pass_upper(self):
        u = dict(admitted=True, reason='CURRENT_NONNEGATIVE_UPPER', full_backend_certificate=False,
                 raw=dict(backend_attempted=True, backend=dict(valid=False)))
        with self.assertRaises(ValueError):
            upper(model(), dict(q=[1., 0.]), u)

    def test_truncated_output_is_never_complete(self):
        with self.assertRaises(ValueError):
            frames(b'\x08'+b'\x00'*7+b'\xa0')


if __name__ == '__main__':
    unittest.main()

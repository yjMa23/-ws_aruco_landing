"""Mutation checks for the independent exact recovery reader."""
import copy
import unittest
from verify_recovery import audit


def record(kind='MIX'):
    # Both the raw point's positive residual and its exact repaired point are dyadic.
    lower = dict(admitted=True, reason='STRICT_CURRENT_LOWER', phase_called=True,
                 phase=dict(valid=True, status=0, primal=[-.5, 0., -1.], dual=[], iterations=1),
                 bound_raw=[.25, 1.], point_interval=[[0., 0.], [.5, .5]],
                 witness=dict(valid=True, numeric_gate=True, kind=kind, point=[.25, 1.],
                              center=[-.25, 0.], tau=.5, value=[.5, .5]))
    if kind == 'POINT':
        lower['bound_raw'] = [0., .5]
        lower['witness'].update(point=[0., .5], center=[], tau=0.)
    return dict(case='reader_self_check', problem=dict(columns=2, a=[1., 0.], b=[0.]),
                q=[0., 1.], constant_interval=[0., 0.], lower=lower, lower_bound=.5,
                upper_proof=dict(rows=[3], weights=[1.], residual=[[0., 0.], [0., 0.]], upper=1.))


class RecoveryFraction(unittest.TestCase):
    def test_point_and_exact_mix(self):
        for kind in ('POINT', 'MIX'):
            value = record(kind)
            # Keep raw below the unchanged numeric gate while retaining exact MIX arithmetic.
            value['problem']['a'] = [2**-40, 0.]
            self.assertTrue(audit(value)['strict_point_and_upper_pass'])
            self.assertFalse(audit(value)['tight'])

    def test_phase_solver_success_cannot_replace_strict_original_point(self):
        value = record(); value['lower']['phase']['primal'][0] = .25
        with self.assertRaisesRegex(ValueError, 'EXACT_ORIGINAL_CONSTRAINTS'):
            audit(value)

    def test_numeric_tolerance_cannot_admit_a_point(self):
        value = record('POINT'); value['lower']['witness']['point'][0] = 2**-50
        with self.assertRaisesRegex(ValueError, 'EXACT_ORIGINAL_CONSTRAINTS'):
            audit(value)

    def test_upper_and_outer_corruption_rejected(self):
        value = record('POINT')
        for mutation in ('negative_weight', 'bad_residual', 'wrong_upper', 'wrong_outer'):
            bad = copy.deepcopy(value)
            if mutation == 'negative_weight':
                bad['upper_proof']['weights'][0] = -1.
            elif mutation == 'bad_residual':
                bad['upper_proof']['residual'][1] = [.25, .25]
            elif mutation == 'wrong_upper':
                bad['upper_proof']['upper'] = .5
            else:
                bad['lower']['point_interval'][1] = [.75, .75]
            with self.subTest(mutation=mutation), self.assertRaises(ValueError):
                audit(bad)


if __name__ == '__main__':
    unittest.main()

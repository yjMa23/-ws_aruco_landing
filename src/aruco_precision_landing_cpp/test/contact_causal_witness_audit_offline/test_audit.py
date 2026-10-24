"""Exact boundaries, original row changes, and causal point provenance."""
from copy import deepcopy
import math
import unittest
from audit import compute, edge, predicate, relation
from inputs import matrix_sha, numbers
from verify import independent, integer_predicate


def case(i=0):
    return dict(id=i, key=[0, 0, 0, 1], kind='bootstrap_base' if i == 0 else 'state_193', rhs_revision=i,
                spec=dict(amplitude=1., scale=[1., 1.], reference=1., offset=0., frequency=0.),
                problem=dict(columns=2, a=[1., 0.], b=[.5]))


def phase(point=(.25, 0.), valid=True):
    return dict(point=list(point), valid=valid, status=0, iterations=7)


class Audit(unittest.TestCase):
    def both(self, p, x):
        a, b = predicate(p, x), integer_predicate(p, x); self.assertEqual(a, b); return a

    def test_exact_boundary(self):
        self.assertTrue(self.both(case()['problem'], [.5, 0.])['strict'])

    def test_one_ulp_violation_is_not_tolerance(self):
        r = self.both(case()['problem'], [math.nextafter(.5, math.inf), 0.]); self.assertFalse(r['strict']); self.assertEqual(r['first_violating_row'], 0)

    def test_subnormal_not_underflowed_away(self):
        p = dict(columns=2, a=[math.ulp(0.), 0.], b=[0.]); self.assertFalse(self.both(p, [.5, 0.])['strict'])

    def test_unitbox_is_always_checked(self):
        p = dict(columns=2, a=[], b=[]); r = self.both(p, [0., 1.01]); self.assertFalse(r['strict']); self.assertEqual(r['first_violating_row'], 2)

    def test_rhs_tightening_requires_fresh_proof(self):
        a, b = case(), case(1); b['problem']['b'] = [.2]
        self.assertEqual(relation(a, b), 'RHS_TIGHTENED'); self.assertFalse(edge(a, b, [.25, 0.])['strict'])

    def test_added_observation_can_remove_old_point(self):
        a, b = case(), case(1); b['problem']['a'] += [-1., 0.]; b['problem']['b'] += [-.4]
        self.assertEqual(relation(a, b), 'APPEND_WITH_NONINCREASING_OLD_RHS'); self.assertEqual(edge(a, b, [.25, 0.])['first_violating_row'], 1)

    def test_row_rebuild_is_not_rhs_only(self):
        a, b = case(), case(1); b['problem']['a'] = [2., 0.]
        self.assertEqual(relation(a, b), 'ROW_REBUILD'); self.assertFalse(edge(a, b, [.4, 0.])['strict'])

    def test_coordinate_change_forbids_reuse(self):
        a, b = case(), case(1); b['spec']['offset'] = 1.
        self.assertEqual(edge(a, b, [.25, 0.])['reason'], 'CONTEXT_OR_COORDINATES')

    def test_generation_change_forbids_reuse(self):
        a, b = case(), case(1); b['key'][2] = 1
        self.assertEqual(edge(a, b, [.25, 0.])['rows_checked'], 0)

    def test_backwards_target_rejected(self):
        with self.assertRaises(ValueError):
            edge(case(1), case(0), [.25, 0.])

    def test_amplitude_is_rhs_metadata_not_coordinate_reset(self):
        a, b = case(), case(1); b['spec']['amplitude'] = .5
        self.assertTrue(edge(a, b, [.25, 0.])['strict'])

    def test_invalid_source_never_becomes_eligible(self):
        a, b = case(), case(1); a['problem']['b'] = [.2]
        r = compute([a, b], {0: phase()}); self.assertTrue(r['details'][1]['strict']); self.assertFalse(r['details'][1]['eligible'])
        r = compute([case(), case(1)], {0: phase(valid=False)}); self.assertEqual(r['source_strict_and_qualified'], 0)

    def test_phase_boolean_iteration_not_integer(self):
        p = phase(); p['iterations'] = True
        self.assertEqual(compute([case()], {0: p})['source_strict_and_qualified'], 0)

    def test_full_independent_edge_census(self):
        cases = [case(i) for i in range(3)]; cases[1]['problem']['b'] = [.2]; cases[2]['problem']['b'] = [.4]
        phases = {0: phase(), 1: phase((.1, 0.))}; self.assertEqual(compute(cases, phases), independent(cases, phases))

    def test_nonfinite_and_boolean_point_rejected(self):
        for value in (float('inf'), float('nan'), True):
            for check in (predicate, integer_predicate):
                with self.assertRaises(ValueError):
                    check(case()['problem'], [value, 0.])

    def test_matrix_identity_preserves_signed_zero(self):
        a = case()['problem']; b = deepcopy(a); b['a'][1] = -0.
        self.assertNotEqual(matrix_sha(a), matrix_sha(b))


if __name__ == '__main__':
    unittest.main()

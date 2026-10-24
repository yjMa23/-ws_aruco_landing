"""Independent proof rejection and immutable source/target identity."""
from copy import deepcopy
import unittest
from verify import candidate, query_accepted


def data():
    target = dict(key=[0, 0, 0, 0], frame_id=193, observed=1009.65, samples=171, rhs_revision=0,
                  spec=dict(amplitude=0., scale=[1., 1.], reference=1000.), queries_accepted=True,
                  problem=dict(columns=2, a=[1., 0.], b=[.5]), points=[[-.25, 0.], [.25, 0.]])
    record = dict(valid=True, source_gate_pass=False, mean_total_s=.0001, mean=[0., 0.], maximum_residual=[-.5000000001, -.4999999999], maximum_row=0, reason='STRICT_CURRENT_P_MEAN')
    return record, deepcopy(target), target


class Reader(unittest.TestCase):
    def reject(self, mutate):
        r, s, t = data(); mutate(r, s, t)
        with self.assertRaises((ValueError, KeyError, IndexError)):
            candidate(r, s, t)

    def test_current_full_P_mean(self):
        self.assertTrue(candidate(*data())['valid'])

    def test_changed_generation(self):
        self.reject(lambda r, s, t: s['key'].__setitem__(2, 1))

    def test_future_source(self):
        self.reject(lambda r, s, t: s.update(frame_id=194))

    def test_wrong_observation_or_revision(self):
        self.reject(lambda r, s, t: s.update(observed=1009.7))
        self.reject(lambda r, s, t: s.update(rhs_revision=1))

    def test_boolean_revision(self):
        self.reject(lambda r, s, t: s.update(rhs_revision=False))

    def test_coordinate_scale_change(self):
        self.reject(lambda r, s, t: s['spec'].update(scale=[2., 1.]))

    def test_mean_not_replaced(self):
        self.reject(lambda r, s, t: r.update(mean=[.1, 0.]))

    def test_all_target_rows_bound_by_public_residual(self):
        self.reject(lambda r, s, t: t['problem'].update(b=[-.1]))

    def test_public_residual_interval(self):
        self.reject(lambda r, s, t: r.update(maximum_residual=[0., 0.]))

    def test_original_failure_not_reclassified(self):
        self.reject(lambda r, s, t: s.update(queries_accepted=False))
        self.assertFalse(query_accepted([dict(cached=False, used_backend=False, backend=dict(valid=False))]))

    def test_missing_proposals_cannot_pass(self):
        self.reject(lambda r, s, t: s.update(points=[[]]))
        r, s, t = data(); s['points'] = [[]]; r.update(valid=False, reason='SOURCE_POINT_UNAVAILABLE_OR_NUMERIC_INVALID')
        self.assertFalse(candidate(r, s, t)['valid'])

    def test_nonfinite_proposal_never_passes(self):
        self.reject(lambda r, s, t: s['points'][0].__setitem__(0, float('nan')))


if __name__ == '__main__':
    unittest.main()

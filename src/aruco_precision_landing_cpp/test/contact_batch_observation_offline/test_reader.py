"""Reject physical/version/type mutations and invalid full-row residual proofs."""
import unittest
from reader import certificate, same


class Reader(unittest.TestCase):
    def test_only_computation_clock_may_change(self):
        same(dict(origin=1005., H_s=0, whole_s=.1), dict(origin=1005., H_s=0, whole_s=8.))

    def test_signed_zero_is_physical(self):
        with self.assertRaises(ValueError):
            same([-0.0], [0.0])

    def test_bool_is_not_integer(self):
        with self.assertRaises(ValueError):
            same(dict(rhs_revision=1), dict(rhs_revision=True))

    def test_H_not_masked(self):
        with self.assertRaises(ValueError):
            same(dict(H_s=0), dict(H_s=1))

    def test_observation_clock_not_masked(self):
        with self.assertRaises(ValueError):
            same(dict(observed=1005.), dict(observed=1009.65))

    def test_missing_row_not_equal(self):
        with self.assertRaises(ValueError):
            same(dict(a=[1., -1.]), dict(a=[1.]))

    def setUp(self):
        self.c = dict(spec=dict(scale=[1., 1.]), m0=0, row_caps=[], init=0, pool={0: ([1., 0.], 1.), 1: ([-1., 0.], 1.), 2: ([0., 1.], 1.), 3: ([0., -1.], 1.)})
        self.r = dict(q=[1., 0.], bound=1., sparse_bound=1., rows=[0], weights=[1.], cached=True, backend_attempted=False, used_backend=False, backend=None)
        self.counts = dict(support_certificates=0, consumed_dense_backend_certificates=0, raw_invalid_backend_records=0)

    def test_exact_nonnegative_bound(self):
        certificate(self.r, self.c, self.counts)

    def test_negative_multiplier_rejected(self):
        self.r['weights'] = [-1.]
        with self.assertRaises(AssertionError):
            certificate(self.r, self.c, self.counts)

    def test_missing_residual_compensation_rejected(self):
        self.r.update(q=[1., .5])
        with self.assertRaises(AssertionError):
            certificate(self.r, self.c, self.counts)

    def test_nonfinite_rejected(self):
        self.r['weights'] = [float('nan')]
        with self.assertRaises(ValueError):
            certificate(self.r, self.c, self.counts)

    def test_bool_multiplier_rejected(self):
        self.r['weights'] = [True]
        with self.assertRaises(ValueError):
            certificate(self.r, self.c, self.counts)

    def test_wrong_current_row_rejected(self):
        self.r['rows'] = [4]
        with self.assertRaises(ValueError):
            certificate(self.r, self.c, self.counts)

    def test_invalid_backend_not_consumed(self):
        self.r.update(backend_attempted=True, backend=dict(valid=False, status=2, dual=[], bound=None))
        certificate(self.r, self.c, self.counts)
        self.assertEqual(self.counts['raw_invalid_backend_records'], 1)

    def test_bool_backend_status_rejected(self):
        self.r.update(backend_attempted=True, backend=dict(valid=True, status=False, dual=[], bound=1.))
        with self.assertRaises(ValueError):
            certificate(self.r, self.c, self.counts)

    def test_consumed_row_pool_is_not_full_matrix_size(self):
        self.c.update(m0=2, pool={0: ([1., 0.], 1.)})
        self.r.update(backend_attempted=True, backend=dict(valid=True, status=0, dual=[1., 0.], bound=1.))
        certificate(self.r, self.c, self.counts)


if __name__ == '__main__':
    unittest.main()

import copy
from fractions import Fraction as F
import math
import unittest
import construction as c


def spec(harmonic=False):
    return dict(first=0., reference=0., offset=0., harmonic=harmonic,
                frequency=2. if harmonic else 0., radius=.125 if harmonic else 0.,
                amplitude=.25 if harmonic else 0., product_factor=.5 if harmonic else 0.,
                scale=[1.] * (7 if harmonic else 2))


def event(revision=0, rows=None):
    return dict(record="current_query_proof", episode=0, axis=0, axis_generation=0,
                leaf=1, rhs_revision=revision, row_pool_incremental=True, spec=spec(),
                row_pool=rows if rows is not None else [dict(id=0, a=[1., 0.], b=.5)])


class ConstructionTest(unittest.TestCase):
    def test_pool_first_refresh_and_stale_rejection(self):
        pool = c.RowPool()
        e = event()
        pool.apply(e)
        self.assertEqual(pool.selected(e, [0])["b"], [.5])
        update = {**{k: e[k] for k in ["episode", "axis", "axis_generation", "leaf"]},
                  "record": "rhs_event", "previous_revision": 0, "rhs_revision": 1}
        pool.apply(update)
        with self.assertRaises(ValueError):
            pool.selected(event(1, []), [0])
        fresh = event(1, [dict(id=0, b=.25)])
        pool.apply(fresh)
        self.assertEqual(pool.selected(fresh, [0]), dict(columns=2, a=[1., 0.], b=[.25]))

    def test_pool_rejects_missing_duplicate_wrong_revision_and_coordinate(self):
        pool = c.RowPool()
        e = event()
        pool.apply(e)
        for ids in [[1], [0, 0]]:
            with self.assertRaises(ValueError):
                pool.selected(e, ids)
        with self.assertRaises(ValueError):
            pool.apply(event(2, [dict(id=0, b=.1)]))
        with self.assertRaises(ValueError):
            pool.apply(event(0, [dict(id=0, a=[2., 0.], b=.5)]))
        changed = event(0, [])
        changed["spec"]["reference"] = 1.
        with self.assertRaises(ValueError):
            pool.apply(changed)
        other = {**e, "axis_generation": 1}
        with self.assertRaises(ValueError):
            pool.selected(other, [0])

    def test_pool_rejects_rhs_increase_and_bad_shapes(self):
        pool = c.RowPool()
        pool.apply(event())
        update = dict(episode=0, axis=0, axis_generation=0, leaf=1, record="rhs_event",
                      previous_revision=0, rhs_revision=1)
        pool.apply(update)
        with self.assertRaises(ValueError):
            pool.apply(event(1, [dict(id=0, b=.6)]))
        with self.assertRaises(ValueError):
            c.RowPool().apply(event(0, [dict(id=0, a=[1.], b=.5)]))
        with self.assertRaises(ValueError):
            c.RowPool().apply(event(0, [dict(id=0, b=.5)]))

    def test_affine_jet_and_exact_zero_high_derivatives(self):
        s = spec()
        jet = c.derivative_jet(s, .5)
        for j, value in enumerate([1., .5]):
            self.assertLessEqual(F(jet[0][j][0]), F(value))
            self.assertGreaterEqual(F(jet[0][j][1]), F(value))
        self.assertEqual(jet[1], [[0., 0.], [1., 1.]])
        self.assertTrue(all(pair == [0., 0.] for row in jet[2:] for pair in row))
        self.assertEqual(c.jet_padding(s, .5), [0.] * 9)

    def test_all_nine_harmonic_derivatives_at_analytic_origin(self):
        jet = c.derivative_jet(spec(True), 0.)
        sine, cosine = [0, 1, 0, -1], [1, 0, -1, 0]
        for m, row in enumerate(jet):
            expected = [int(m == 0), int(m == 1), 2**m * sine[m % 4],
                        2**m * cosine[m % 4] - int(m == 0),
                        m * 2**(m-1) * cosine[(m-1) % 4] if m else 0,
                        -m * 2**(m-1) * sine[(m-1) % 4] if m else 0, 0]
            for pair, value in zip(row, expected):
                self.assertLessEqual(F(pair[0]), F(value))
                self.assertGreaterEqual(F(pair[1]), F(value))

    def test_padding_matches_original_first_three_formulas(self):
        s = spec(True)
        pads = c.jet_padding(s, .5)
        factor = F(.25) * F(.125)**2 / 2
        expected = [factor * F(.5)**2, factor * (2*F(.5) + 3*F(.5)**2),
                    factor * (2 + 12*F(.5) + 9*F(.5)**2)]
        for got, exact in zip(pads, expected):
            self.assertGreaterEqual(F(got), exact)
            self.assertLess(F(got) - exact, F(1e-12))

    def test_same_quadratic_reference_for_all_derivatives_and_signs(self):
        result = c.polynomials(spec(), .5, [2., 3., 4.], 0.)
        self.assertEqual(len(result["directions"]), 3)
        positive, negative = result["additive"][0]
        self.assertLessEqual(F(positive[0][0]), -2 + F(2e-10))
        self.assertGreaterEqual(F(positive[0][1]), -2 + F(2e-10))
        self.assertEqual(positive[1], [-3., -3.])
        self.assertEqual(positive[2], [-2., -2.])
        self.assertEqual(negative[1], [3., 3.])
        self.assertEqual(result["additive"][1][0][1], [-4., -4.])
        self.assertEqual(result["remainder_coefficients"], [0., 0., 0.])

    def test_invalid_model_clock_and_frequency_domain(self):
        for current in [-.1, 31., math.nan]:
            with self.assertRaises(ValueError):
                c.derivative_jet(spec(), current)
        for field, value in [("scale", [1.]), ("frequency", math.inf), ("amplitude", -1.)]:
            bad = spec(True)
            bad[field] = value
            with self.assertRaises(ValueError):
                c.derivative_jet(bad, .5)
        with self.assertRaises(ValueError):
            c.polynomials(spec(True), .5, [0., 0., 0.], 1.)
        with self.assertRaises(ValueError):
            c.polynomials(spec(), .5, [0., math.nan, 0.], 0.)

    def test_inverse_is_only_a_candidate_and_rank_failure_keeps_rows(self):
        p = dict(columns=2, a=[1., 1., 2., 2.], b=[0., 0.])
        transform, reason = c.candidate_transform(p)
        self.assertEqual(transform, [0.] * 4)
        self.assertEqual(reason, "UNITBOX_RANK")
        transform, reason = c.candidate_transform(dict(columns=2, a=[1., 0., 0., 1.], b=[1., 1.]))
        self.assertEqual(transform, [1., 0., 0., 1.])
        self.assertEqual(reason, "INVERSE_TRANSPOSE")


if __name__ == "__main__":
    unittest.main()

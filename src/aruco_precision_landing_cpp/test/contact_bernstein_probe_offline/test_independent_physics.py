import unittest
from fractions import Fraction as F
import independent_physics as p


class IndependentPhysicsTest(unittest.TestCase):
    def test_symbolic_frequency_hessian_first_three(self):
        self.assertEqual(p.frequency_hessian(0), ({(0, 2): -1}, {}))
        self.assertEqual(p.frequency_hessian(1), ({(0, 1): -2}, {(1, 2): -1}))
        self.assertEqual(p.frequency_hessian(2), ({(0, 0): -2, (2, 2): 1}, {(1, 1): -4}))

    def test_padding_from_symbolic_derivatives_all_orders(self):
        spec = dict(harmonic=True, reference=1000., radius=.125, amplitude=.25)
        s = F(.5)
        for m in range(9):
            factor = 3**m*s*s
            if m:
                factor += 2*m*3**(m-1)*s
            if m >= 2:
                factor += m*(m-1)*3**(m-2)
            self.assertEqual(p.padding_bound(spec, 1000.5, m), F(.25)*F(.125)**2*factor/2)

    def test_exact_intervals_and_false_remainder_rejected(self):
        p.minimal_interval([.5, .5], F(1, 2), F(1, 2))
        p.minimal_upper(.5, F(1, 2))
        with self.assertRaises(ValueError):
            p.minimal_interval([.4, .4], F(1, 2), F(1, 2))
        with self.assertRaises(ValueError):
            p.minimal_upper(.49, F(1, 2))
        with self.assertRaises(ValueError):
            p.minimal_upper(.6, F(1, 2))


if __name__ == "__main__":
    unittest.main()

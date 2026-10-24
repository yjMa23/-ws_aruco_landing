"""Dyadic arithmetic boundary cases, independent of native/LP/Fraction."""
import unittest
from integer_reader import add, dyadic, less_equal, mix, strict


class Integer(unittest.TestCase):
    def test_exact_binary64_box_boundary(self):
        strict(dict(columns=2, a=[1., 0.], b=[1.]), list(map(dyadic, [1., -1.])))

    def test_positive_residual_is_rejected(self):
        with self.assertRaises(ValueError):
            strict(dict(columns=2, a=[1., 0.], b=[1.]), list(map(dyadic, [1.+2**-52, 0.])))

    def test_exact_mix_retains_sub_ulp_difference(self):
        x = mix([1., 0.], [0., 0.], 2**-54)[0]
        self.assertTrue(less_equal(x, (1, 0))); self.assertFalse(less_equal((1, 0), x))

    def test_subnormal_product_does_not_underflow(self):
        with self.assertRaises(ValueError):
            strict(dict(columns=2, a=[2**-1074, 0.], b=[0.]), list(map(dyadic, [.5, 0.])))

    def test_invalid_numeric_types_rejected(self):
        for value in (False, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                dyadic(value)

    def test_different_exponents_align_before_sum(self):
        self.assertEqual(add((1, 2), (1, 1)), (3, 2))


if __name__ == '__main__':
    unittest.main()

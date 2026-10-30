"""以独立精确Fraction定义对照每次基本运算，不运行完整物理任务。"""
from fractions import Fraction as F
import math
import random
import unittest
from dyadic_interval import make_interval


class DyadicIntervalTest(unittest.TestCase):
    def test_all_operations_match_exact_fraction_quantization(self):
        for bits in (3, 112):
            scale = 1 << bits
            I = make_interval(bits)
            floor = lambda x: F((x.numerator*scale)//x.denominator, scale)
            ceil = lambda x: -floor(-x)
            def check(got, lo, hi):
                self.assertEqual((got.lo, got.hi), (floor(lo), ceil(hi)))
            rng = random.Random(420131)
            values = [F(0), F(1, scale), F(-1, scale), F(1, 3), F(-1, 3),
                      F(1), F(-1), F.from_float(.001), F(1, scale**2)]
            values += [F(rng.randrange(-10000, 10000), rng.randrange(1, 10000)) for _ in range(200)]
            for _ in range(2000):
                a, b = sorted(rng.choices(values, k=2)); c, d = sorted(rng.choices(values, k=2))
                x, y = I(a, b), I(c, d); a, b, c, d = x.lo, x.hi, y.lo, y.hi
                check(x+y, a+c, b+d); check(x-y, a-d, b-c); check(-x, -b, -a)
                products = [a*c, a*d, b*c, b*d]; check(x*y, min(products), max(products))
                if c*d > 0:
                    reciprocal_lo, reciprocal_hi = floor(1/d), ceil(1/c)
                    products = [a*reciprocal_lo,a*reciprocal_hi,b*reciprocal_lo,b*reciprocal_hi]
                    check(x/y,min(products),max(products))
                else:
                    with self.assertRaisesRegex(ValueError, 'ZERO_DIVISOR'): x/y
                check(x.square(), 0 if a <= 0 <= b else min(a*a, b*b), max(a*a, b*b))
                check(x.absolute(), 0 if a <= 0 <= b else min(abs(a), abs(b)), max(abs(a), abs(b)))
                self.assertEqual(I.read(x.exact()).exact(), x.exact())
                if a >= 0:
                    r = x.sqrt(); self.assertLessEqual(r.lo*r.lo, a); self.assertGreaterEqual(r.hi*r.hi, b)
                    self.assertGreater((r.lo+F(1, scale))**2, a)
                    if r.hi > 0: self.assertLess((r.hi-F(1, scale))**2, b)

    def test_input_and_rejection_boundaries(self):
        I = make_interval(112)
        for number in (math.nan, math.inf, -math.inf):
            with self.assertRaisesRegex(ValueError, 'NONFINITE_INPUT'): I(number)
        with self.assertRaisesRegex(ValueError, 'INVERTED_INTERVAL'): I(2, 1)
        with self.assertRaisesRegex(ValueError, 'NEGATIVE_SQUARE_ROOT'): I(-1, 0).sqrt()
        self.assertTrue(I(-1, 1).contains(0)); self.assertTrue(I(-1, 1).includes(I(0)))
        self.assertFalse(I(-1, 1).interior_contains(I(-1, 0)))
        self.assertTrue(I(-1, 1).interior_contains(I(0)))


if __name__ == '__main__':
    unittest.main()

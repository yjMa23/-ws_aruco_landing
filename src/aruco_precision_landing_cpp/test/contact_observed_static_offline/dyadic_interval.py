"""固定二进制格点的精确有向运算；规则与逐运算Fraction量化相同。"""
from fractions import Fraction
import math


def make_interval(bits, rejected=ValueError):
    """返回给定格点/拒绝类型的区间类；无全局精度、隐藏容差或浮点运算。"""
    if type(bits) is not int or bits <= 0:
        raise ValueError('INVALID_DYADIC_PRECISION')
    scale = 1 << bits

    def need(value, reason):
        if not value:
            raise rejected(reason)

    def rational(value):
        if isinstance(value, float):
            need(math.isfinite(value), 'NONFINITE_INPUT')
        try:
            return Fraction(value)
        except (ValueError, TypeError, OverflowError) as error:
            raise rejected('INVALID_NUMBER') from error

    class I:
        __slots__ = ('_lo', '_hi')

        def __init__(self, lo, hi=None):
            if isinstance(lo, int) and (hi is None or isinstance(hi, int)):
                hi = lo if hi is None else hi
                need(lo <= hi, 'INVERTED_INTERVAL')
                self._lo, self._hi = lo*scale, hi*scale
                return
            lo, hi = rational(lo), rational(lo if hi is None else hi)
            need(lo <= hi, 'INVERTED_INTERVAL')
            self._lo = lo.numerator*scale//lo.denominator
            self._hi = -((-hi.numerator*scale)//hi.denominator)

        @classmethod
        def scaled(cls, lo, hi):
            value = cls.__new__(cls)
            value._lo, value._hi = lo, hi
            return value

        @property
        def lo(self):
            return Fraction(self._lo, scale)

        @property
        def hi(self):
            return Fraction(self._hi, scale)

        @staticmethod
        def coerce(value):
            if isinstance(value, I):
                return value
            if isinstance(value, (int, float, Fraction)):
                return I(value)
            return NotImplemented

        def __add__(self, value):
            b = self.coerce(value)
            if b is NotImplemented:
                return NotImplemented
            return I.scaled(self._lo+b._lo, self._hi+b._hi)
        __radd__ = __add__

        def __neg__(self):
            return I.scaled(-self._hi, -self._lo)

        def __sub__(self, value):
            b = self.coerce(value)
            return NotImplemented if b is NotImplemented else self+-b

        def __rsub__(self, value):
            return -self+value

        def __mul__(self, value):
            b = self.coerce(value)
            if b is NotImplemented:
                return NotImplemented
            products = [self._lo*b._lo, self._lo*b._hi, self._hi*b._lo, self._hi*b._hi]
            return I.scaled(min(products)//scale, -((-max(products))//scale))
        __rmul__ = __mul__

        def __truediv__(self, value):
            b = self.coerce(value)
            if b is NotImplemented:
                return NotImplemented
            need(b._lo*b._hi > 0, 'ZERO_DIVISOR')
            # 原Fraction实现先舍入倒数，再乘；保留两次舍入以逐位保持原输出。
            reciprocal = I.scaled(scale*scale//b._hi, -((-scale*scale)//b._lo))
            return self*reciprocal

        def __rtruediv__(self, value):
            a = self.coerce(value)
            return NotImplemented if a is NotImplemented else a/self

        def square(self):
            lo = 0 if self._lo <= 0 <= self._hi else min(self._lo**2, self._hi**2)
            hi = max(self._lo**2, self._hi**2)
            return I.scaled(lo//scale, -((-hi)//scale))

        def sqrt(self):
            need(self._lo >= 0, 'NEGATIVE_SQUARE_ROOT')
            lo, hi = math.isqrt(self._lo*scale), math.isqrt(self._hi*scale)
            if hi*hi < self._hi*scale:
                hi += 1
            return I.scaled(lo, hi)

        def absolute(self):
            return I.scaled(0 if self._lo <= 0 <= self._hi else min(abs(self._lo), abs(self._hi)),
                            max(abs(self._lo), abs(self._hi)))

        def contains(self, value):
            return self.lo <= rational(value) <= self.hi

        def includes(self, other):
            b = self.coerce(other)
            need(b is not NotImplemented, 'INVALID_NUMBER')
            return self._lo <= b._lo <= b._hi <= self._hi

        def interior_contains(self, other):
            b = self.coerce(other)
            need(b is not NotImplemented, 'INVALID_NUMBER')
            return self._lo < b._lo <= b._hi < self._hi

        def exact(self):
            a, b = self.lo, self.hi
            return [hex(a.numerator), hex(a.denominator), hex(b.numerator), hex(b.denominator)]

        @classmethod
        def read(cls, value):
            need(isinstance(value, list) and len(value) == 4, 'INVALID_EXACT_INTERVAL')
            return cls(Fraction(int(value[0], 16), int(value[1], 16)),
                       Fraction(int(value[2], 16), int(value[3], 16)))
    return I

"""Reader checks against exact hand-computed examples, not its producer."""
import unittest
from fractions import Fraction as F
from verify_evaluation_independent import exact_normal,exact_leverage,required_square


class IndependentReader(unittest.TestCase):
    def test_fraction_ldlt_non_diagonal(self):
        self.assertEqual(required_square([[2,1],[1,3]],[1,2]),F(7,5))
        with self.assertRaises(AssertionError):required_square([[1,1],[1,1]],[1,1])

    def test_normal_and_raw_moments(self):
        self.assertEqual(exact_normal([1,0,1,0]),[1,0,0])
        times=list(map(F,range(20)));self.assertEqual(exact_leverage(times,19),F(13,70))


if __name__=='__main__':unittest.main()

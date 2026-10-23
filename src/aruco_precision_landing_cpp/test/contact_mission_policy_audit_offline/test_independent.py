import unittest
from fractions import Fraction as F
from verify_independent import lower_time,sequence


class ReferenceAudit(unittest.TestCase):
    def test_initialization_and_thresholds(self):
        p=[.5,2.,.8,.5,.3,.12,2.,.3,.5]
        self.assertEqual(sequence(.5,p,.05),[.5])
        self.assertEqual(sequence(.506,p,.05),[.506,.5])
        self.assertLessEqual(sequence(2.,p,.05)[1],1.9851)

    def test_discrete_overshoot_safe_bound(self):
        p=[.5,2.,.8,.5,.3,.12,2.,.3,.5]
        for h in [2.,2.001,4.75,4.8,5.]:
            values=sequence(h,p,.05);self.assertGreaterEqual(F((len(values)-1)*.05)+F(1e-10),lower_time(h,p,.05))


if __name__=='__main__':unittest.main()

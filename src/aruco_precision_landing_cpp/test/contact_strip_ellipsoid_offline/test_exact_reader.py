import math,unittest
from fractions import Fraction as F
from verify_exact import check,ldlt


def fixture():
    pack=lambda q:[q[i][j]for i in range(6)for j in range(i,6)]
    old=[[float(i==j)for j in range(6)]for i in range(6)];new=[[0. for _ in range(6)]for _ in range(6)]
    for i in range(6):new[i][i]=.506 if i==0 else 1.011
    a=[1.,0.,0.,0.,0.,0.];radius=math.nextafter(math.sqrt(.506),math.inf)
    return [0.]*6+pack(old)+a+[0.,.1,1.,1.,1.02,0.]+[0.]*6+pack(new)+a+[-radius,radius]


class ExactReader(unittest.TestCase):
    def test_psd_singular_and_strict_negative(self):
        ldlt([[F(1),F(1)],[F(1),F(1)]])
        with self.assertRaises(AssertionError):ldlt([[F(1),F(2)],[F(2),F(1)]])
        with self.assertRaises(AssertionError):ldlt([[F(0),F(1)],[F(1),F(2)]])

    def test_corrupted_center_and_shape_and_support_reject(self):
        x=fixture();check(0,x)
        for index,value in [(39,1.),(45,.4),(73,.1)]:
            bad=x.copy();bad[index]=value
            with self.assertRaises(AssertionError):check(0,bad)


if __name__=='__main__':unittest.main()

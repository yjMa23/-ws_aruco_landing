import unittest
from fractions import Fraction as F
import numpy as np
from constraint_loss_diagnostic import construct


def gaussian_score(q,e):
    rows=[[F(v)for v in row]+[F(b)]for row,b in zip(q,e)];n=len(rows)
    for j in range(n):
        pivot=next(i for i in range(j,n)if rows[i][j]);rows[j],rows[pivot]=rows[pivot],rows[j];scale=rows[j][j];rows[j]=[v/scale for v in rows[j]]
        for i in range(n):
            if i!=j:
                scale=rows[i][j];rows[i]=[a-scale*b for a,b in zip(rows[i],rows[j])]
    return sum((F(v)*r[-1]for v,r in zip(e,rows)),F(0))
def verify(w):
    theta=list(map(F,w['theta_normalized']));c=list(map(F,w['center']));a=list(map(F,w['a']));error=[x-y for x,y in zip(theta,c)]
    score=gaussian_score(w['shape'],error);assert score==F(w['exact_ellipsoid_score_square'])<=1 and all(abs(x)<=1 for x in theta)
    margin=abs(sum((x*y for x,y in zip(a,theta)),F(0))-F(w['y']))-F(w['epsilon_upper']);assert margin==F(w['exact_strip_violation'])>0


class ConstraintLoss(unittest.TestCase):
    def test_exact_witness_and_tampered_margin(self):
        leaf={'center':np.zeros(6),'shape':np.eye(6),'index':0};a=[F(1)]+[F(0)]*5;w=construct(leaf,a,F(0),F(1,4));self.assertIsNotNone(w);verify(w)
        bad=dict(w,theta_normalized=['2']+w['theta_normalized'][1:])
        with self.assertRaises(AssertionError):verify(bad)
    def test_contained_constraint_has_no_counterexample(self):
        leaf={'center':np.zeros(6),'shape':np.eye(6),'index':0};self.assertIsNone(construct(leaf,[F(1)]+[F(0)]*5,F(0),F(2)))


if __name__=='__main__':unittest.main()

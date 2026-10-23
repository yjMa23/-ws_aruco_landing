import copy,math,random,unittest
from fractions import Fraction as F
from verify_cached import dot,dyadic,prepare,sparse,reference
class Independent(unittest.TestCase):
    def setUp(self):self.m=prepare({'A':[[1.],[-1.]],'b':[.5,.5],'strict_fraction_witness':['0']})
    def test_exact_dyadic_arithmetic_extremes(self):
        values=[0.,.1,-.3,5e-324,1e300,-1e300];rng=random.Random(343)
        for k in range(30):
            a=[rng.choice(values)for _ in range(k)];b=[rng.choice(values)for _ in range(k)];self.assertEqual(dot(list(map(dyadic,a)),list(map(dyadic,b))),sum((F(x)*F(y)for x,y in zip(a,b)),F(0)))
    def test_box_and_sparse_exact(self):
        self.assertEqual(sparse(self.m,[1.],{'rows':[],'weights':[],'bound':1.}),F(1));self.assertEqual(sparse(self.m,[1.],{'rows':[0],'weights':[1.],'bound':.5}),F(.5))
    def test_sparse_tamper_rejected(self):
        good={'rows':[0],'weights':[1.],'bound':.5}
        for field,value in [('bound',.49),('weights',[-1.]),('rows',[2]),('rows',[0,0]),('weights',[]),('weights',[math.inf])]:
            bad=copy.deepcopy(good);bad[field]=value
            with self.assertRaises(AssertionError):sparse(self.m,[1.],bad)
    def test_reference_tamper_rejected(self):
        good={'valid':True,'status':0,'dual':[1.,0.],'bound':.5};self.assertEqual(reference(self.m,[1.],good),F(.5))
        for field,value in [('bound',.49),('dual',[]),('valid',False),('status',2)]:
            bad=copy.deepcopy(good);bad[field]=value
            with self.assertRaises(AssertionError):reference(self.m,[1.],bad)
    def test_bad_witness_and_shapes(self):
        for matrix in [{'A':[[1.],[-1.]],'b':[.5,.5],'strict_fraction_witness':['.5']},{'A':[[1.,2.],[1.]],'b':[.5,.5],'strict_fraction_witness':['0','0']}]:
            with self.assertRaises(AssertionError):prepare(matrix)
if __name__=='__main__':unittest.main()

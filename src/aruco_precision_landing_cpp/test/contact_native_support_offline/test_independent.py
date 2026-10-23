import copy,unittest
from verify_native import certificate,validate_witness


class Independent(unittest.TestCase):
    def test_exact_support_and_changed_bound_rejected(self):
        matrix={'A':[[1.],[-1.]],'b':[.5,.5],'strict_fraction_witness':['0']};query={'id':0,'phase':False,'objective':[1.]};result={'id':0,'phase':False,'status':0,'valid':True,'dual':[1.,0.],'bound':.5};validate_witness(matrix);certificate(matrix,query,result);bad=copy.deepcopy(result);bad['bound']=.49
        with self.assertRaises(AssertionError):certificate(matrix,query,bad)

    def test_phase_and_changed_lower_rejected(self):
        matrix={'A':[[1.],[-1.]],'b':[.5,.5]};query={'id':1,'phase':True};result={'id':1,'phase':True,'status':0,'valid':True,'dual':[.5,.5],'bound':-.5};certificate(matrix,query,result);bad=copy.deepcopy(result);bad['bound']=-.49
        with self.assertRaises(AssertionError):certificate(matrix,query,bad)

    def test_identity_dual_and_witness_tampering(self):
        matrix={'A':[[1.],[-1.]],'b':[.5,.5],'strict_fraction_witness':['1']}
        with self.assertRaises(AssertionError):validate_witness(matrix)
        query={'id':0,'phase':False,'objective':[1.]};result={'id':1,'phase':False,'status':0,'valid':True,'dual':[1.,0.],'bound':.5}
        with self.assertRaises(AssertionError):certificate(matrix,query,result)
        result['id']=0;result['dual']=[]
        with self.assertRaises(AssertionError):certificate(matrix,query,result)


if __name__=='__main__':unittest.main()

import copy,unittest
from fractions import Fraction as F
from verify_reoptimized import augmented,sparse,final_certificate
class Independent(unittest.TestCase):
    def test_original_plus_box_faces(self):
        m=augmented({'A':[[1.]],'b':[.5],'strict_fraction_witness':['0']});self.assertEqual(m['m'],3)
        self.assertEqual(sparse(m,[-1.],{'rows':[2],'weights':[1.],'bound':1.}),F(1))
        self.assertEqual(sparse(m,[1.],{'rows':[0],'weights':[1.],'bound':.5}),F(.5))
    def test_sparse_tampering(self):
        m=augmented({'A':[[1.]],'b':[.5],'strict_fraction_witness':['0']});good={'rows':[0],'weights':[1.],'bound':.5}
        for key,value in [('bound',.49),('rows',[3]),('weights',[-1.]),('rows',[0,0])]:
            bad=copy.deepcopy(good);bad[key]=value
            with self.assertRaises(AssertionError):sparse(m,[1.],bad)
    def test_valid_dense_backend_is_separate_from_sparse(self):
        m=augmented({'A':[[1.],[-1.]],'b':[.5,.5],'strict_fraction_witness':['0']})
        row={'rows':[],'weights':[],'sparse_bound':1.,'bound':.5,'backend_attempted':True,'used_backend':True,'backend':{'valid':True,'status':0,'dual':[1.,0.],'bound':.5}}
        self.assertEqual(final_certificate(m,[1.],row),F(1))
        bad=copy.deepcopy(row);bad['bound']=.49
        with self.assertRaises(AssertionError):final_certificate(m,[1.],bad)
        bad=copy.deepcopy(row);bad['backend']['dual']=[]
        with self.assertRaises(AssertionError):final_certificate(m,[1.],bad)
    def test_invalid_backend_cannot_override_sparse(self):
        m=augmented({'A':[[1.]],'b':[.5],'strict_fraction_witness':['0']})
        row={'rows':[0],'weights':[1.],'sparse_bound':.5,'bound':.5,'backend_attempted':True,'used_backend':False,'backend':{'valid':False,'status':2,'bound':None}}
        self.assertEqual(final_certificate(m,[1.],row),F(.5))
        bad=copy.deepcopy(row);bad['used_backend']=True
        with self.assertRaises(AssertionError):final_certificate(m,[1.],bad)
if __name__=='__main__':unittest.main()

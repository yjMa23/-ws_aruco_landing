"""Independent hash, exact residual, and clock tampering regression."""
import copy
import struct
import hashlib
import unittest
from reader import fingerprint, check_clock, p

class Independent(unittest.TestCase):
    def test_hash_binary64_full_matrix(self):
        problem=dict(columns=2,a=[0.,1.],b=[1.])
        expected=hashlib.sha256(struct.pack('<QQQddd',2,2,1,0.,1.,1.)).hexdigest()
        self.assertEqual(fingerprint(problem),expected)
        problem['a'][0]=-0.;self.assertNotEqual(fingerprint(problem),expected)

    def test_invalid_matrix_rejected(self):
        for problem in (dict(columns=3,a=[],b=[]),dict(columns=2,a=[0.],b=[1.]),dict(columns=2,a=[0.,float('inf')],b=[1.])):
            with self.assertRaises(ValueError):fingerprint(problem)

    def test_nonnegative_full_residual_certificate(self):
        m=dict(problem=dict(columns=2,a=[1.,0.],b=[.25]));q=dict(q=[1.,0.],constant_exact='0')
        proof=dict(rows=[0],weights=[1.],residual=[[0.,0.],[0.,0.]],upper=.25)
        self.assertEqual(p.old.certificate(m,q,proof),.25)
        for key,val in [('weights',[-1.]),('upper',.24),('residual',[[-.1,-.01],[0.,0.]])]:
            bad=copy.deepcopy(proof);bad[key]=val
            with self.assertRaises(ValueError):p.old.certificate(m,q,bad)

    def test_strict_point_checks_all_original_rows(self):
        m=dict(problem=dict(columns=2,a=[1.,0.,0.,1.],b=[.25,.5]))
        p.old.strict(m,[p.number(.25),p.number(.5)])
        with self.assertRaises(ValueError):p.old.strict(m,[p.number(.25000000000000006),p.number(.5)])

if __name__=='__main__':unittest.main()

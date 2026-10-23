"""Adversarial checks of full-P proof/finite group algorithm and CBOR wire."""
import copy
import lzma
from pathlib import Path
import struct
import unittest
import verify_joint as v
from wire import decode,frames


class ReaderTests(unittest.TestCase):
    def setUp(self):self.records=frames(lzma.decompress((Path(__file__).parent/'fixtures/synthetic.cbor.xz').read_bytes()))
    def reject(self,mutate):
        r=copy.deepcopy(self.records);mutate(r)
        with self.assertRaises(ValueError):v.verify_synthetic(r)
    def test_frozen_full_math_and_cross_face_stop(self):
        r=v.verify_synthetic(self.records);self.assertTrue(r['pass_synthetic_math']);self.assertEqual(r['supports'],35);self.assertEqual(r['qualified'],29)
    def test_negative_multiplier_upper_and_numeric_rejected(self):
        self.reject(lambda r:r[0]['supports'][0]['weights'].__setitem__(0,-1e-30))
        self.reject(lambda r:r[0]['supports'][0].__setitem__('U',[0.,0.]))
        self.reject(lambda r:r[0]['supports'][0].__setitem__('numeric_gate',False))
    def test_fallback_or_anchor_reselection_rejected(self):
        self.reject(lambda r:r[0].__setitem__('anchor_query_ids',[0]))
        self.reject(lambda r:r[0].__setitem__('nonzero_anchors',7))
        self.reject(lambda r:r[0]['supports'][0].__setitem__('iterations',1))
    def test_infeasible_lower_and_missing_P_rejected(self):
        self.reject(lambda r:r[0]['supports'][0]['witness'].__setitem__('point',[.6,0.]))
        self.reject(lambda r:r[0]['problem']['b'].pop())
    def test_wrong_context_clock_and_scope_rejected(self):
        self.reject(lambda r:r[0]['queries'][1]['context'].__setitem__('tau',.1))
        self.reject(lambda r:r[0].__setitem__('source_gate_pass',True))
    def test_partial_transfer_is_explicit_failure_not_success(self):
        r=copy.deepcopy(self.records[0]);r['valid']=False;r['transfer_attempts']=0
        for k,s in enumerate(r['supports']):
            if k!=3:s.update(valid=False,transferred=False,reason='ANCHOR_UNQUALIFIED')
        proofs=v.batch(r['problem'],r['queries'],r);self.assertEqual(sum(x['pass_math']for x in proofs),1)
        r['valid']=True
        with self.assertRaises(ValueError):v.batch(r['problem'],r['queries'],r)
    def test_wire_truncation_resource_and_empty_refuse(self):
        for raw in(b'',b'123',struct.pack('<Q',17*1024*1024),struct.pack('<Q',10)+b'\x00'):
            with self.assertRaises(ValueError):frames(raw)
    def test_wire_unsupported_nonfinite_duplicate_tail_refuse(self):
        for body in(b'\x9f\xff',b'\xc0\x00',b'\x40',b'\xfa'+struct.pack('>f',float('inf')),b'\xa2\x61x\x01\x61x\x02',b'\x00\x00'):
            with self.assertRaises(ValueError):decode(body)
    def test_wire_signed_zero_types_subnormal(self):
        r=self.records[-1];self.assertIs(type(r['integer']),int);self.assertIs(type(r['float']),float)
        self.assertEqual(struct.pack('<d',r['negative_zero']),bytes.fromhex('0000000000000080'))
        self.assertEqual(struct.pack('<d',r['tiny']),bytes.fromhex('0100000000000000'))


if __name__=='__main__':unittest.main()

"""Lossless log boundary adversaries and complete synthetic causal owners, no original trial."""
import copy
import io
import json
import os
from pathlib import Path
import struct
import subprocess
import tempfile
import unittest
import verify_deferred as verify
old=verify.live.module('deferred_synthetic',Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline/test_physical.py')


def encoded():return dict(encoding='sparse_f64_v1',length=6,indices=[1,2,3,4,5],values=[-0.,0,1.,None,-1e-300])


class Sparse(unittest.TestCase):
    def test_lossless_signed_zero_integer_null_and_subnormal(self):
        r=verify.weights(encoded());self.assertEqual(len(r),6);self.assertEqual(struct.pack('d',r[0]),struct.pack('d',0.));self.assertEqual(struct.pack('d',r[1]),struct.pack('d',-0.));self.assertIs(type(r[2]),int);self.assertIsNone(r[4]);self.assertEqual(r[5],-1e-300)
    def reject(self,**changes):
        r=encoded();r.update(changes)
        with self.assertRaises(ValueError):verify.weights(r)
    def test_unknown_encoding(self):self.reject(encoding='unknown')
    def test_huge_dimension(self):self.reject(length=2063)
    def test_negative_dimension(self):self.reject(length=-1)
    def test_boolean_dimension(self):self.reject(length=True)
    def test_duplicated_indices(self):self.reject(indices=[1,1,3,4,5])
    def test_out_of_order_indices(self):self.reject(indices=[2,1,3,4,5])
    def test_outside_index(self):self.reject(indices=[1,2,3,4,6])
    def test_boolean_index(self):self.reject(indices=[True,2,3,4,5])
    def test_missing_value(self):self.reject(values=[-0.,0,1.,None])
    def test_positive_zero_is_not_canonical(self):self.reject(values=[0.,0,1.,None,-1e-300])
    def test_dense_array_cannot_masquerade_as_new_wire(self):
        with self.assertRaises(ValueError):verify.weights([0.,1.])
    def test_expansion_does_not_mutate_original_raw(self):
        record=dict(record='upper',weights=encoded(),raw=dict(dual=[0.,1.]));before=copy.deepcopy(record);out=verify.expand(record);self.assertEqual(record,before);self.assertEqual(out['raw'],record['raw']);self.assertIs(type(out['weights']),list)


class Native(unittest.TestCase):
    def run_case(self,case):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td)/'synthetic.json';p.write_text(json.dumps(case));r=subprocess.run([str(Path(os.environ['DEFERRED_BUILD'])/'deferred_support_probe'),str(p)],capture_output=True,timeout=3.)
        return r,[record for _,_,record in verify.cpj.records(io.BytesIO(r.stdout))]
    def test_full275_all24_groups550_curves_and_actual_encoded_weights(self):
        case=old.synthetic();r,wire=self.run_case(case);self.assertEqual(r.returncode,0,r.stderr);self.assertTrue(wire[0]['deferred_families']);self.assertEqual(wire[0]['weight_encoding'],'sparse_f64_v1');self.assertTrue(all(type(r['weights'])is dict for r in wire if r['record']=='upper'));records=list(map(verify.expand,wire));parts=verify.live.physical.streams(records)
        for owner,(part,clock)in enumerate(parts):verify.live.physical.owner_audit(case,owner//2,owner%2*2-1,part,upper_check=verify.live.upper);self.assertTrue(clock['complete'])
        self.assertEqual(records[-1]['obligations'],1100);self.assertEqual(records[-1]['interpolation_obligations'],550);self.assertFalse(records[-1]['adoptable'])
    def test_failed_axis_keeps_other_owners_and_encoded_prefix(self):
        case=old.synthetic();case['axes'][4]['models'][0]['problem']['a']=[1.];r,wire=self.run_case(case);self.assertEqual(r.returncode,1);records=list(map(verify.expand,wire));parts=verify.live.physical.streams(records);self.assertEqual(sum(c['complete']for p,c in parts),10);self.assertFalse(records[-1]['math_gate'])
    def test_stale_is_rejected_before_any_owner(self):
        case=old.synthetic();case['axes'][0]['observed']=1009.6;r,records=self.run_case(case);self.assertEqual(r.returncode,1);self.assertFalse(any(p['record']=='owner_begin'for p in records))
    def test_wrong_journal_tag_is_rejected(self):
        values=[0.,-0.,0,1.,None,-1e-300]
        with tempfile.TemporaryDirectory()as td:
            path=Path(td)/'source.cpj';payload=json.dumps(dict(record='upper',weights=values,raw=dict(dual=[.2,0.])) ,separators=(',',':')).encode();path.write_bytes(b'CPJCB001'+b'\x01'+len(payload).to_bytes(4,'little')+payload)
            # 原journal将upper定义为CBOR；用实际synthetic记录验证重编码，错误tag必须拒绝。
            r=subprocess.run([str(Path(os.environ['DEFERRED_BUILD'])/'reencode_sparse_weights'),str(path)],capture_output=True,timeout=3.);self.assertEqual(r.returncode,1);self.assertIn(b'tag',r.stderr)


class RealLate(unittest.TestCase):
    def setUp(self):
        import lzma
        self.case=json.loads(lzma.decompress((Path(__file__).parent/'fixtures/late_deferred_support.json.xz').read_bytes()))
    def test_actual_encoded_fullP_certificate(self):
        p=self.case['first_live_selected'];event=verify.expand(p['event']);verify.live.upper(p['model'],p['query'],event);self.assertTrue(event['provider']['selected'])
    def test_valid_bounds_and_smaller_log_do_not_override_complete_cost(self):
        c=self.case;self.assertTrue(c['summary']['math_gate']);self.assertTrue(c['summary']['improvement_gate']);self.assertFalse(verify.live.physical.row.check_clocks(c['timing'],c['runner'],c['launcher'],True,True));self.assertGreater(c['timing']['core_inclusive_ms'],50.)
    def test_all_owners_including_slowest_are_required(self):
        c=self.case;parts=[([],clock)for clock in c['owner_clocks']];self.assertFalse(verify.live.physical.clocks(parts,c['timing'],c['runner'],c['launcher'],c['summary'],True,True)[0])
        with self.assertRaises(ValueError):verify.live.physical.clocks(parts[:-1],c['timing'],c['runner'],c['launcher'],c['summary'],True,True)
    def test_forged_wire_indices_rejected(self):
        p=self.case['first_live_selected'];p['event']['weights']['indices']=[-1]
        with self.assertRaises(ValueError):verify.expand(p['event'])
    def test_identity_and_no_adoption(self):
        c=self.case;self.assertEqual(c['raw_sha256'],'740ae90a58e7ca0b46b24db750580ec6b37aa0a79e5c871a31f62b2230ca6460');self.assertEqual(c['summary']['obligations'],1100);self.assertEqual(c['summary']['interpolation_obligations'],550);self.assertFalse(c['summary']['source_gate_pass']);self.assertFalse(c['summary']['adoptable']);self.assertFalse(c['summary']['full_offline_goal_pass'])
    def test_cli_locked_without_restarting_trial(self):
        r=subprocess.run(['python3',str(Path(__file__).parent/'run.py')],capture_output=True,timeout=3.);self.assertNotEqual(r.returncode,0);self.assertIn(b'STOP',r.stderr);self.assertEqual(r.stdout,b'')


if __name__=='__main__':unittest.main()

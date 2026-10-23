import copy,hashlib,json,tempfile,unittest
from fractions import Fraction as F
import numpy as np
from pathlib import Path
from verify_development import I,exact,high_precision_basis,independent_gap,recipe,specifications,verify_channel,verify_frozen_outputs


class IndependentReader(unittest.TestCase):
    def test_high_precision_check_rejects_removed_taylor_padding(self):
        h={'times':[1000.,1001.],'values':[0.,0.],'errors':[.01,.01]};spec=specifications(h,2,(1.,1.4));_,pad,intervals=recipe(spec,I(1002.));high_precision_basis(spec,F(1002.),intervals,None,{},float(pad))
        with self.assertRaises(AssertionError):high_precision_basis(spec,F(1002.),intervals,None,{},0.)

    def test_output_freeze_hash_is_applied_to_actual_bytes(self):
        with tempfile.TemporaryDirectory()as directory:
            run=Path(directory);(run/'data').write_bytes(b'original');(run/'original_output_freeze.json').write_text(json.dumps({'sha256':{'data':hashlib.sha256(b'original').hexdigest()}}));verify_frozen_outputs(run);(run/'data').write_bytes(b'changed')
            with self.assertRaises(AssertionError):verify_frozen_outputs(run)

    def test_full_affine_certificate_replay_and_corrupted_upper_rejected(self):
        from retained_halfspace import solve_axis
        h={'times':[1000.+i*.1 for i in range(25)],'values':[.02*i for i in range(25)],'errors':[.01]*25};origin=h['times'][-1];result=solve_axis(h,0,origin);proof=verify_channel(h,result,0,origin,{})
        self.assertEqual(proof['exact_certificates'],6);bad=copy.deepcopy(result);bad['nodes'][0]['support'][0]['upper']=-999.
        with self.assertRaises(AssertionError):verify_channel(h,bad,0,origin,{})

    def test_exact_phase_support_and_corrupt_weights(self):
        a=np.array([[1.,0.],[-1.,0.]]);b=np.array([.1,.2]);self.assertEqual(exact(a,b,[[0,1.]],[1.,0.]),F(.1));self.assertEqual(exact(a,b,[[0,1.],[1,1.]]),-(F(.1)+F(.2))/2)
        for weights in [[[0,-1.]],[[0,1.],[0,2.]],[[2,1.]]]:
            with self.assertRaises(AssertionError):exact(a,b,weights,[1.,0.])

    def test_geometric_gap_of_only_translation_matches_exact_contract(self):
        center=[0.]*6;lo=[0.,0.,-.001,0.,0.,0.];hi=[0.,0.,.002,0.,0.,0.];actual=independent_gap(center,lo,hi);self.assertLess(abs(float(actual)-(.002+2e-10)),1e-18)


if __name__=='__main__':unittest.main()

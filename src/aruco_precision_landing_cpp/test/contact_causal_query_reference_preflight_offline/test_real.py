"""Original current-P certificates, full window boundaries and the performance STOP remain distinct."""
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import unittest
from causal_reference_math import old,physical,affine


class RealCommonReference(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        raw=(Path(__file__).parent/'fixtures/common_reference_stop.json.xz').read_bytes()
        if hashlib.sha256(raw).hexdigest()!='dbb8739adaa5b0e9be2629016b0349f5fc4661b927251cc20fe5d05d4eda88ab':raise ValueError('ORIGINAL_COMMON_REFERENCE_STOP')
        cls.data=json.loads(lzma.decompress(raw))

    def test_original_full_heave_P_nonnegative_certificates_survive_exact_reference_shift(self):
        x=self.data
        for item in x['proofs']:self.assertEqual(old.row.demand.certificate(x['model'],item['query'],item['proof']),F(item['expected_upper']))

    def test_cpp_published_means_match_fixed_order_python_and_original_physical_prior_is_unchanged(self):
        x=self.data;self.assertTrue(old.same([affine(b)for b in x['absolute_endpoint_input']],x['native_probe']['mean_pva']));M,acc,J=physical.constants(x['model'],x['mean_pva'][2]);before,_,beforeJ=physical.constants(x['model'],x['old_reference_mean'][2]);self.assertEqual(J,beforeJ);self.assertEqual(before-M,abs(F(x['old_reference_mean'][2][2])));self.assertEqual(acc,(-M,M))

    def test_common_reference_full_window_is_not_an_extension_of_old160ms(self):
        x=self.data;w=x['windows'];self.assertEqual(F(w['old_reference_direct_baseline']),F(.11));self.assertEqual(F(w['old_reference_physical']),F(.16));self.assertEqual(F(w['common_affine_baseline']),F(.095));self.assertEqual(F(w['common_affine_physical']),F(.16));self.assertEqual(x['hypothetical_after50ms_s'],.11);self.assertTrue(x['math_gate']);self.assertEqual([c['ideal_cell_sufficient']for c in x['cells']['common_affine_baseline']],[True,False,False,False]);self.assertEqual([c['ideal_cell_sufficient']for c in x['cells']['common_affine_physical']],[True,True,True,False])

    def test_zero_joint_family_work_reduction_keeps_complete_source_and_commands_unqualified(self):
        x=self.data;self.assertEqual(x['performance_status'],'STOP_Q_AND_FAMILY_WORK_UNCHANGED')
        for w in x['work_invariant']:self.assertEqual(w['reference_only_reduction_fraction'],0);self.assertFalse(w['opportunity_pass'])
        for k in ('source_gate_pass','adoptable','full_offline_goal_pass'):self.assertIs(x[k],False)
        for k in ('observation_to_publication_ms','handover_ms','command_adoption_ms','actual_command_driven_state_reachability'):self.assertIsNone(x[k])

"""Actual complete-window certificates pass, inclusive costs fail; never rerun producer."""
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import subprocess
import sys
import unittest
from unittest.mock import patch
from verify_position import old,need
PATH=Path(__file__).resolve().parent/'fixtures/complete_cost_stop.json.xz'
SHA='5fbacd4dd1d29ef3c242f0d089869da7ee7b01f33c6d0702dc3272963ec37dfa'


def fixture():
    need(hashlib.sha256(PATH.read_bytes()).hexdigest()==SHA,'ACTUAL_COMPLETE_COST_FIXTURE');return json.loads(lzma.decompress(PATH.read_bytes()))


def check(data):
    need(data['stop']is True and data['not_physical_infeasibility']is True and data['all_business_complete']is True,'COMPLETE_BUT_STOPPED');need(all(data[k]is False for k in ('development_pass','source_gate_pass','adoptable','full_offline_goal_pass')),'NO_NARROW_MODULE_QUALIFICATION');need(all(data[k]is None for k in ('observation_to_publication_ms','handover_ms','command_adoption_ms')),'UNKNOWN_CLOCKS_STAY_NULL')
    need((data['groups'],data['endpoint_certificates'],data['coefficients'],data['native_calls'],data['phases'],data['upper_calls'],data['lower_calls'])==(24,1100,1088,23,12,87,20),'ALL_ACTUAL_BUSINESS_COMPLETE');need(data['core_ns']==85295005>25000000 and data['max_owner_ns']==62462777>10290698 and data['parent_ns']==334442459<=450000000 and data['dom_ns']+data['core_ns']==data['internal_ns'] and data['prepared_ns']<=data['joined_ns']<=data['core_ns']<=data['internal_ns']<=data['parent_ns'],'ORIGINAL_INCLUSIVE_COST_GATES')
    for c in data['cases']:
        m,q,p=c['model'],c['query'],c['proof'];need(m['revision']==q['revision'] and p['upper']==c['upper'],'ORIGINAL_P_AND_UPPER');old.row.demand.certificate(m,q,p)
        if c['family']is not None:old.completed.family(m,q,c['family'],p)
        point=list(map(F,c['strict_point_exact']));a,b=old.row.demand.original(c['lower_model']);need(len(point)==c['lower_model']['problem']['columns']and all(sum((v*x for v,x in zip(row,point)),F(0))<=bound for row,bound in zip(a,b)),'FULL_ORIGINAL_P_AND_UNITBOX_POINT');L=F(c['lower']);U=F(c['upper']);exact=F(c['lower_query']['constant_exact'])+sum((F(v)*x for v,x in zip(c['lower_query']['q'],point)),F(0));need(L<=exact and 0<=U-L==F(c['gap_exact'])<=F(1e-9)*max(F(1),abs(L))and c['tight']is True,'ORIGINAL_TIGHTNESS_PASSES')
    need(F(data['baseline_runs_exact'][0][1])==F(.11)and F(data['new_runs_exact'][0][1])==F(.16)and data['new_full_run_s']==.16 and data['hypothetical_after50ms_s']==.11,'COMPLETE_CONTINUOUS160_NOT_ADOPTED');need(data['selected_cells'][0]['ideal_gap_budget_m']<.005<data['selected_cells'][1]['ideal_gap_budget_m'],'ORIGINAL5MM_BOUNDARY');return True


class RealStop(unittest.TestCase):
    def test_actual_current_and_future_nonnegative_proofs_strict_points_and_cost_stop(self):
        with patch.object(subprocess,'Popen',side_effect=AssertionError('NO_NATIVE')):self.assertTrue(check(fixture()))

    def test_all_23_native_calls_and_full160ms_do_not_override_failed_cost_gate(self):
        data=fixture();self.assertEqual(PATH.stat().st_size,25404);self.assertEqual([c['tau']for c in data['cases']],[0.,.16]);self.assertTrue(check(data))

    def test_fake_qualification_and_zero_unknown_clock_rejected(self):
        for key in ('development_pass','source_gate_pass','adoptable','full_offline_goal_pass','observation_to_publication_ms','handover_ms','command_adoption_ms'):
            data=fixture();data[key]=0 if key.endswith('_ms')else True
            with self.assertRaises(ValueError,msg=key):check(data)

    def test_original_P_direction_weight_and_point_tampering_fail(self):
        for kind in ('version','weight','q','point'):
            data=fixture();c=data['cases'][0]
            if kind=='version':c['query']['revision']+=1
            if kind=='weight':c['proof']['weights'][0]=-1.
            if kind=='q':c['query']['q'][0]+=1.
            if kind=='point':c['strict_point_exact'][0]='100'
            with self.assertRaises(ValueError,msg=kind):check(data)

    def test_failed_full_cost_and_missing_obligations_are_not_deleted(self):
        for key in ('core_ns','max_owner_ns','coefficients','endpoint_certificates','native_calls'):
            data=fixture();data[key]=0
            with self.assertRaises(ValueError,msg=key):check(data)

    def test_CLI_is_stopped_before_any_fixed_native_execution(self):
        p=subprocess.run([sys.executable,str(Path(__file__).resolve().parent/'run_publication.py')],capture_output=True,timeout=3);self.assertNotEqual(p.returncode,0);self.assertIn(b'STOP:',p.stderr)

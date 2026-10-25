"""Small actual-P dominance counterexamples, full-row witnesses and window boundary."""
import copy
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import subprocess
import unittest
from unittest.mock import patch
from audit import global_bracket,old,need

PATH=Path(__file__).resolve().parent/'fixtures/local_global_physical.json.xz'
SHA='0e3438a62921d1970ed5541a62c04cfe1d9b1db971fce1b347d7d965e5795394'


def fixture():
    need(hashlib.sha256(PATH.read_bytes()).hexdigest()==SHA,'ACTUAL_P_FIXTURE_IDENTITY');return json.loads(lzma.decompress(PATH.read_bytes()))


def check(data):
    need(data['old_candidate_still_STOP']is True and data['not_physical_infeasibility']is True,'OLD_FAILURE_RETAINED')
    need(all(data[k]is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'NO_SOURCE_OR_CONTROL_QUALIFICATION');need(all(data[k]is None for k in ('publication_ms','handover_ms','command_adoption_ms','actual_command_driven_state')),'NO_FAKE_CLOCK_OR_STATE')
    for c in data['cases']:
        m,q,p=c['winning_model'],c['query'],c['proof'];need(q['revision']==m['revision'],'ORIGINAL_WINNING_P_VERSION');old.row.demand.certificate(m,q,p)
        point=list(map(F,c['point_exact']));a,b=old.row.demand.original(m);need(len(point)==m['problem']['columns'],'STRICT_POINT_SHAPE');need(all(sum((v*x for v,x in zip(row,point)),F(0))<=bound for row,bound in zip(a,b)),'ALL_ORIGINAL_ROWS_AND_UNITBOX')
        exact=F(q['constant_exact'])+sum((F(v)*x for v,x in zip(q['q'],point)),F(0));L=F(c['strict_lower']);need(L<=exact and F(c['local_upper'])<=L,'OTHER_MODEL_STRICT_LOWER_DOMINATES')
        need(c['local_tight']is False and F(c['local_upper'])-F(c['local_lower'])>F(1e-9)*max(F(1),abs(F(c['local_lower']))),'LOCAL_FAILURE_NOT_RELABELLED')
        expected=global_bracket(c['peers'],c['members']);need(expected==c['global_expected'] and expected['tight'],'SAME_FULL_GLOBAL_BRACKET')
    old_run=F(data['baseline_runs_exact'][0][1]);new_run=F(data['physical_runs_exact'][0][1]);need(old_run==F(.11) and new_run==F(.16) and new_run-old_run>=F('.05'),'SAME_CLOCK_COMPLETE_RUNS');need(data['selected_cells'][2]['end']==.16 and data['selected_cells'][2]['ideal_gap_budget_m']<.005<data['selected_cells'][3]['ideal_gap_budget_m'],'ORIGINAL5MM_BOUNDARY')
    return True


class Real(unittest.TestCase):
    def test_actual_two_failed_local_groups_and_strict_other_P_dominance_without_child(self):
        with patch.object(subprocess,'Popen',side_effect=AssertionError('NO_CHILD')):self.assertTrue(check(fixture()))

    def test_fake_qualification_zero_unknown_clock_or_modified_local_stop_rejected(self):
        for key in ('source_gate_pass','adoptable','full_offline_goal_pass','publication_ms','actual_command_driven_state','old_candidate_still_STOP'):
            data=fixture();data[key]=0 if key.endswith('_ms')or key=='actual_command_driven_state'else not data[key]
            with self.assertRaises(ValueError,msg=key):check(data)

    def test_wrong_version_negative_weight_infeasible_point_and_wrong_global_clock_fail(self):
        for kind in ('version','weight','point','clock'):
            data=fixture();c=data['cases'][0]
            if kind=='version':c['query']['revision']+=1
            if kind=='weight':c['proof']['weights'][0]=-1.
            if kind=='point':c['point_exact'][0]='100'
            if kind=='clock':c['peers'][0][1]['tau']=.16
            with self.assertRaises(ValueError,msg=kind):check(data)

    def test_longer_ideal_window_is_not_reachability_or_adoption(self):
        data=fixture();self.assertEqual(PATH.stat().st_size,25324);self.assertEqual(data['hypothetical_after50ms_s'],.11);self.assertIsNone(data['actual_command_driven_state']);self.assertTrue(check(data))

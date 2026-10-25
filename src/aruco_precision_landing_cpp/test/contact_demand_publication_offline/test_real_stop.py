"""Two actual full-P failed brackets and recorded costs; read-only, no native replay."""
from copy import deepcopy
from fractions import Fraction as F
import hashlib
import json
import lzma
from pathlib import Path
import subprocess
import sys
import unittest
from verify_publication import row,completed,need
PATH=Path(__file__).resolve().parent/'fixtures/actual_publication_stop.json.xz'
SHA='0fb18e7d02c660a116f5bc7c76e0ba25aca77aac9540fd41c37d2a81582ea969'


def fixture():
    need(hashlib.sha256(PATH.read_bytes()).hexdigest()==SHA,'ACTUAL_FAILURE_FIXTURE_IDENTITY')
    with lzma.open(PATH,'rt')as f:return json.load(f)


def check(data):
    need(data['stop'] is True and data['not_physical_infeasibility'] is True and all(data[k] is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'NO_QUALIFICATION_OR_PHYSICAL_IMPOSSIBILITY_CLAIM')
    need(all(data[k] is None for k in ('full_required_native_calls','new_full_run_s','publication_ms','handover_ms','command_adoption_ms')),'MISSING_STAYS_NULL')
    need(data['completed_coefficients']==844<1088==data['required_coefficients'] and data['executed_native_calls']==58 and data['executed_phases']==33 and data['certificates_checked']==3566 and data['failed_prefix_only'] is True,'INCOMPLETE_ORIGINAL_BUSINESS')
    need(data['actual_core_ns']==58507653>25000000 and data['max_owner_ns']==54175026>10290698 and data['actual_parent_ns']==315730592<=450000000,'ORIGINAL_COMPLETE_COST_GATES')
    for case in data['cases']:
        m,q,p=case['model'],case['query'],case['proof'];need(q['revision']==m['revision'] and p['upper']==case['upper'],'CURRENT_VERSION_AND_UPPER')
        row.demand.certificate(m,q,p)
        if case['family'] is not None:completed.family(m,q,case['family'],p)
        point=list(map(F,case['strict_point_exact']));a,b=row.demand.original(case['lower_model']);need(len(point)==case['lower_model']['problem']['columns'],'STRICT_POINT_DIMENSION')
        need(all(sum((v*x for v,x in zip(r,point)),F(0))<=bound for r,bound in zip(a,b)),'FULL_ORIGINAL_ROW_AND_BOX_STRICT_FEASIBILITY')
        exact=F(case['lower_query']['constant_exact'])+sum((F(v)*x for v,x in zip(case['lower_query']['q'],point)),F(0));L=F(case['lower']);U=F(case['upper']);need(L<=exact and F(case['gap_exact'])==U-L>F(1e-9)*max(F(1),abs(L)) and case['tight'] is False,'VALID_BUT_NOT_TIGHT')
    return True


class RealStop(unittest.TestCase):
    def test_two_actual_original_brackets_and_full_constraints(self):self.assertTrue(check(fixture()))

    def test_failure_units_are_velocity_and_roll_not_both_metres(self):
        data=fixture();self.assertEqual([(c['axis'],c['derivative'],c['unit'])for c in data['cases']],[(2,1,'m/s'),(4,0,'rad')]);self.assertEqual(PATH.stat().st_size,24556)

    def test_partial_native_count_and_missing_windows_cannot_be_qualified(self):
        for field in ('source_gate_pass','adoptable','full_offline_goal_pass','new_full_run_s','full_required_native_calls','publication_ms'):
            data=fixture();data[field]=True if field.endswith('pass')or field=='adoptable'else 0
            with self.assertRaises(ValueError,msg=field):check(data)

    def test_actual_q_version_weights_and_strict_point_tampering_fail(self):
        for kind in ('version','weight','point'):
            data=fixture();case=data['cases'][0]
            if kind=='version':case['query']['revision']+=1
            if kind=='weight':case['proof']['weights'][0]=-1.
            if kind=='point':case['strict_point_exact'][0]='100'
            with self.assertRaises(ValueError,msg=kind):check(data)

    def test_all_recorded_failed_prefix_costs_are_preserved(self):
        data=fixture();data['actual_core_ns']=0
        with self.assertRaises(ValueError):check(data)

    def test_cli_is_stopped_without_another_fixed_transaction(self):
        p=subprocess.run([sys.executable,str(Path(__file__).resolve().parent/'run_publication.py')],capture_output=True,timeout=3);self.assertNotEqual(p.returncode,0);self.assertIn(b'STOP:',p.stderr)

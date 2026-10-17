"""独立物理窗口后评价；只读独立实际数学重放，不向控制器返回结果。"""
import argparse,hashlib,json,math,unittest
from pathlib import Path

def sampled_window_accepted(capture,first,settled,end):
    if capture is None or any(not math.isfinite(v)or v<0 for v in [capture,first,settled,end]):return False
    return bool(end==capture+1. and capture+.020<=first<=capture+1.-.100 and first+.100<=settled<=end)

def evaluate(case,independent,preregistration):
    data=json.loads((case/'method_3_scene_0_contact_input.json').read_text());summary=json.loads((case/'method_3_scene_0_contact_summary.json').read_text());ind=json.loads(independent.read_text());pre=json.loads(preregistration.read_text())
    assert ind['pass_']and ind['mathematical_replay_pass']and pre['preregistered_before_implementation_and_execution']
    assert pre['contract']=='STATIC_POSTCAPTURE_PHYSICAL_CONTACT'and pre['frequency_formula']=='8/(1-.020-.100)'
    assert data['normal_frequency_radps']==pre['frequency_radps']==8./(1.-.020-.100)
    assert pre['window_relative_to_Tc_s']==[.020,1.-.100]and pre['fixed_end_relative_to_Tc_s']==data['continuation_s']==1.
    assert pre['required_continuous_dwell_s']==.100 and pre['preload_n']==data['force_bias_n']==.1
    assert not ind['original_window_inside']and not summary['sampled_contact_acceptance']and not ind['continuous_dwell_qualified']
    capture=summary['capture_Tc'];end=summary['end_time'];first=ind['first_contact'];settled=ind['settled_at'];inside=bool(first>=capture+.020 and first<=capture+1.-.100)
    sampled=sampled_window_accepted(capture,first,settled,end);exclusion=ind['continuous_dwell_exclusion'];excluded=exclusion['continuous_dwell_excluded']
    classification='NO_CONTACT'if first<0 else 'PHYSICAL_WINDOW_OUTSIDE'if not inside else 'CONTINUOUS_DWELL_EXCLUDED'if excluded else 'SAMPLED_DWELL_INSUFFICIENT'if not sampled else 'CONTINUOUS_DWELL_UNRESOLVED'
    return dict(contract=pre['contract'],frequency_radps=data['normal_frequency_radps'],preregistration_sha256=hashlib.sha256(preregistration.read_bytes()).hexdigest(),independent_actual_sha256=hashlib.sha256(independent.read_bytes()).hexdigest(),capture_Tc=capture,physical_first_window_s=[capture+.020,capture+1.-.100],fixed_end_s=end,first_contact=first,rebound=ind['rebound'],sampled_settled=ind['settled'],sampled_settled_at=settled,physical_window_inside=inside,sampled_physical_contract_accepted=sampled,continuous_dwell_exclusion=exclusion,continuous_dwell_qualified=False,physical_contract_qualified=False,classification=classification,legacy_window_accepted=False,landing_success=None,GOAL='ACTIVE')

class PhysicalContractReferenceTest(unittest.TestCase):
    def test_fixed_window_and_end_boundaries(self):
        tc=1014.55;lo=tc+.020;hi=tc+1.-.100;end=tc+1.
        self.assertTrue(sampled_window_accepted(tc,lo,lo+.1,end));self.assertTrue(sampled_window_accepted(tc,hi,end,end))
        for first in [tc,math.nextafter(lo,-math.inf),math.nextafter(hi,math.inf)]:self.assertFalse(sampled_window_accepted(tc,first,end,end))
        self.assertFalse(sampled_window_accepted(tc,lo,end,math.nextafter(end,math.inf)))
    def test_invalid_and_reversed_rejected(self):
        tc=1014.55;first=tc+.5;end=tc+1.
        self.assertFalse(sampled_window_accepted(None,first,end,end))
        for value in [-1.,math.nan,math.inf,-math.inf]:
            for index in range(4):
                values=[tc,first,end,end];values[index]=value;self.assertFalse(sampled_window_accepted(*values))
        self.assertFalse(sampled_window_accepted(tc,first,first-.01,end));self.assertFalse(sampled_window_accepted(tc,first,first+.099,end));self.assertFalse(sampled_window_accepted(tc,first,end+.01,end))

if __name__=='__main__':
    ap=argparse.ArgumentParser();ap.add_argument('--case',type=Path);ap.add_argument('--independent',type=Path);ap.add_argument('--preregistration',type=Path);ap.add_argument('--output',type=Path);a=ap.parse_args()
    if a.case:
        assert a.independent and a.preregistration and a.output and not a.output.exists();result=evaluate(a.case,a.independent,a.preregistration);a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))
    else:unittest.main(argv=['test_physical_contract_reference'])

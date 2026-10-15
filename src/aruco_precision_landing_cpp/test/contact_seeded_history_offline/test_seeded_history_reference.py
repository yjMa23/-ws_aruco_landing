"""Audit actual donor identity, shifted controls and re-rolled warm initial states."""
import argparse,importlib.util,json
from pathlib import Path
import numpy as np

def main():
    p=argparse.ArgumentParser();p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
    path=Path(__file__).resolve().parents[1]/'contact_approach_offline/test_contact_approach_reference.py'
    spec=importlib.util.spec_from_file_location('independent_roll',path);roll=importlib.util.module_from_spec(spec);spec.loader.exec_module(roll)
    maximum=0.;count=0
    for scene in range(5):
        rows={}
        for f in a.cases.glob(f'method_5_scene_{scene}_tick_*_attempt_0_request.json'):
            q=json.loads(f.read_text())['request'];rows[q['active_steps']]=(f,q)
        f,previous=rows[18];donor=json.loads(f.with_name(f.name.replace('_request','_witness')).read_text());assert donor['raw']==0 and donor['candidate'] is not None
        f,current=rows[17];actual=json.loads(f.with_name(f.name.replace('_request','_witness')).read_text());attempt=actual['attempts'][0]
        assert attempt['initialization_mode']=='FIXED_STEP_NOMINAL_RESIZED_SHIFTED_PRIMAL'
        assert current['request_sequence']==previous['request_sequence']+1 and current['fixed_terminal_time_s']==previous['fixed_terminal_time_s']
        assert abs(current['request_time_s']-previous['request_time_s']-.05)<1e-10
        assert current['previous_control']==donor['candidate']['u'][0] and current['physical33']==previous['physical33']
        expected=np.asarray(donor['candidate']['u'][1:]);assert expected.shape==(17,4);submitted=np.asarray(attempt['initial']['u']);assert np.array_equal(expected,submitted)
        x=np.asarray(current['x0']);prev=np.asarray(current['previous_control']);physics=np.asarray(current['physical33']);z=[]
        for control in expected:
            z.append(np.r_[x,prev]);x=roll.rk4(x,control,physics,.05);prev=control
        z.append(np.r_[x,prev]);error=float(np.max(np.abs(np.asarray(z)-np.asarray(attempt['initial']['z']))));assert error<1e-10;maximum=max(maximum,error)
        assert np.max(np.abs(np.asarray(attempt['initial']['pi'])))==0
        assert all(np.max(np.abs(row))==0 for row in attempt['initial']['lam']);count+=1
    a.output.write_text(json.dumps(dict(actual_donor_chains=count,max_reroll_error=maximum,donor_validated=True,actual_previous_exact=True,failed_primal_used=False,tested_solver_called=False,full_stage_achieved=False),indent=2)+'\n');print(dict(chains=count,max_reroll_error=maximum))

if __name__=='__main__':main()

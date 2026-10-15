"""Independently replay original CP requests and noncertifying seed mathematics."""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import numpy as np

def main():
    p=argparse.ArgumentParser();p.add_argument('--frozen',type=Path,required=True);p.add_argument('--build',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
    path=Path(__file__).resolve().parents[1]/'contact_variant_reservation_offline/test_variant_reservation_reference.py'
    spec=importlib.util.spec_from_file_location('independent_variant',path);variant=importlib.util.module_from_spec(spec);spec.loader.exec_module(variant)
    original_output=a.output;a.output=original_output.with_name(original_output.stem+'_outer.json');variant.replay(a)
    maximum=0.;count=0
    for file in sorted((a.build/'cases').glob('*_seed.json')):
        name=file.name.removesuffix('_seed.json');seed=json.loads(file.read_text());q=json.loads(file.with_name(name+'_request.json').read_text())['request']
        fields=name.split('_');source=json.loads((a.frozen/f'common_scene_{fields[3]}_tick_{fields[5]}.json').read_text());assert seed['enabled'] and q['variant']==1
        n=q['active_steps'];tau=n*.05;h=.01;allowance=math.ceil(tau/h)*1e-10;ball=np.asarray(seed['uav']);u=np.asarray(seed['uav_motion']);d=np.asarray(seed['deck_motion']);physics=np.asarray(q['physical33'])
        theta=min(math.pi,ball[2]+seed['rate_error']*tau+allowance)
        acceleration=(seed['thrust_error']+(30+seed['thrust_error'])*min(2,theta))/physics[0]
        ep=ball[0]+ball[1]*tau+.5*acceleration*tau*tau+allowance*(1+tau)
        expected_path=np.zeros((20,39));expected_terminal=np.zeros(42)
        for foot in range(4):
            arm=np.linalg.norm(physics[17+3*foot:20+3*foot]-physics[8:11]);rho=0.;displacement=0.
            for row in source['points']:
                row=np.asarray(row)
                if row[0]<q['request_time_s'] or row[0]>q['fixed_terminal_time_s']:continue
                radius=np.linalg.norm(np.asarray(q['x0'][:3])-row[2:5])+arm+u[0]*tau
                rho=max(rho,radius);displacement=max(displacement,ep+row[15]+2*math.sin(theta/2)*arm+2*math.sin(row[17]/2)*radius)
            speed=u[0]+d[0]+u[2]*arm
            curvature=(d[3]+d[2]**2)*(rho+speed*h/2)+2*d[2]*speed+u[1]+d[1]+(u[3]+u[2]**2)*arm
            expected_path[:n,5*foot]=(displacement+curvature*h*h/8)/.2+1e-7
            expected_terminal[5*foot]=displacement/.2+1e-7;expected_terminal[20+foot]=displacement/.01+1e-7
        maximum=max(maximum,variant.close(expected_path,seed['path'],1e-12),variant.close(expected_terminal,seed['terminal'],1e-12))
        result=json.loads(file.with_name(name+'_result.json').read_text());first=result['attempts'][0];assert first['initialization_mode']=='FIXED_STEP_NOMINAL_RESET_COLD'
        actual=first['constraint_lower_bounds'];maximum=max(maximum,variant.close(actual['path'],expected_path[:n],1e-12),variant.close(actual['terminal'],expected_terminal,1e-12));count+=1
    assert count in (5,100)
    base=json.loads(a.output.read_text());base.update(seed_count=count,max_seed_error=maximum,noncertifying_seed=True,tested_solver_called=False)
    original_output.write_text(json.dumps(base,indent=2)+'\n');print(dict(seed_count=count,max_seed_error=maximum,physical_bound=base['actual_bound']))

if __name__=='__main__':main()

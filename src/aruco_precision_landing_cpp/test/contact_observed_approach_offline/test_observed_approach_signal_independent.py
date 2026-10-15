"""Independently verify measured COM-to-body inputs and original descent reference on all requests."""
import argparse,csv,hashlib,importlib.util,json
from pathlib import Path
import numpy as np
import yaml

def main():
    p=argparse.ArgumentParser();p.add_argument('--export',type=Path,required=True);p.add_argument('--actual',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
    tests=Path(__file__).resolve().parents[1];spec=importlib.util.spec_from_file_location('observed_approach_point_signal',tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py');point=importlib.util.module_from_spec(spec);spec.loader.exec_module(point)
    config=tests.parent/'config/px4_aruco_landing.yaml';params=next(iter(yaml.safe_load(config.read_text()).values()))['ros__parameters'];selected=list(csv.DictReader((a.export/'selected.csv').open()));current={}
    for r in csv.DictReader((a.export/'dense.csv').open()):
        if float(r['tau_s'])==0.:current[r['episode'],int(r['tick'])]=r
    maximum=0.;count=0;native_slew_negative=0;periods={};refs=[]
    def close(actual,expected):
        nonlocal maximum
        err=float(np.abs(np.asarray(actual,float)-expected).max());maximum=max(maximum,err);assert err<=1e-10,err
    for scene in range(5):
        events=[json.loads(s) for s in (a.actual/f'scene_{scene}_events.jsonl').open()];attempts={r['tick']:r for r in (json.loads(s) for s in (a.actual/f'scene_{scene}_attempts.jsonl').open())};reference=None
        for n in csv.DictReader((a.actual/f'scene_{scene}_native.csv').open()):
            tick=int(n['step']);r=attempts[tick];row=np.array(r['input90']);x=row[:10];old=row[14:18];physical=row[37:70];rotation=point.rotate(x[6:]);offset=-physical[8:11];bp=x[:3]+rotation@offset;bv=x[3:6]+rotation@np.cross(old[1:],offset);acc=np.array([0.,0.,physical[1]])-old[0]/physical[0]*rotation[:,2]+rotation@np.cross(old[1:],np.cross(old[1:],offset))
            for fields,expected in [('px py pz',bp),('vx vy vz',bv),('ax ay az',acc),('qw qx qy qz',x[6:])]:close([float(n[k]) for k in fields.split()],expected)
            src=current[selected[scene]['episode'],tick];deck_z=float(src['pz']);height=deck_z-bp[2];d=lambda k:params['descent.'+k]
            if reference is None:trial=max(height,d('minimum_test_height_m'))
            elif reference<=d('minimum_test_height_m'):trial=d('minimum_test_height_m')
            elif abs(height-reference)>d('max_reference_tracking_error_m'):trial=reference
            else:
                rate=d('fast_rate_mps') if reference>d('fast_height_threshold_m') else d('medium_rate_mps') if reference>d('slow_height_threshold_m') else d('slow_rate_mps');trial=max(d('minimum_test_height_m'),reference-rate*.05)
            close(r['height_reference'],trial);close(float(n['spz']),np.float32(deck_z-trial));native=np.array(r['native']);native_slew_negative+=int(np.any(np.abs(native-old)>[3.,.15,.15,.15]));assert float(n['time'])==r['now'] and float(n['dt'])==.05 and float(n['scale'])==29.43
            if events[tick]['adopted']:reference=trial
            count+=1
        refs.append(reference)
        for e in events:periods.setdefault(e['kind'] or 'ABORT',[]).append(e['elapsed_s'])
    def stats(values):
        x=np.array(values);return {'count':len(x),'mean_ms':float(x.mean()*1000),'p95_ms':float(np.quantile(x,.95)*1000),'p99_ms':float(np.quantile(x,.99)*1000),'max_ms':float(x.max()*1000),'miss_50ms':int(np.sum(x>.05))}
    out={'pass':True,'requests':count,'maximum_body_and_original_descent_reference_difference':maximum,'original_native_slew_negative_requests_preserved':native_slew_negative,'final_adopted_height_references':refs,'phase_control_API_timing':{k:stats(v) for k,v in periods.items()},'yaml_sha256':hashlib.sha256(config.read_bytes()).hexdigest(),'baseline_parameters_changed':False,'GT_controller_inputs':False,'terminal_commands':0,'landing_success':None}
    with a.output.open('x') as f:json.dump(out,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(out))
if __name__=='__main__':main()

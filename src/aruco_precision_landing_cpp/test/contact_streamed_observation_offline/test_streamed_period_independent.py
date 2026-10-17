"""Independently verify current-state opportunities and all new processing timing samples."""
import argparse,csv,hashlib,importlib.util,json,math
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--actual',type=Path,required=True);p.add_argument('--export',type=Path,required=True);p.add_argument('--scene',type=int,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
root=Path(__file__).resolve().parents[1]
spec=importlib.util.spec_from_file_location('period_original_point_math',root/'contact_uncertainty_offline/test_contact_uncertainty_reference.py');point=importlib.util.module_from_spec(spec);spec.loader.exec_module(point)
episode=list(csv.DictReader((a.export/'selected.csv').open()))[a.scene]['episode']
packets={int(r['tick']):r for r in csv.DictReader((a.export/'packets.csv').open())if r['episode']==episode}
coarse={}
for r in csv.DictReader((a.export/'coarse.csv').open()):
    if r['episode']==episode and r['valid']=='1':coarse.setdefault(int(r['tick']),[]).append(r)
radii=[float(r['position_m'])for r in csv.DictReader((a.export/'bounds.csv').open())][1:]
events=[json.loads(s)for s in(a.actual/f'scene_{a.scene}_events.jsonl').open()]
opportunities=[json.loads(s)for s in(a.actual/f'scene_{a.scene}_opportunities.jsonl').open()]
timing=list(csv.DictReader((a.actual/f'scene_{a.scene}_stream_timing.csv').open()))
metrics=json.loads((a.actual/f'scene_{a.scene}_metrics.json').read_text());parameters=metrics['physical33']
assert len(events)==len(opportunities)==len(timing)==600
accepted=endpoints=empty=width_negative=0;reasons={};values={k:[]for k in ['estimator_s','packet_s','decision_s','through_events_and_plant_s']}
for tick,(event,op,t)in enumerate(zip(events,opportunities,timing)):
    now=1000.+tick*.05;assert op['tick']==event['tick']==int(t['tick'])==tick
    assert op['now']==event['now']==float(t['now'])==now
    assert np.array_equal(op['actual_x'],event['x'])
    assert np.array_equal(op['actual_previous'],event['old']if event['adopted']else event['u'])
    expected_all=[now+(j+1)*.05 for j in range(20)];assert op['all_source']==expected_all
    assert op['radii']==radii and op['necessary_gap_widths']==[.010-2.*r for r in radii]
    width_negative+=sum(w<0 for w in op['necessary_gap_widths'])
    qualified=packets[tick]['accepted']=='1'
    if not qualified:assert not op['eligible'] and op['status']!=0
    else:
        mean=coarse[tick][0];q=np.array([float(mean[k])for k in ['qw','qx','qy','qz']]);omega=np.array([float(mean[k])for k in ['wx','wy','wz']]);d=np.r_[[float(mean[k])for k in ['px','py','pz','vx','vy','vz']],q,point.rotate(q).T@omega,np.zeros(6)]
        row=np.r_[op['actual_x'],op['actual_previous'],op['actual_previous'],d,parameters,np.zeros(20)]
        path,_,_=point.nominal(row)
        if op['status']==0:
            assert path.min()>=-2e-12
            times=[now+float(r['tau_s'])for r in coarse[tick][1:]]
            expected=[time for time in times if time>now and time-now<=1.]
            assert op['eligible']==expected
            accepted+=1;endpoints+=len(expected)
        else:
            assert path.min()<2e-12 and op['eligible']==[]
            assert op['reason']=='invalid current opportunity input: initial fixed state/control violates frozen hard path geometry/bounds'
    empty+=not bool(op['eligible']);reasons[op['reason']]=reasons.get(op['reason'],0)+1
    for k in values:
        v=float(t[k]);assert math.isfinite(v)and 0<=v<=.05;values[k].append(v)
    assert float(t['decision_s'])==event['elapsed_s']
    assert float(t['estimator_s'])+float(t['packet_s'])<=float(t['decision_s'])<=float(t['through_events_and_plant_s'])
    assert int(t['advanced'])==int(event['advance'])==1
def stats(v):
    return dict(count=len(v),mean_ms=1000*float(np.mean(v)),P95_ms=1000*float(np.percentile(v,95)),P99_ms=1000*float(np.percentile(v,99)),max_ms=1000*max(v),deadline_ms=50,misses=sum(x>.05 for x in v))
result=dict(pass_=True,scene=a.scene,actual_periods=600,eligible_source_frames=accepted,eligible_endpoints=endpoints,empty_eligible_sets=empty,negative_necessary_gap_widths=width_negative,reasons=reasons,timing={k:stats(v)for k,v in values.items()},samples_sha256=hashlib.sha256((a.actual/f'scene_{a.scene}_stream_timing.csv').read_bytes()).hexdigest(),original_bounds_unchanged=True,statistical_or_controller_unseen_test=False,pixel_sensor_generation_and_loading_included=False,window_owner_or_NMPC_activated=False,landing_success=None)
with a.output.open('x')as f:json.dump(result,f,indent=2);f.write('\n')
print(json.dumps(result))

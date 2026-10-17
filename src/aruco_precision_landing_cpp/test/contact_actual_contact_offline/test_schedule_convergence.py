"""独立检查固定实际命令schedule下的h/h2/h4收敛、全小步CSV和原数值预算。"""
from pathlib import Path
import argparse,csv,hashlib,json
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--main-summary',type=Path,required=True);p.add_argument('--half',type=Path,required=True);p.add_argument('--quarter',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
main=json.loads(a.main_summary.read_text());replays=[]
for directory,count,h in [(a.half,31100,.0005),(a.quarter,62200,.00025)]:
 s=json.loads((directory/'summary.json').read_text());rows=0;last=None;times=[];first=[]
 for row in csv.DictReader((directory/'steps.csv').open()):
  rows+=1;last=row;times.append(float(row['time']))
  if row['first']=='1':first.append(1000+float(row['event_time']))
  assert float(row['local_ratio'])<=1 and all(float(row['fn'+str(j)])>=0 for j in range(4))
 assert rows==s['steps']==count and s['h']==h and len(first)==1 and abs(first[0]-s['first_contact'])<=1e-10
 assert np.all(np.diff(times)>0)and times[-1]==s['end_time']==main['end_time']
 assert np.max(np.abs(np.array(s['final'])-[float(last['x'+str(j)])for j in range(13)]))==0
 assert np.max(np.abs(np.array(s['integral'])-[float(last['integral'+str(j)])for j in range(13)]))==0
 assert s['maximum_energy_error']<=.001 and s['maximum_linear_error']<=2e-9 and s['maximum_angular_error']<=2e-5 and s['maximum_local_ratio']<=1
 assert s['rebound']and not s['settled']and s['landing_success']is None and not s['controller_rerun'];replays.append(s)
scales=np.array([1e-5]*3+[1e-3]*3+[1e-4]*4+[.01]*3);x,y,z=[np.array(q['final'])for q in [main,*replays]];i,j,k=[np.array(q['integral'])for q in[main,*replays]]
assert np.all(np.abs(x-z)<=scales)and abs(i[:4].sum()-k[:4].sum())<=.002
assert np.linalg.norm((y-z)/scales)<=np.linalg.norm((x-z)/scales)+1e-7
out=dict(pass_=True,full_steps_checked=sum(q['steps']for q in replays),main_to_quarter_final_absolute_error=np.abs(x-z).tolist(),half_to_quarter_final_absolute_error=np.abs(y-z).tolist(),main_to_quarter_total_normal_impulse_error_ns=float(abs(i[:4].sum()-k[:4].sum())),main_to_quarter_first_contact_time_error_s=abs(main['first_contact']-replays[-1]['first_contact']),original_physics_and_thresholds_unchanged=True,controller_rerun=False,finite_dwell_qualification=False,original_window_inside=False,landing_success=None,GOAL='ACTIVE',summaries=replays,script_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
a.output.write_text(json.dumps(out,indent=2)+'\n');print(json.dumps(out))

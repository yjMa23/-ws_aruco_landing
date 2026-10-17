"""Replay stagewise necessary bounds in 70-digit Decimal and enumerate small LP vertices."""
from pathlib import Path
from decimal import localcontext
from fractions import Fraction as F
import argparse,importlib.util,json,hashlib
ROOT=Path(__file__).resolve().parents[4];T=ROOT/'src/aruco_precision_landing_cpp/test/contact_vertical_reachability_offline/test_vertical_reference.py';spec=importlib.util.spec_from_file_location('vertical',T);v=importlib.util.module_from_spec(spec);spec.loader.exec_module(v)
p=argparse.ArgumentParser();p.add_argument('--frozen',type=Path,required=True);p.add_argument('--bounds',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists();checked=0
# Include initial velocity as its own box variable, followed by unequal acceleration capacities.
for n in (1,2):
 h=F(n,20);reward=[h]+[h-F(2*k+f,40) for k in range(n) for f in (0,1,1,2)]
 caps=[F(1,100)]+[F((i+2)%5+1,200) for i in range(4*n)]
 for budget in [F(0),F(1,101),sum(caps)/3,sum(caps)*F(7,9),sum(caps)+1]:
  assert v.greedy(caps,reward,budget)==v.vertex_max(caps,reward,budget);checked+=1
frozen=a.frozen;rows=[]
with localcontext() as ctx:
 ctx.prec=70
 for line in a.bounds.open():
  observed=json.loads(line);assert observed['valid'];stem=observed['stem'];request=frozen/(stem+'_request.json');q=json.load(open(request))['request']
  if not observed['applicable']:continue
  required,velocity,reachable,separation=v.reference(q,observed['initial_ball'],observed['terminal_ball'],observed['previous_thrust_error'],observed['previous_rate_error'])
  assert v.D(observed['required'])<=required,(stem,'required')
  assert v.D(observed['terminal_velocity'])>=velocity,(stem,'terminal velocity')
  if observed['reachable'] is not None:
   assert v.D(observed['reachable'])>=reachable,(stem,'reachable',observed['reachable'],str(reachable))
   assert v.D(observed['separation'])<=separation,(stem,'separation')
  rows.append(dict(stem=stem,request_sha256=hashlib.sha256(request.read_bytes()).hexdigest(),reference_separation=str(separation),actual_separation=observed['separation'],excluded=not observed['not_excluded']))
assert sum(1 for _ in a.bounds.open())==121
excluded=[x['stem'] for x in rows if x['excluded']];assert set(excluded)=={'method_7_scene_3_tick_277_attempt_1','method_7_scene_3_tick_278_attempt_0'}
result=dict(pass_=True,actual_rows=121,applicable_rows=len(rows),decimal_digits=70,unequal_capacity_with_initial_velocity_vertex_cases=checked,old_vertex_cases=v.self_check(),excluded=excluded,rows=rows,tested_solver_called=False,formal_real_safety_probability=False)
a.output.write_text(json.dumps(result,indent=2)+'\n');print({k:x for k,x in result.items() if k!='rows'})

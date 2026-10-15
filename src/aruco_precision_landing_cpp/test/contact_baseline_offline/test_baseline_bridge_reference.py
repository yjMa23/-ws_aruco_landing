"""Independent point kinematics, native float API and complete actual-control replay."""
import argparse,csv,hashlib,importlib.util,json,math
from pathlib import Path
import numpy as np
import yaml

def vec(d,names):return np.array([float(d[k]) for k in names.split()])
def rotation(q):
 w,x,y,z=q
 return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
 [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def qm(q,r):return np.r_[q[0]*r[0]-q[1:]@r[1:],q[0]*r[1:]+r[0]*q[1:]+np.cross(q[1:],r[1:])]
def step(x,u,h):
 def f(x):return np.r_[x[3:6],[0,0,9.81]-u[0]/1.5*rotation(x[6:])[:,2],.5*qm(x[6:],np.r_[0,u[1:]])]
 k1=f(x);k2=f(x+h*k1/2);k3=f(x+h*k2/2);k4=f(x+h*k3)
 y=x+h*(k1+2*k2+2*k3+k4)/6;y[6:]/=np.linalg.norm(y[6:]);return y
def rows(path):
 out={}
 for d in csv.DictReader(path.open()):out.setdefault(d['group'],[]).append(d)
 return out
def stats(x):
 a=np.asarray(x);return {'count':len(x),'mean':float(a.mean()),'p95':float(np.quantile(a,.95)),'p99':float(np.quantile(a,.99)),'max':float(a.max())}

def main():
 p=argparse.ArgumentParser();p.add_argument('--build',type=Path,required=True);p.add_argument('--native-reference',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
 spec=importlib.util.spec_from_file_location('native_float_reference',a.native_reference);native=importlib.util.module_from_spec(spec);spec.loader.exec_module(native)
 config=json.loads((a.build/'baseline_headers/frozen_source_profiles.json').read_text())
 source=next(iter(yaml.safe_load((a.native_reference.parents[2]/'config/px4_aruco_landing.yaml').read_text()).values()))['ros__parameters']
 assert all(v==source[k] for k,v in config['source_parameters'].items())
 assert config['historical_pirmpc_velocity_ff_gain']==.25 and not config['runtime_parameter_snapshot']
 params=json.loads((a.build/'native/native_headers/native_default_parameters.json').read_text())['parameters']
 cases=a.build/'bridge_cases';controls=rows(cases/'controls.csv');plant=rows(cases/'plant.csv');points=rows(cases/'points.csv');bridge=rows(cases/'bridge.csv');margins=rows(cases/'margins.csv')
 assert len(controls)==15 and controls.keys()==plant.keys()==points.keys()==bridge.keys()==margins.keys()
 errors=[];point_max=0.;native_max=0.;plant_max=0.;point_count=0;plant_count=0;native_count=0;all_times=[];all_solver_times=[];violations=0;terminal_rejects=0;episodes=[]
 for group,commands in controls.items():
  assert len(commands)==40 and len(plant[group])==401 and len(points[group])==40 and len(bridge[group])==40 and len(margins[group])==400
  profile=int(group[7]);scene=int(group[-1]);x=vec(plant[group][0],'px py pz vx vy vz qw qx qy qz');integral=np.zeros(3,dtype=np.float32)
  for k,d in enumerate(commands):
   assert int(d['step'])==k
   pt=points[group][k];q=vec(pt,'qw qx qy qz');R=rotation(q);w=vec(pt,'pwx pwy pwz');r=-np.array([.02,-.01,.03])
   expected=[vec(pt,'gpx gpy gpz')+R@r,vec(pt,'gvx gvy gvz')+R@np.cross(w,r),vec(pt,'gax gay gaz')+R@np.cross(w,np.cross(w,r))]
   actual=[vec(pt,'px py pz'),vec(pt,'vx vy vz'),vec(pt,'ax ay az')]
   e=max(float(np.max(np.abs(s-t))) for s,t in zip(expected,actual));point_max=max(point_max,e);point_count+=1
   if e>1e-12:errors.append([group,k,'point',e])
   for s,t in zip(actual,[vec(d,'px py pz'),vec(d,'vx vy vz'),vec(d,'ax ay az')]):assert np.max(np.abs(s-t))<1e-12
   assert np.max(np.abs(x-vec(pt,'gpx gpy gpz gvx gvy gvz qw qx qy qz')))<1e-10
   expected_native=native.controller(d,integral,params)
   actual_native=[native.vec(d,'ovx ovy ovz'),native.vec(d,'oax oay oaz'),native.vec(d,'tx ty tz'),native.vec(d,'dqw dqx dqy dqz'),native.vec(d,'wx wy wz'),float(d['T']),np.float32(d['body_tz'])]
   if np.dot(expected_native[3],actual_native[3])<0:actual_native[3]=-actual_native[3]
   for j,(s,t) in enumerate(zip(expected_native,actual_native)):
    s=np.asarray(s,dtype=float);t=np.asarray(t,dtype=float)
    assert np.array_equal(np.isnan(s),np.isnan(t));finite=np.isfinite(s)
    e=float(np.max(np.abs(s[finite]-t[finite]))) if np.any(finite) else 0.;native_max=max(native_max,e)
    if e>5e-5:errors.append([group,k,'native',j,e])
   native_count+=1
   b=bridge[group][k];terminal=20<=k<30;assert int(b['terminal'])==terminal
   if profile>0:
    assert int(b['called'])==int(b['success'])==int(not terminal)
    assert int(b['used_rule'])==terminal
    if k==30:assert int(b['warm'])==0
    if terminal:assert math.isnan(float(d['sax'])) and math.isnan(float(d['say']))
    t=k*.05;deckp=np.array([0.,0.]);deckv=deckp.copy()
    if scene==1:deckv=np.array([.15,-.05]);deckp=deckv*t
    if scene==4:deckv=np.array([.1,-.03]);deckp=deckv*t
    expected_current=np.r_[deckp-actual[0][:2],deckv-actual[1][:2]]
    assert np.max(np.abs(expected_current-vec(b,'ex ey evx evy')))<1e-12
   else:assert int(b['called'])==0 and math.isnan(float(d['sax'])) and math.isnan(float(d['say']))
   assert math.isnan(float(d['saz'])) and math.isnan(float(d['yawspeed']))
   all_times.append(float(b['total_s']))
   if int(b['called']):all_solver_times.append(float(b['bridge_s']))
   u=np.r_[float(d['T']),vec(d,'wx wy wz')]
   for j in range(10):
    x=step(x,u,.005);saved=vec(plant[group][k*10+j+1],'px py pz vx vy vz qw qx qy qz')
    e=float(np.max(np.abs(x-saved)));plant_max=max(plant_max,e);plant_count+=1
    if e>1e-10:errors.append([group,k,j,'plant',e])
  pm=np.array([[float(d['p'+str(i)]) for i in range(39)] for d in margins[group]])
  tm=np.array([[float(d['t'+str(i)]) for i in range(42)] for d in margins[group]])
  violations+=int(np.sum(np.min(pm,axis=1)<-1e-8));terminal_rejects+=int(np.sum(np.min(tm,axis=1)<-1e-8))
  episodes.append({'group':group,'profile':profile,'scene':scene,'intervals':40,'small_steps':400,'min_path':float(pm.min()),'min_terminal':float(tm.min()),'path_violating_samples':int(np.sum(np.min(pm,axis=1)<-1e-8)),'terminal_rejecting_samples':int(np.sum(np.min(tm,axis=1)<-1e-8)),'final_com_state':x.tolist(),'landing_success':None,'actual_touchdown':None})
 assert point_count==native_count==600 and plant_count==6000
 assert json.loads((cases/'failures.json').read_text())=={'rejected_inputs':27,'plant_advances':0}
 metrics=list(csv.DictReader((cases/'metrics.csv').open()));assert len(metrics)==15
 for m in metrics:assert int(m['intervals'])==40 and int(m['small_steps'])==400 and float(m['max_zoh_error'])<=1e-10
 result={'pass':not errors,'scope':'FROZEN_SOURCE_HORIZONTAL_WIRING_AND_NATIVE_IDEAL_POINT_FEEDBACK_ONLY','episodes':episodes,'point_records':point_count,'max_point_error':point_max,'native_records':native_count,'max_native_float_error':native_max,'independent_plant_steps':plant_count,'max_plant_error':plant_max,'original_path_violating_samples':violations,'terminal_rejecting_samples':terminal_rejects,'complete_bridge_plus_native_s':stats(all_times),'complete_bridge_plus_native_50ms_misses':sum(t>.05 for t in all_times),'bridge_with_mpc_s':stats(all_solver_times),'errors':errors,'native_reference_sha256':hashlib.sha256(a.native_reference.read_bytes()).hexdigest(),'original_native_double_gate_preserved':True,'full_frozen_task_comparison':False,'runtime':False,'formal':False,'real_H_s':0,'goal_achieved':False}
 with a.output.open('x') as f:json.dump(result,f,indent=2);f.write('\n')
 print(json.dumps({k:v for k,v in result.items() if k not in ['episodes','errors']}));print('errors',errors[:8]);raise SystemExit(bool(errors))

if __name__=='__main__':main()

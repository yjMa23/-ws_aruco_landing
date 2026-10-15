"""Independent double PID/quaternion reference and actual ideal-plant replay."""
import argparse, csv, json, math
from pathlib import Path
import numpy as np

p = argparse.ArgumentParser(); p.add_argument('--cases', type=Path, required=True); p.add_argument('--output', type=Path, required=True); a=p.parse_args()
assert not a.output.exists()
values=json.loads((a.cases.parent/'native_headers/native_default_parameters.json').read_text())['parameters']
def par(n): return float(values[n]['default'])
g=float(np.float32(9.80665)); hover=par('MPC_THR_HOVER'); gainp=np.array([par('MPC_XY_P')]*2+[par('MPC_Z_P')]); kv=np.array([par('MPC_XY_VEL_P_ACC')]*2+[par('MPC_Z_VEL_P_ACC')]); ki=np.array([par('MPC_XY_VEL_I_ACC')]*2+[par('MPC_Z_VEL_I_ACC')]); kd=np.array([par('MPC_XY_VEL_D_ACC')]*2+[par('MPC_Z_VEL_D_ACC')]); limits=np.radians([par('MC_ROLLRATE_MAX'),par('MC_PITCHRATE_MAX'),par('MC_YAWRATE_MAX')]); yw=par('MC_YAW_WEIGHT'); attgain=np.array([par('MC_ROLL_P'),par('MC_PITCH_P'),par('MC_YAW_P')/yw]); budget=5e-5

def vec(d,names):return np.array([float(d[n]) for n in names.split()])
def unit(v):return v/np.linalg.norm(v)
def qm(q,r):return np.r_[q[0]*r[0]-q[1:]@r[1:], q[0]*r[1:]+r[0]*q[1:]+np.cross(q[1:],r[1:])]
def qi(q):return q*np.array([1,-1,-1,-1])/np.dot(q,q)
def canonical(q):return -q if next((v for v in q if abs(v)>1e-12),1)<0 else q
def R(q):
 w,x,y,z=unit(q)
 return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],[2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def from_R(r):
 t=np.trace(r)
 if t>0:
  s=2*math.sqrt(1+t);return unit(np.array([s/4,(r[2,1]-r[1,2])/s,(r[0,2]-r[2,0])/s,(r[1,0]-r[0,1])/s]))
 i=int(np.argmax(np.diag(r)));j=(i+1)%3;k=(j+1)%3;s=2*math.sqrt(1+r[i,i]-r[j,j]-r[k,k]);q=np.zeros(4);q[0]=(r[k,j]-r[j,k])/s;q[i+1]=s/4;q[j+1]=(r[j,i]+r[i,j])/s;q[k+1]=(r[k,i]+r[i,k])/s;return unit(q)
def constrain_xy(v0,v1,maxv):
 if not np.isfinite(v0).all() or not np.isfinite(v1).all():return np.full(2,np.nan)
 if np.linalg.norm(v0+v1)<=maxv:return v0+v1
 if np.linalg.norm(v0)>=maxv:return unit(v0)*maxv
 if np.linalg.norm(v1-v0)<.001:return unit(v0)*maxv
 if np.linalg.norm(v0)<.001:return unit(v1)*maxv
 u=unit(v1);m=u@v0;return v0+u*(-m+math.sqrt(m*m-v0@v0+maxv*maxv))
def add_nan(x,y):return np.where(np.isnan(x),y,np.where(np.isnan(y),x,x+y))
def controller(d,I):
 position=vec(d,'px py pz');velocity=vec(d,'vx vy vz');accmeasured=vec(d,'ax ay az');q=unit(vec(d,'qw qx qy qz'));sp=vec(d,'spx spy spz');vsp=vec(d,'svx svy svz');asp=vec(d,'sax say saz')
 vpos=(sp-position)*gainp;vsp=add_nan(vsp,vpos);vpos=np.nan_to_num(vpos);vsp[:2]=constrain_xy(vpos[:2],(vsp-vpos)[:2],par('MPC_XY_VEL_MAX'));vsp[2]=np.clip(vsp[2],-par('MPC_Z_VEL_MAX_UP'),par('MPC_Z_VEL_MAX_DN'))
 I[2]=np.clip(I[2],-g,g);error=vsp-velocity;asp=add_nan(asp,error*kv+I-accmeasured*kd)
 b=unit(np.array([-asp[0],-asp[1],g]));tilt=min(math.acos(np.clip(b[2],-1,1)),math.radians(par('MPC_TILTMAX_AIR')));reject=b-np.array([0,0,b[2]])
 if reject@reject < np.finfo(np.float32).eps:reject[0]=1
 b=math.cos(tilt)*np.array([0,0,1])+math.sin(tilt)*unit(reject)
 thrust_z=asp[2]*hover/g-hover;collective=min(thrust_z/b[2],-par('MPC_THR_MIN'));thrust=b*collective
 if (thrust[2]>=-par('MPC_THR_MIN') and error[2]>=0) or (thrust[2]<=-par('MPC_THR_MAX') and error[2]<=0):error[2]=0
 normxy=np.linalg.norm(thrust[:2]);alloc=min(normxy,par('MPC_THR_XY_MARG'));thrust[2]=max(thrust[2],-math.sqrt(par('MPC_THR_MAX')**2-alloc**2));maxxy=math.sqrt(max(0,par('MPC_THR_MAX')**2-thrust[2]**2))
 if normxy>maxxy:thrust[:2]*=maxxy/normxy
 produced=thrust[:2]*g/hover
 if asp[:2]@asp[:2] > produced@produced:error[:2]-=2/kv[0]*(asp[:2]-produced)
 I+=np.nan_to_num(error)*ki*float(d['dt'])
 yaw=float(d['yaw']);yawspeed=float(d['yawspeed']);rotation=R(q)
 if math.isnan(yaw):yaw=math.atan2(rotation[1,0],rotation[0,0])
 if math.isnan(yawspeed):yawspeed=0
 bz=unit(-thrust);bx=unit(np.cross(np.array([-math.sin(yaw),math.cos(yaw),0]),bz));by=np.cross(bz,bx);qd=from_R(np.column_stack([bx,by,bz]));ez=rotation[:,2];ezd=R(qd)[:,2];red=unit(np.r_[1+ez@ezd,np.cross(ez,ezd)])
 if abs(red[1])>1-1e-5 or abs(red[2])>1-1e-5:red=qd
 else:red=qm(red,q)
 mix=canonical(qm(qi(red),qd));desired=qm(red,np.array([math.cos(yw*math.acos(np.clip(mix[0],-1,1))),0,0,math.sin(yw*math.asin(np.clip(mix[3],-1,1)))]));errorq=canonical(qm(qi(q),desired));rates=np.clip(2*errorq[1:]*attgain+rotation.T[:,2]*yawspeed,-limits,limits)
 T=np.linalg.norm(thrust)*float(d['scale'])
 return vsp,asp,thrust,qd,rates,T

errors=[]; maximum=0.; records=0; files=[]
for path in sorted(a.cases.glob('*.csv')):
 if path.name in ['plant.csv','episodes_metrics.csv']:continue
 groups={};filemax=0.;n=0
 for d in csv.DictReader(path.open()):
  I=groups.setdefault(d['group'],np.zeros(3));expected=controller(d,I);actual=[vec(d,'ovx ovy ovz'),vec(d,'oax oay oaz'),vec(d,'tx ty tz'),vec(d,'dqw dqx dqy dqz'),vec(d,'wx wy wz'),float(d['T'])]
  if np.dot(expected[3],actual[3])<0:actual[3]*=-1
  for j,(x,y) in enumerate(zip(expected,actual)):
   x=np.asarray(x);y=np.asarray(y)
   if not np.array_equal(np.isnan(x),np.isnan(y)):errors.append((path.name,d['group'],d['step'],'mask',j));continue
   finite=np.isfinite(x);error=float(np.max(np.abs(x[finite]-y[finite]))) if np.any(finite) else 0
   filemax=max(filemax,error)
   if error>budget:errors.append((path.name,d['group'],d['step'],j,error))
  if abs(float(d['body_tz'])+float(d['T'])/float(d['scale']))>1e-7:errors.append((path.name,'physical sign'))
  n+=1
 files.append({'file':path.name,'rows':n,'max_error':filemax});records+=n;maximum=max(maximum,filemax)

# Actual outputs alone drive independent continuous RK4; no desired attitude substitution.
def derivative(x,u):
 q=x[6:];return np.r_[x[3:6], np.array([0,0,9.81])-u[0]/1.5*(R(q)@np.array([0,0,1])), .5*qm(q,np.r_[0,u[1:]])]
def step(x,u,h):
 # Match the frozen plant: use the unnormalised intermediate quaternion in thrust rotation.
 def f(x):
  q=x[6:];w,v=q[0],q[1:];rq=np.eye(3)+2*w*np.array([[0,-v[2],v[1]],[v[2],0,-v[0]],[-v[1],v[0],0]])+2*(np.outer(v,v)-(v@v)*np.eye(3))
  return np.r_[x[3:6], np.array([0,0,9.81])-u[0]/1.5*rq[:,2], .5*qm(q,np.r_[0,u[1:]])]
 k1=f(x);k2=f(x+h*k1/2);k3=f(x+h*k2/2);k4=f(x+h*k3);y=x+h*(k1+2*k2+2*k3+k4)/6;y[6:]=unit(y[6:]);return y
plant={}
for d in csv.DictReader((a.cases/'plant.csv').open()):plant.setdefault(d['group'],[]).append(d)
commands={}
for d in csv.DictReader((a.cases/'episodes.csv').open()):commands.setdefault(d['group'],[]).append(d)
plant_max=0.;count=0
for group,rows in plant.items():
 assert len(rows)==401 and len(commands[group])==40
 x=vec(rows[0],'px py pz vx vy vz qw qx qy qz')
 for k,d in enumerate(commands[group]):
  assert np.max(np.abs(x-vec(d,'px py pz vx vy vz qw qx qy qz')))<1e-10
  u=np.r_[float(d['T']),vec(d,'wx wy wz')]
  assert 0<=u[0]<=30 and np.max(np.abs(u[1:]))<=1.5
  for j in range(10):
   x=step(x,u,.005);saved=vec(rows[k*10+j+1],'px py pz vx vy vz qw qx qy qz');error=float(np.max(np.abs(x-saved)));plant_max=max(plant_max,error);count+=1
   if error>1e-10:errors.append((group,'plant',k,j,error))
metrics=list(csv.DictReader((a.cases/'episodes_metrics.csv').open()))
for m in metrics:
 assert int(m['intervals'])==40 and int(m['small_steps'])==400
 assert float(m['min_path'])>=-1e-8 and float(m['max_zoh_error'])<=1e-10
 if not (float(m['climb'])>=.05 if m['group']=='episode3' else float(m['final_error'])<float(m['initial_error'])):errors.append((m['group'],'metric_acceptance'))
failures=json.loads((a.cases/'failures.json').read_text());assert failures=={'rejected_inputs':16,'plant_advances':0}
result={'pass':not errors,'scope':'TMP_ONLY_NATIVE_DEFAULT_KERNEL_AND_IDEAL_EXECUTION','native_float_budget':budget,'max_native_error':maximum,'native_records':records,'files':files,'independent_plant_steps':count,'max_plant_error':plant_max,'episodes':metrics,'failures':failures,'errors':errors,'touchdown':None,'frozen_baseline_comparison':False,'runtime':False,'real_H_s':0}
with a.output.open('x') as f:json.dump(result,f,indent=2);f.write('\n')
print(json.dumps({'pass':not errors,'records':records,'max_native_error':maximum,'plant_steps':count,'max_plant_error':plant_max,'errors':errors[:8]}));raise SystemExit(bool(errors))

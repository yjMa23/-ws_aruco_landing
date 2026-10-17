"""Independent sensor/translation-KF/GT error replay. The predictor never imports this module."""
from pathlib import Path
from functools import lru_cache
import csv,hashlib,importlib.util,json,math,struct
import numpy as np
from scipy.linalg import expm
_spec=importlib.util.spec_from_file_location('truth_error_only',Path(__file__).resolve().parents[1]/'synthetic_joint_uncertainty_offline/qualify_joint_uncertainty.py');_math=importlib.util.module_from_spec(_spec);_spec.loader.exec_module(_math)

def expq(v):
 a=np.linalg.norm(v)
 return np.r_[1.,.5*v]/np.linalg.norm(np.r_[1.,.5*v])if a<1e-12 else np.r_[math.cos(a/2),v*(math.sin(a/2)/a)]
def mul(q,r):return np.r_[q[0]*r[0]-q[1:]@r[1:],q[0]*r[1:]+r[0]*q[1:]+np.cross(q[1:],r[1:])]
@lru_cache(None)
def transition(dt):
 assert 0<=dt<=2
 A=np.array([[0.,1.,0.],[0.,0.,1.],[0.,0.,-4.]]);B=np.zeros((6,6));B[:3,:3]=A;B[3:,3:]=-A.T;B[2,5]=.0004;E=expm(B*dt);F=E[:3,:3];Q=E[:3,3:]@F.T;return F,(Q+Q.T)/2

def stats(v):return dict(count=len(v),mean=v.mean(axis=0).tolist(),rmse=np.sqrt((v*v).mean(axis=0)).tolist(),p95=np.quantile(v,.95,axis=0).tolist(),p99=np.quantile(v,.99,axis=0).tolist(),maximum=v.max(axis=0).tolist())
def cost(v):
 v=np.array(v)*1000;return dict(count=len(v),mean_ms=float(v.mean()),p95_ms=float(np.quantile(v,.95)),p99_ms=float(np.quantile(v,.99)),max_ms=float(v.max()),miss50=int((v>50).sum()),deadline_ms=50)

def evaluate(case,protocol,write_errors=False):
 case=Path(case);profile_rows=list(csv.DictReader((case/'sensor/episodes.csv').open()));assert len(profile_rows)==1;profile=profile_rows[0];role=profile['split'];scene=profile['scene'];seed=int(profile['seed']);assert role in ['calibration','test'];scene_index=protocol['scenes'].index(scene);replica=seed-protocol[role]['seed_base']-scene_index*100000;assert 1<=replica<=protocol[role]['per_scene'];assert profile['episode']==f'singer_{role}_{scene}_{seed}'
 obs=list(csv.DictReader((case/'sensor/observations.csv').open()));meta=list(csv.DictReader((case/'primary/frame_meta.csv').open()));timing=list(csv.DictReader((case/'primary/timing.csv').open()));assert len(obs)==len(meta)==len(timing)==601
 rng=np.random.RandomState(seed);random=rng.randint(0,2**32,size=1+601*6,dtype=np.uint32);phase=int(random[0]%31);assert phase==int(profile['dropout_phase']);noise=np.sqrt(3)*np.array([.01,.01,.015,.003,.003,.003])*(2*(random[1:].astype(float).reshape(601,6)+.5)/4294967296.-1.);times=np.arange(601)*.05;tp,tv,tq,tw=_math.profile_truth(profile,times);sensor_difference=0.;state=np.zeros((3,3));P=np.zeros((3,3,3));anchor=0.;accepted=0;supported=[];valid_ticks=[];errors=[];max_mean=0.;statuses={};missing=invalid=0;h=hashlib.sha256();h.update(b'SINGER_ERRORS_V1\n');error_path=case/'errors.bin';out=error_path.open('xb')if write_errors else None
 if out:out.write(b'SINGER_ERRORS_V1\n')
 try:
  with (case/'primary/coarse.bin').open('rb')as stream:
   assert stream.readline()==b'SINGER_COARSE_V1\n'
   for tick,(raw,record)in enumerate(zip(obs,meta)):
    now=1000.+tick*.05;body=np.array([.2*times[tick],-.1*times[tick],-5.]);expected_rel=tp[tick]-body+noise[tick,:3];expected_q=mul(expq(noise[tick,3:]),tq[tick]);rel=np.array([float(raw['rel_p'+k])for k in 'xyz']);measured_q=np.array([float(raw[k])for k in ['qw','qx','qy','qz']]);actual_body=np.array([float(raw['uav_p'+k])for k in 'xyz']);velocity=np.array([float(raw['uav_v'+k])for k in 'xyz']);difference=max(float(abs(rel-expected_rel).max()),float(abs(measured_q-expected_q).max()),float(abs(actual_body-body).max()),float(abs(velocity-[.2,-.1,0.]).max()));sensor_difference=max(sensor_difference,difference);assert difference<=3e-12
    available=(tick+phase)%31>=2 and not(120<=tick%300<=128)and not(200<=tick%300<=246);assert bool(int(raw['available']))==available and raw['episode']==profile['episode']and raw['split']==role and raw['scene']==scene and int(raw['tick'])==tick and int(raw['seed'])==seed and float(raw['time_s'])==now
    assert record['episode']==profile['episode']and record['split']==role and record['scene']==scene and int(record['seed'])==seed and int(record['epoch'])==1 and int(record['tick'])==tick and float(record['time'])==now and record['H']=='0'and record['scope']=='NOT_CALIBRATED'
    status=int(record['status']);statuses[str(status)]=statuses.get(str(status),0)+1;valid=bool(int(record['valid']));age=float(record['age']);z=rel+actual_body
    if status in [0,2]:
     assert available;state[:]=0.;state[:,0]=z;P[:]=np.diag([.04,1.,1.]);anchor=now;accepted=1
    elif status==1:
     assert available and now>anchor;F,Q=transition(now-anchor)
     for axis in range(3):
      x=F@state[axis];pp=F@P[axis]@F.T+Q;R=(.015 if axis==2 else .01)**2;K=pp[:,0]/(pp[0,0]+R);state[axis]=x+K*(z[axis]-x[0]);C=np.eye(3)-np.outer(K,[1,0,0]);P[axis]=C@pp@C.T+R*np.outer(K,K);P[axis]=(P[axis]+P[axis].T)/2
     anchor=now;accepted+=1
    elif status>=3:assert available;accepted=0
    else:assert status==-1 and not available;missing+=1
    support=valid and status==1 and age<=1e-9 and accepted>=20;assert int(record['accepted_count'])==accepted and bool(int(record['supported']))==support
    if valid:assert age==now-anchor and anchor>0
    else:assert age==-1;invalid+=1
    data=stream.read(8);assert len(data)==8;row_tick,n=struct.unpack('<II',data);assert row_tick==tick and n==(21 if valid else 0);payload=stream.read(n*160);assert len(payload)==n*160;values=np.frombuffer(payload,dtype='<f8').reshape(n,20);assert np.isfinite(values).all()
    err=np.empty((0,4))
    if valid:
     assert np.max(abs(values[:,0]-np.arange(21)*.05))<=1e-12
     for i,point in enumerate(values):
      F,_=transition((now+point[0])-anchor);expected=(F@state.T).reshape(-1);delta=float(abs(expected-point[1:10]).max());max_mean=max(max_mean,delta);assert delta<=2e-9
     p,v,q,w=_math.profile_truth(profile,(now-1000)+values[:,0]);pq=values[:,10:14];assert np.max(abs(np.linalg.norm(pq,axis=1)-1))<=1e-12;scalar=pq[:,0]*q[:,0]+np.sum(pq[:,1:]*q[:,1:],axis=1);vector=pq[:,0:1]*q[:,1:]-q[:,0:1]*pq[:,1:]-np.cross(pq[:,1:],q[:,1:]);err=np.c_[np.linalg.norm(values[:,1:4]-p,axis=1),np.linalg.norm(values[:,4:7]-v,axis=1),2*np.arctan2(np.linalg.norm(vector,axis=1),np.abs(scalar)),np.linalg.norm(values[:,14:17]-w,axis=1)];assert np.isfinite(err).all();errors.append(err);supported.append(support);valid_ticks.append(tick)
    encoded=struct.pack('<II',tick,n)+err.astype('<f8').tobytes();h.update(encoded)
    if out:out.write(encoded)
   assert not stream.read(1)
 finally:
  if out:out.flush();os_fileno=out.fileno();import os;os.fsync(os_fileno);out.close()
 assert hashlib.sha256(error_path.read_bytes()).hexdigest()==h.hexdigest()
 E=np.array(errors);keep=np.array(supported);assert keep.any();scales=np.array(protocol['development_scales_by_scene'][scene]);assert scales.shape==(21,4)and(scales>0).all();supported_E=E[keep];maxima=supported_E.max(axis=0);score=float(np.max(maxima/scales));by_tau=[dict(tau_s=i*.05,supported=stats(supported_E[:,i]),all_valid=stats(E[:,i]))for i in range(21)];fraction=int(keep.sum())/601
 return dict(pass_=True,episode=profile['episode'],role=role,scene=scene,seed=seed,replica=replica,ticks=601,supported_origins=int(keep.sum()),supported_fraction=fraction,support_gate_pass=fraction>=protocol['minimum_supported_fraction_each_episode'],valid_origins=len(E),invalid_origins=invalid,missing_origins=missing,status_counts=statuses,score=score,maxima=maxima.tolist(),by_tau=by_tau,maximum_independent_sensor_difference=sensor_difference,maximum_independent_mean_difference=max_mean,error_bytes_SHA=h.hexdigest(),coarse_points=int(len(E)*21),timing={k:cost([float(v[k])for v in timing])for k in ['input_parse_s','producer_s','through_output_s','through_cost_record_s']},model_H_s=0,new_controller=False,real_safety_probability=False)

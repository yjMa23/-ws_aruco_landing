"""Independent SciPy/SO3 reconstruction after literal full case restoration. GT is error-only."""
from pathlib import Path
from functools import lru_cache
import argparse,csv,hashlib,importlib.util,json,lzma,math,struct
import numpy as np
from scipy.linalg import expm
p=argparse.ArgumentParser();p.add_argument('--inputs',type=Path,required=True);p.add_argument('--case',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
for directory in [a.inputs,a.case]:
 q=json.loads((directory/'restore_receipt.json').read_text());assert q['all_files_actually_written_fsynced_reread']and q['full_dataset_simultaneously_restored']
proof=json.loads((a.inputs/'source_proof.json').read_text());assert sha(a.inputs/'source_proof.json')=='c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5'and proof['source_role']=='development'
for name,key in [('observations.csv','observations.csv'),('episodes.csv','episodes.csv'),('config.json','config.json'),('original_predictions.csv','predictions.csv')]:assert sha(a.inputs/name)==proof['source_sha256'][key]
protocol=json.loads((a.inputs/'prospective_protocol.json').read_text());assert not protocol['calibration_and_test_generation_started']and not protocol['old_heldout_used']
source=Path(__file__).resolve().parents[1]/'synthetic_joint_uncertainty_offline/qualify_joint_uncertainty.py';spec=importlib.util.spec_from_file_location('error_only',source);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
profiles={row['episode']:row for row in csv.DictReader((a.inputs/'episodes.csv').open())};base=dict(m.prediction_groups(a.inputs/'original_predictions.csv'));selected={}
with lzma.open(a.inputs/'selected_predictions.csv.xz','rt')as f:
 assert len(next(f).split(','))==31
 for line in f:
  values=line.strip().split(',');selected.setdefault(values[0],[]).append([float(v)for v in values[3:]])
selected={k:np.array(v)for k,v in selected.items()};assert selected.keys()==base.keys()==profiles.keys()
@lru_cache(None)
def F(d):return expm(np.array([[0.,1.,0.],[0.,0.,1.],[0.,0.,-4.]])*d)
def expq(v):
 norm=float(np.linalg.norm(v))
 if norm<1e-10:
  q=np.r_[1.,.5*v];return q/np.linalg.norm(q)
 return np.r_[math.cos(norm/2),v*(math.sin(norm/2)/norm)]
def mul(q,r):return np.r_[q[0]*r[0]-q[1:]@r[1:],q[0]*r[1:]+r[0]*q[1:]+np.cross(q[1:],r[1:])]
def rd(q,r):
 v=mul(np.r_[q[0],-q[1:]],r);return 2*math.atan2(float(np.linalg.norm(v[1:])),abs(float(v[0])))
def flow(left,d):
 result=left.copy();result[0]+=d;x=np.array([left[1:4],left[4:7],left[7:10]]);x=F(d)@x;result[1:10]=x.flatten();q=mul(expq(left[14:17]*d+.5*left[17:20]*d*d),left[10:14]);result[10:14]=q/np.linalg.norm(q);result[14:17]+=left[17:20]*d;return result

def record(stream):
 data=stream.read(8);assert len(data)==8;tick,n=struct.unpack('<II',data);payload=stream.read(n*160);assert len(payload)==n*160;values=np.frombuffer(payload,dtype='<f8').reshape(n,20);assert np.isfinite(values).all();return tick,values

def error(values,profile,origin):
 truthp,truthv,truthq,truthw=m.profile_truth(profile,origin-1000+values[:,0]);q=values[:,10:14];scalar=q[:,0]*truthq[:,0]+np.sum(q[:,1:]*truthq[:,1:],axis=1);vector=q[:,0:1]*truthq[:,1:]-truthq[:,0:1]*q[:,1:]-np.cross(q[:,1:],truthq[:,1:]);return np.c_[np.linalg.norm(values[:,1:4]-truthp,axis=1),np.linalg.norm(values[:,4:7]-truthv,axis=1),2*np.arctan2(np.linalg.norm(vector,axis=1),np.abs(scalar)),np.linalg.norm(values[:,14:17]-truthw,axis=1)]

def stats(v):return dict(count=len(v),mean=np.mean(v,axis=0).tolist(),rmse=np.sqrt(np.mean(v*v,axis=0)).tolist(),p95=np.quantile(v,.95,axis=0).tolist(),p99=np.quantile(v,.99,axis=0).tolist(),maximum=np.max(v,axis=0).tolist())
def costs(v):
 v=np.array(v)*1000;return dict(count=len(v),mean_ms=float(v.mean()),p95_ms=float(np.quantile(v,.95)),p99_ms=float(np.quantile(v,.99)),max_ms=float(v.max()),miss50=int((v>50).sum()),deadline_ms=50)
meta=list(csv.DictReader((a.case/'frame_meta.csv').open()));timing=list(csv.DictReader((a.case/'timing.csv').open()));assert len(meta)==len(timing)==3005;index=0;coarse_count=dense_count=0;max_dense=0.;metrics={};errors_path=a.output.with_suffix('.errors.csv.xz');assert not errors_path.exists()
with (a.case/'coarse.bin').open('rb')as cb,(a.case/'dense.bin').open('rb')as db,lzma.open(errors_path,'wt',preset=3)as dest:
 assert cb.readline()==b'SINGER_COARSE_V1\n'and db.readline()==b'SINGER_DENSE_V1\n';writer=csv.writer(dest,lineterminator='\n');writer.writerow(['kind','episode','tick','tau','supported','position_m','velocity_mps','orientation_rad','angular_velocity_radps'])
 for scene,(episode,profile)in enumerate(profiles.items()):
  numbers=base[episode];candidate=selected[episode];assert np.array_equal(candidate[:,:9],numbers[:,:9])and np.array_equal(candidate[:,18:],numbers[:,18:]);expected=m.evaluate_episode(profile,numbers,601);starts=np.r_[0,np.flatnonzero(np.diff(candidate[:,1]))+1];ends=np.r_[starts[1:],len(candidate)];errors={'coarse':[],'dense':[]};supports=[]
  for tick,(start,end)in enumerate(zip(starts,ends)):
   row=meta[index];t=timing[index];assert row['episode']==episode and row['split']=='development'and int(row['seed'])==int(profile['seed'])and int(row['epoch'])==scene+1 and int(row['tick'])==tick and float(row['time'])==1000+tick*.05 and int(row['status'])==int(candidate[start,4])and int(row['valid'])==int(candidate[start,3])and float(row['age'])==candidate[start,5]and int(row['accepted_count'])==expected['counts'][tick]and bool(int(row['supported']))==expected['supported'][tick]and row['H']=='0'and row['scope']=='NOT_CALIBRATED'
   tc,c=record(cb);td,d=record(db);assert tc==td==tick;valid=bool(int(row['valid']));assert c.shape==((21 if valid else 0),20)and d.shape==((201 if valid else 0),20)
   if valid:
    exact=np.c_[candidate[start:end,7],candidate[start:end,9:28]];assert np.array_equal(c,exact),'new producer differs from frozen selected model'
    independent=[]
    for k in range(201):independent.append(c[k//10]if k%10==0 else flow(c[k//10],(k%10)*.005))
    delta=float(abs(np.array(independent)-d).max());max_dense=max(max_dense,delta);assert delta<=2e-9;assert np.array_equal(d[::10],c)
    supports.append(bool(int(row['supported'])))
    for kind,values in [('coarse',c),('dense',d)]:
     e=error(values,profile,float(row['time']));assert np.isfinite(e).all();errors[kind].append(e)
     for point,v in zip(values,e):writer.writerow([kind,episode,tick,point[0],row['supported'],*v])
   coarse_count+=len(c);dense_count+=len(d);assert int(t['frame'])==index;v=[float(t[k])for k in ['input_parse_s','producer_s','through_output_s','through_cost_record_s']];assert all(math.isfinite(q)and q>=0 for q in v)and v[2]>=sum(v[:2])and v[3]>=v[2];index+=1
  metrics[episode]={}
  for kind,values in errors.items():
   allvalues=np.array(values);mask=np.array(supports);metrics[episode][kind]=[dict(tau_s=i*(.05 if kind=='coarse'else .005),supported=stats(allvalues[mask,i]),all_valid=stats(allvalues[:,i]))for i in range(allvalues.shape[1])]
 assert not cb.read(1)and not db.read(1)
# Conditional envelope formulas and analytic truth paths are separate from all estimator data.
fixtures=list(csv.DictReader((a.case/'conditional_fixtures.csv').open()));assert len(fixtures)==204;maximum_bound=0.;maximum_error_excess=-math.inf
for row in fixtures:
 left=np.array([float(row['left'+str(i)])for i in range(20)]);right=np.array([float(row['right'+str(i)])for i in range(20)]);l=np.array([float(row['L'+str(i)])for i in range(4)]);r=np.array([float(row['R'+str(i)])for i in range(4)]);bound=np.array([float(row['bound'+str(i)])for i in range(4)]);d=float(row['d']);h=.05;e=h-d;end=flow(left,h);anchor=np.array([np.linalg.norm(end[1:4]-right[1:4]),np.linalg.norm(end[4:7]-right[4:7]),rd(end[10:14],right[10:14]),np.linalg.norm(end[14:17]-right[14:17])]);B=5+np.linalg.norm(left[7:10]);C=1+np.linalg.norm(left[17:20]);path=lambda a,b:.5*(b-a)*(np.linalg.norm(left[14:17]+left[17:20]*a)+np.linalg.norm(left[14:17]+left[17:20]*b));expected=l if d==0 else r if d==h else np.array([(e*l[0]+d*(r[0]+anchor[0]))/h+.5*B*d*e,min(l[1]+B*d,r[1]+anchor[1]+B*e),min(l[2]+3*d+path(0,d),r[2]+anchor[2]+3*e+path(d,h)),min(l[3]+C*d,r[3]+anchor[3]+C*e)])+2e-12
 difference=float(abs(expected-bound).max());maximum_bound=max(maximum_bound,difference);assert difference<=2e-12
 p0=left[1:4]+[.001,0,0];v0=left[4:7]+[.002,-.001,0];acc=np.array([.5,-.3,.1]);omega=np.array([.03,-.02,.01]);q0=mul(expq(np.array([.0015,0,0])),left[10:14]);actual=right if d==h else flow(left,d);truthq=mul(expq(omega*d),q0);err=np.array([np.linalg.norm(actual[1:4]-(p0+v0*d+.5*acc*d*d)),np.linalg.norm(actual[4:7]-(v0+acc*d)),rd(actual[10:14],truthq),np.linalg.norm(actual[14:17]-omega)]);maximum_error_excess=max(maximum_error_excess,float((err-bound).max()));assert (err<=bound+2e-12).all()
assert coarse_count==57267 and dense_count==548127
q=dict(pass_=True,all3005_original_frames=True,all21_coarse_floats_identical_to_frozen_selected_model=True,coarse_points=coarse_count,dense_points=dense_count,maximum_independent_dense_difference=max_dense,conditional_fixture_rows=len(fixtures),maximum_independent_bound_difference=maximum_bound,maximum_sample_error_minus_bound=maximum_error_excess,continuous_math_is_conditional_not_calibrated=True,metrics=metrics,timing={key:costs([float(v[key])for v in timing])for key in ['input_parse_s','producer_s','through_output_s','through_cost_record_s']},model_H_s=0,scope='NOT_CALIBRATED',new_cal_test_controller_generated=False,old_joint_proof_reused=False,full_upstream_qualified=False,controller_qualified=False,landing_success=None,GOAL='ACTIVE',point_errors=dict(path=str(errors_path.resolve()),sha256=sha(errors_path)),reader_sha256=sha(__file__),error_evaluator_sha256=sha(source))
a.output.write_text(json.dumps(q,indent=2,allow_nan=False)+'\n');print(json.dumps({k:v for k,v in q.items()if k not in ['metrics','timing']}),flush=True)

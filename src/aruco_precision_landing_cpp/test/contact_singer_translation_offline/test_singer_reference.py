"""Independent causal SciPy KF; only original DEVELOPMENT observations enter the model.
GT is consumed by the separate four-channel error evaluator, never KF recursion.
"""
from pathlib import Path
from functools import lru_cache
import argparse,csv,hashlib,importlib.util,json,lzma,math
import numpy as np
from scipy.linalg import expm
p=argparse.ArgumentParser();p.add_argument('--inputs',type=Path,required=True);p.add_argument('--run',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
def sha(p):return hashlib.sha256(Path(p).read_bytes()).hexdigest()
for directory in [a.inputs,a.run]:
 receipt=json.loads((directory/'restore_receipt.json').read_text());assert receipt['full_dataset_simultaneously_restored']and receipt['all_files_actually_written_fsynced_reread']
proof=json.loads((a.inputs/'source_proof.json').read_text());assert sha(a.inputs/'source_proof.json')=='c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5'and proof['source_role']=='development'
for name,key in [('observations.csv','observations.csv'),('episodes.csv','episodes.csv'),('config.json','config.json'),('original_predictions.csv','predictions.csv')]:assert sha(a.inputs/name)==proof['source_sha256'][key]
module=Path(__file__).resolve().parents[1]/'synthetic_joint_uncertainty_offline/qualify_joint_uncertainty.py';spec=importlib.util.spec_from_file_location('independent_error_only',module);m=importlib.util.module_from_spec(spec);spec.loader.exec_module(m)
profiles={row['episode']:row for row in csv.DictReader((a.inputs/'episodes.csv').open())};assert len(profiles)==5 and all(row['split']=='development'for row in profiles.values());obs={(row['episode'],int(row['tick'])):row for row in csv.DictReader((a.inputs/'observations.csv').open())};assert len(obs)==3005;base=dict(m.prediction_groups(a.inputs/'original_predictions.csv'))
@lru_cache(maxsize=None)
def transition(dt,tau):
 assert 0<=dt<=2 and tau in [0,.25,.5,1,2,4]
 A=np.zeros((3,3));A[0,1]=A[1,2]=1
 if tau:A[2,2]=-1/tau
 block=np.zeros((6,6));block[:3,:3]=A;block[3:,3:]=-A.T;block[2,5]=.0004;E=expm(block*dt);F=E[:3,:3];Q=E[:3,3:]@F.T;return F,(Q+Q.T)/2

def read_predictions(path):
 groups={};h=hashlib.sha256();size=0
 with lzma.open(path,'rb')as stream:
  header=next(stream);h.update(header);size+=len(header);assert len(header.split(b','))==31
  for line in stream:
   h.update(line);size+=len(line);parts=line.decode().strip().split(',');assert len(parts)==31 and parts[1]=='development';groups.setdefault(parts[0],[]).append([float(v)for v in parts[3:]])
 return {key:np.array(rows)for key,rows in groups.items()},h.hexdigest(),size

def stats(v):
 return dict(count=len(v),mean=np.mean(v,axis=0).tolist(),rmse=np.sqrt(np.mean(v*v,axis=0)).tolist(),p95=np.quantile(v,.95,axis=0).tolist(),p99=np.quantile(v,.99,axis=0).tolist(),maximum=np.max(v,axis=0).tolist())
def cost(v):
 v=np.asarray(v)*1000;return dict(count=len(v),mean_ms=float(v.mean()),p95_ms=float(np.quantile(v,.95)),p99_ms=float(np.quantile(v,.99)),max_ms=float(v.max()),deadline_ms=50,miss50=int((v>50).sum()))
metrics={};timing={};maxima={};differences={};rows_checked=0;errors_file=a.output.with_suffix('.errors.csv.xz');assert not errors_file.exists()
with lzma.open(errors_file,'wt',preset=3)as dest:
 writer=csv.writer(dest,lineterminator='\n');writer.writerow(['model','episode','tick','tau','supported','position_m','velocity_mps','orientation_rad','angular_velocity_radps'])
 def evaluate(label,episode,values):
  q=m.evaluate_episode(profiles[episode],values,601);by=[]
  for i in range(21):
   subset=q['indices']==i;by.append(dict(tau_s=i*.05,supported=stats(q['errors'][subset&q['selected_points']]),all_valid=stats(q['errors'][subset])))
  for row,keep,error in zip(q['valid_numbers'],q['selected_points'],q['errors']):writer.writerow([label,episode,int(row[1]),row[7],int(keep),*error])
  metrics.setdefault(label,{})[episode]=dict(supported_origins=int(q['supported'].sum()),invalid_origins=int((q['origin'][:,3]==0).sum()),by_tau=by)
  return q
 for episode,b in base.items():evaluate('baseline',episode,b)
 for model,tau in enumerate([0,.25,.5,1,2,4]):
  case=a.run/str(model);values,digest,size=read_predictions(case/'predictions.csv.xz');result=json.loads((case/'result.json').read_text());assert result['exit_code']==0 and result['time_s']==tau and digest==result['uncompressed_sha256']and size==result['uncompressed_bytes'];assert values.keys()==base.keys()==profiles.keys();trace=list(csv.DictReader((case/'filter_trace.csv').open()));assert len(trace)==3005;max_state=max_cov=max_forecast=0.;times=[[],[],[]]
  for scene,(episode,profile)in enumerate(profiles.items()):
   b=base[episode];c=values[episode];assert b.shape==c.shape and np.array_equal(b[:,:9],c[:,:9])and np.array_equal(b[:,18:],c[:,18:]);x=np.zeros((3,3));P=np.zeros((3,3,3));anchor=0.;tr=[row for row in trace if int(row['scene'])==scene];assert len(tr)==601
   starts=np.r_[0,np.flatnonzero(np.diff(b[:,1]))+1];ends=np.r_[starts[1:],len(b)]
   for tick,(start,end,row)in enumerate(zip(starts,ends,tr)):
    raw=obs[(episode,tick)];t=1000.+tick*.05;status=int(b[start,4]);assert int(row['tick'])==tick and float(row['time'])==t and int(row['status'])==status;z=np.array([float(raw['rel_p'+k])+float(raw['uav_p'+k])for k in 'xyz'])
    if status in [0,2]:
     assert raw['available']=='1';x[:]=0.;x[:,0]=z;P[:]=np.diag([.04,1.,1.]);anchor=t
    elif status==1:
     assert raw['available']=='1'and t>anchor;F,Q=transition(t-anchor,tau)
     for axis in range(3):
      xx=F@x[axis];pp=F@P[axis]@F.T+Q;R=(.015 if axis==2 else .01)**2;K=pp[:,0]/(pp[0,0]+R);x[axis]=xx+K*(z[axis]-xx[0]);C=np.eye(3)-np.outer(K,[1,0,0]);P[axis]=C@pp@C.T+R*np.outer(K,K);P[axis]=(P[axis]+P[axis].T)/2
     anchor=t
    assert float(row['anchor'])==anchor
    reported=np.array([[float(row[name+str(axis)])for name in ['p','v','a']]for axis in range(3)]);reportedP=np.array([[[float(row[f'P{axis}{i}{j}'])for j in range(3)]for i in range(3)]for axis in range(3)])
    max_state=max(max_state,float(abs(reported-x).max()));max_cov=max(max_cov,float(abs(reportedP-P).max()));assert np.linalg.eigvalsh(reportedP).min()>=-1e-10
    if b[start,3]==1:
     for point in c[start:end]:
      F,_=transition((t+point[7])-anchor,tau);expected=np.array([F@axis for axis in x]).T;max_forecast=max(max_forecast,float(abs(expected.flatten()-point[9:18]).max()))
    else:assert np.array_equal(c[start:end],b[start:end])
    assert row['H']=='0'and row['scope']=='NOT_CALIBRATED';v=[float(row[k])for k in ['baseline_s','model_s','through_output_s']];assert all(math.isfinite(q)and q>=0 for q in v)and v[2]>=sum(v[:2]);[times[i].append(v[i])for i in range(3)];rows_checked+=end-start
   q=evaluate(str(model),episode,c);original=m.evaluate_episode(profile,b,601);assert np.array_equal(q['supported'],original['supported'])and np.array_equal(q['errors'][:,2:],original['errors'][:,2:])
  assert max(max_state,max_cov,max_forecast)<=2e-9,(model,max_state,max_cov,max_forecast);differences[str(model)]=dict(state=max_state,covariance=max_cov,forecast=max_forecast);timing[str(model)]={key:cost(v)for key,v in zip(['original_stream','new_model','through_output'],times)}
for label,episodes in metrics.items():maxima[label]=np.max([[episodes[e]['by_tau'][i]['supported']['maximum']for i in [1,20]]for e in episodes],axis=0).tolist()
b=np.array(maxima['baseline']);accepted=[]
for model in range(6):
 c=np.array(maxima[str(model)]);ok=bool((c<=b).all()and(c[:,0]<b[:,0]).any());ratio=float((c/b).max());accepted.append(dict(model=model,time_s=[0,.25,.5,1,2,4][model],accepted=ok,decision='DEVELOPMENT_ACCEPTED_FOR_NEW_CALIBRATION_ONLY'if ok else'DEVELOPMENT_REJECTED',failed_components=[dict(tau_s=[.05,1.][i],channel=['position_m','velocity_mps','orientation_rad','angular_velocity_radps'][j],candidate=float(c[i,j]),baseline=float(b[i,j]))for i in range(2)for j in range(4)if c[i,j]>b[i,j]],strict_position_improvement=bool((c[:,0]<b[:,0]).any()),maximum_channel_ratio=ratio,order_key=[ratio,float(c[1,0]),float(c[0,0]),model]))
qualified=sorted([v for v in accepted if v['accepted']],key=lambda v:v['order_key']);selected=qualified[0]['model']if qualified else None
q=dict(pass_=True,independent_mathematical_replay_pass=True,complete_rows_checked=int(rows_checked),original_frames_per_model=3005,maximum_differences=differences,global_supported_maxima_tau_05_and_1=maxima,model_decisions=accepted,selected_model=selected,decision='MEAN_MODEL_SELECTED_FOR_NEW_CALIBRATION_ONLY'if selected is not None else'ALL_DEVELOPMENT_MODELS_REJECTED',metrics=metrics,timing=timing,all_original_valid_status_support_preserved=True,original_angular_outputs_exact=True,model_H_s=0,new_cal_test_started=False,controller_changed=False,full_upstream_timing_qualified=False,landing_success=None,GOAL='ACTIVE',point_errors=dict(path=str(errors_file.resolve()),sha256=sha(errors_file)),reader_sha256=sha(__file__),independent_error_evaluator_sha256=sha(module))
a.output.write_text(json.dumps(q,indent=2,allow_nan=False)+'\n');print(json.dumps({k:v for k,v in q.items()if k not in ['metrics','timing']}),flush=True)

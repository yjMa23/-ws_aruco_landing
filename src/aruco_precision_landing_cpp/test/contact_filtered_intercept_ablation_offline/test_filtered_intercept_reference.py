"""完整恢复后独立重建相同KF历史/截距；GT只用于development误差评价。"""
from pathlib import Path
import argparse,csv,hashlib,importlib.util,json,lzma,math
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--inputs',type=Path,required=True);p.add_argument('--case',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
for directory,count in [(a.inputs,6),(a.case,6)]:
 q=json.loads((directory/'restore_receipt.json').read_text());assert q['files']==count and q['full_dataset_simultaneously_restored']and q['all_files_actually_written_fsynced_reread']
proof=json.loads((a.inputs/'source_proof.json').read_text());assert sha(a.inputs/'source_proof.json')=='c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5'and proof['source_role']=='development'
for name,key in [('observations.csv','observations.csv'),('episodes.csv','episodes.csv'),('config.json','config.json'),('original_predictions.csv','predictions.csv')]:assert sha(a.inputs/name)==proof['source_sha256'][key]
source=Path(__file__).resolve().parents[1]/'synthetic_joint_uncertainty_offline/qualify_joint_uncertainty.py';s=importlib.util.spec_from_file_location('independent_original_development_math',source);m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
profiles={r['episode']:r for r in csv.DictReader((a.inputs/'episodes.csv').open())};assert len(profiles)==5 and all(v['split']=='development'for v in profiles.values());obs={(r['episode'],int(r['tick'])):r for r in csv.DictReader((a.inputs/'observations.csv').open())};assert len(obs)==3005
base=dict(m.prediction_groups(a.inputs/'original_predictions.csv'));candidate=dict(m.prediction_groups(a.case/'candidate_predictions.csv'));assert base.keys()==candidate.keys()==profiles.keys();trace=list(csv.DictReader((a.case/'intercept_trace.csv').open()));assert len(trace)==3005
maximum=0.;maximum_derivative=0.;rows_checked=0;times=[];through=[];metrics={};errors_file=a.output.with_suffix('.errors.csv.xz');assert not errors_file.exists()
def costs(v):return dict(count=len(v),mean_ms=float(np.mean(v)*1000),p95_ms=float(np.quantile(v,.95)*1000),p99_ms=float(np.quantile(v,.99)*1000),max_ms=max(v)*1000,miss50=sum(t>.05 for t in v))
with lzma.open(errors_file,'wt')as out:
 w=csv.writer(out,lineterminator='\n');w.writerow(['model','episode','tick','tau','supported','position_m','velocity_mps','orientation_rad','angular_velocity_radps'])
 for scene,(episode,profile)in enumerate(profiles.items()):
  b=base[episode];c=candidate[episode];assert b.shape==c.shape and np.array_equal(b[:,:9],c[:,:9])and np.array_equal(b[:,12:],c[:,12:])
  xtrace=[v for v in trace if int(v['scene'])==scene];assert len(xtrace)==601;hist=[];anchor=0.;coeff=np.zeros((3,3));shift=np.zeros(3);ready=False
  for v in xtrace:
   tick=int(v['tick']);t=float(v['time']);status=int(v['status']);raw=obs[(episode,tick)];original=b[b[:,1]==tick];selected=c[c[:,1]==tick];accepted=raw['available']=='1'and status in [0,1,2];assert bool(int(v['accepted']))==accepted
   if accepted:
    assert original[0,3]==1 and original[0,5]==0
    if status in [0,2]:hist=[];coeff=np.zeros((3,3));shift=np.zeros(3);ready=False
    hist.append((t,original[0,9:12].copy()));hist=[(ti,pi)for ti,pi in hist if ti>=t-1.5];anchor=t;ready=len(hist)>=6
    if ready:
     dt=np.array([ti-t for ti,pi in hist]);design=np.column_stack([np.ones(len(dt)),dt,.5*dt*dt]);coeff,_,rank,_=np.linalg.lstsq(design,np.array([pi for ti,pi in hist]),rcond=None);assert rank==3;shift=coeff[0]-original[0,9:12]
     derivative=max(np.max(abs(coeff[1]-original[0,12:15])),np.max(abs(coeff[2]-original[0,15:18])));maximum_derivative=max(maximum_derivative,float(derivative));assert derivative<=2e-12
   assert int(v['count'])==len(hist)and float(v['anchor'])==anchor
   reported=np.array([[float(v[f'c{i}{j}'])for j in 'xyz']for i in range(3)]);assert np.max(abs(reported-coeff))<=2e-12
   rshift=np.array([float(v['shift'+j])for j in 'xyz']);assert np.max(abs(rshift-shift))<=2e-12
   used=bool(selected[0,3])and ready;assert bool(int(v['fit_used']))==used
   expected=original[:,9:12]+shift if used else original[:,9:12];err=float(np.max(abs(expected-selected[:,9:12])));maximum=max(maximum,err);assert err<=3e-12
   assert v['H']=='0'and v['scope']=='NOT_CALIBRATED'and 0<=float(v['seconds'])<=float(v['through_output_s'])and math.isfinite(float(v['through_output_s']));times.append(float(v['seconds']));through.append(float(v['through_output_s']));rows_checked+=len(selected)
  per={}
  for label,numbers in [('baseline',b),('candidate',c)]:
   q=m.evaluate_episode(profile,numbers,601);per[label]=q;summaries=[]
   for tau in range(21):
    e=q['errors'][q['selected_points']&(q['indices']==tau)];summaries.append(dict(tau_s=tau*.05,count=len(e),mean=e.mean(axis=0).tolist(),rmse=np.sqrt((e*e).mean(axis=0)).tolist(),p95=np.quantile(e,.95,axis=0).tolist(),p99=np.quantile(e,.99,axis=0).tolist(),maximum=e.max(axis=0).tolist()))
   for row,supported,error in zip(q['valid_numbers'],q['selected_points'],q['errors']):w.writerow([label,episode,int(row[1]),row[7],int(supported),*error])
   metrics.setdefault(episode,{})[label]=dict(supported_origins=int(q['supported'].sum()),invalid_origins=int((q['origin'][:,3]==0).sum()),by_tau=summaries)
  assert np.array_equal(per['baseline']['supported'],per['candidate']['supported'])and np.array_equal(per['baseline']['errors'][:,1:],per['candidate']['errors'][:,1:])
maxima={label:{str(t):max(v[label]['by_tau'][t]['maximum'][0]for v in metrics.values())for t in [1,20]}for label in ['baseline','candidate']};accepted=all(maxima['candidate'][str(i)]<=maxima['baseline'][str(i)]for i in [1,20])and any(maxima['candidate'][str(i)]<maxima['baseline'][str(i)]for i in [1,20])
q=dict(pass_=True,independent_mathematical_replay_pass=True,all3005_original_frames_retained=True,all_velocity_acceleration_and_angular_values_identical=True,single_intercept_factor_verified=True,independent_translation_rows=rows_checked,maximum_independent_position_difference=maximum,maximum_independent_fitted_derivative_difference=maximum_derivative,metrics=metrics,preregistered_max_position_comparison_m=maxima,development_candidate_accepted=accepted,decision='DEVELOPMENT_CANDIDATE_ACCEPTED_FOR_NEW_CALIBRATION_ONLY'if accepted else'DEVELOPMENT_CANDIDATE_REJECTED',new_model_H_s=0,new_model_scope='NOT_CALIBRATED',old_joint_ball_and_proof_unchanged=True,old_or_new_cal_test_used_for_selection=False,new_controller_test=False,full_upstream_timing_qualified=False,controller_integration_qualified=False,landing_success=None,GOAL='ACTIVE',point_errors=dict(path=str(errors_file.resolve()),sha256=sha(errors_file)),independent_math_sha256=sha(source),reader_sha256=sha(Path(__file__)),fit_timing=costs(times),through_output_timing=costs(through))
a.output.write_text(json.dumps(q,indent=2)+'\n');print(json.dumps({k:v for k,v in q.items()if k not in ['metrics','point_errors']}),flush=True)

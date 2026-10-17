"""恢复后从原接纳raw样本独立最小二乘；GT只用于development误差，不拟合或校准。"""
from pathlib import Path
import argparse,csv,hashlib,importlib.util,json,lzma,math,collections
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--inputs',type=Path,required=True);p.add_argument('--case',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
sha=lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
for directory,count in [(a.inputs,6),(a.case,7)]:
 q=json.loads((directory/'restore_receipt.json').read_text());assert q['files']==count and q['full_dataset_simultaneously_restored']and q['all_files_actually_written_fsynced_reread']
proof=json.loads((a.inputs/'source_proof.json').read_text());assert sha(a.inputs/'source_proof.json')=='c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5'and proof['source_role']=='development'
for name,key in [('observations.csv','observations.csv'),('episodes.csv','episodes.csv'),('config.json','config.json'),('original_predictions.csv','predictions.csv')]:assert sha(a.inputs/name)==proof['source_sha256'][key]
source=Path(__file__).resolve().parents[1]/'synthetic_joint_uncertainty_offline/qualify_joint_uncertainty.py';s=importlib.util.spec_from_file_location('original_independent_development_math',source);m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
profiles={r['episode']:r for r in csv.DictReader((a.inputs/'episodes.csv').open())};assert len(profiles)==5 and all(v['split']=='development'for v in profiles.values())
assert sha(a.case/'baseline_predictions.csv')==sha(a.inputs/'original_predictions.csv')
observations={(r['episode'],int(r['tick'])):r for r in csv.DictReader((a.inputs/'observations.csv').open())};assert len(observations)==3005
trace=list(csv.DictReader((a.case/'fit_trace.csv').open()));assert len(trace)==3005 and all(v['scope']=='NOT_CALIBRATED'and v['H']=='0'for v in trace)
base=dict(m.prediction_groups(a.case/'baseline_predictions.csv'));candidate=dict(m.prediction_groups(a.case/'candidate_predictions.csv'));assert base.keys()==candidate.keys()==profiles.keys()
maximum=0.;rows_checked=0;times=[];through=[];metrics={};errors_file=a.output.with_suffix('.errors.csv.xz');assert not errors_file.exists()
with lzma.open(errors_file,'wt')as out:
 w=csv.writer(out,lineterminator='\n');w.writerow(['model','episode','tick','tau','supported','position_m','velocity_mps','orientation_rad','angular_velocity_radps'])
 for scene,(episode,profile)in enumerate(profiles.items()):
  b=base[episode];c=candidate[episode];assert b.shape==c.shape and np.array_equal(b[:,:9],c[:,:9])and np.array_equal(b[:,18:],c[:,18:])
  xtrace=[v for v in trace if int(v['scene'])==scene];assert len(xtrace)==601;hist=[];anchor=0.;coeff=np.zeros((3,3));ready=False
  for v in xtrace:
   tick=int(v['tick']);t=float(v['time']);status=int(v['status']);raw=observations[(episode,tick)];accepted=raw['available']=='1'and status in [0,1,2];assert bool(int(v['accepted']))==accepted
   if accepted:
    if status in [0,2]:hist=[];coeff=np.zeros((3,3));ready=False
    pos=np.array([float(raw['rel_'+k])+float(raw['uav_'+k])for k in ['px','py','pz']]);hist.append((t,pos));hist=[(ti,pi)for ti,pi in hist if ti>=t-1.5];anchor=t;ready=len(hist)>=6
    if ready:
     dt=np.array([ti-t for ti,pi in hist]);design=np.column_stack([np.ones(len(dt)),dt,.5*dt*dt]);coeff,_,rank,_=np.linalg.lstsq(design,np.array([pi for ti,pi in hist]),rcond=None);assert rank==3
   assert int(v['count'])==len(hist)and float(v['anchor'])==anchor
   reported=np.array([[float(v[f'c{i}{j}'])for j in 'xyz']for i in range(3)])
   # 只有valid拟合比较系数；不足6样本时C++未重算，保留原初始/上次系数不作为输出。
   if ready:assert np.max(abs(reported-coeff))<=2e-12
   selected=c[c[:,1]==tick];original=b[b[:,1]==tick];valid=bool(selected[0,3]);used=valid and ready;assert bool(int(v['fit_used']))==used
   if used:
    tau=(t+selected[:,7])-anchor;pval=coeff[0]+tau[:,None]*coeff[1]+.5*tau[:,None]**2*coeff[2];vval=coeff[1]+tau[:,None]*coeff[2];aval=np.broadcast_to(coeff[2],pval.shape);expected=np.column_stack([pval,vval,aval]);e=float(np.max(abs(expected-selected[:,9:18])));maximum=max(maximum,e);assert e<=3e-12,(episode,tick,e)
   else:assert np.array_equal(selected[:,9:18],original[:,9:18])
   assert math.isfinite(float(v['seconds']))and float(v['seconds'])>=0;times.append(float(v['seconds']));assert math.isfinite(float(v['through_output_s']))and float(v['through_output_s'])>=float(v['seconds']);through.append(float(v['through_output_s']));rows_checked+=len(selected)
  per={}
  for label,numbers in [('baseline',b),('candidate',c)]:
   result=m.evaluate_episode(profile,numbers,601);per[label]=result
   summaries=[]
   for tau in range(21):
    e=result['errors'][result['selected_points']&(result['indices']==tau)]
    summaries.append(dict(tau_s=tau*.05,count=len(e),mean=e.mean(axis=0).tolist(),rmse=np.sqrt((e*e).mean(axis=0)).tolist(),p95=np.quantile(e,.95,axis=0).tolist(),p99=np.quantile(e,.99,axis=0).tolist(),maximum=e.max(axis=0).tolist()))
   n=result['valid_numbers']
   for row,supported,error in zip(n,result['selected_points'],result['errors']):w.writerow([label,episode,int(row[1]),row[7],int(supported),*error])
   metrics.setdefault(episode,{})[label]=dict(supported_origins=int(result['supported'].sum()),invalid_origins=int((result['origin'][:,3]==0).sum()),by_tau=summaries)
  assert np.array_equal(per['baseline']['supported'],per['candidate']['supported'])and np.array_equal(per['baseline']['errors'][:,2:],per['candidate']['errors'][:,2:])
maximums={label:{str(tau):max(v[label]['by_tau'][tau]['maximum'][0]for v in metrics.values())for tau in [1,20]}for label in ['baseline','candidate']}
accepted=all(maximums['candidate'][str(i)]<=maximums['baseline'][str(i)]for i in [1,20])and any(maximums['candidate'][str(i)]<maximums['baseline'][str(i)]for i in [1,20])
def costs(v):return dict(count=len(v),mean_ms=float(np.mean(v)*1000),p95_ms=float(np.quantile(v,.95)*1000),p99_ms=float(np.quantile(v,.99)*1000),max_ms=max(v)*1000,miss50=sum(t>.05 for t in v))
result=dict(through_output_timing=costs(through),pass_=True,independent_mathematical_replay_pass=True,all3005_frames_and_original_gates_retained=True,baseline_full_CSV_byte_identical=True,all_orientation_and_angular_values_identical=True,independent_translation_rows=rows_checked,maximum_independent_translation_difference=maximum,metrics=metrics,preregistered_max_position_comparison_m=maximums,development_candidate_accepted=accepted,decision='DEVELOPMENT_CANDIDATE_ACCEPTED_FOR_NEW_CALIBRATION_ONLY'if accepted else'DEVELOPMENT_CANDIDATE_REJECTED',new_model_H_s=0,new_model_scope='NOT_CALIBRATED',original_old_joint_ball_unchanged=True,old_or_new_cal_test_access=False,new_controller_test=False,full_upstream_timing_qualified=False,controller_integration_qualified=False,landing_success=None,GOAL='ACTIVE',point_errors=dict(path=str(errors_file.resolve()),sha256=sha(errors_file)),independent_math_sha256=sha(source),reader_sha256=sha(Path(__file__)),fit_timing_ms=dict(count=len(times),mean=float(np.mean(times)*1000),p95=float(np.quantile(times,.95)*1000),p99=float(np.quantile(times,.99)*1000),maximum=max(times)*1000,miss50=sum(t>.05 for t in times)))
a.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps({k:v for k,v in result.items()if k not in ['metrics','point_errors']}),flush=True)

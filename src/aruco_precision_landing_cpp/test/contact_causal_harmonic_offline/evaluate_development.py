"""Evaluation-side development scores only; never changes the predictor or its H0."""
import argparse,csv,hashlib,importlib.util,json,math,os,time
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from development_gap import budget,terms


def load(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()


def forecast_elapsed(origin,tau):return (origin+tau)-1000.


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();run=args.run.resolve();root=run.parents[1]
    protocol=load(run/'evaluation_protocol_before_implementation.json');report_path=Path(protocol['mathematical_report'])
    assert sha(report_path)==protocol['mathematical_report_sha256'];mathematics=load(report_path);assert mathematics['pass_']and mathematics['frames']==3005 and not mathematics['GT_read']
    for group in ['docs_sha256','geometry_contract_sha256']:
        for name,value in protocol[group].items():assert sha(root/name)==value
    for name,value in protocol['evaluation_sha256'].items():assert sha(Path(name))==value
    for name,value in load(run/'development_freeze.json')['sha256'].items():assert sha(run/name)==value
    for name,value in load(run/'evaluation_time_alignment_source_freeze.json')['sha256'].items():assert sha(root/name)==value
    profiles={r['episode']:r for r in csv.DictReader(Path(protocol['evaluation_profiles']).open())}
    assert len(profiles)==5 and all(r['split']=='development'for r in profiles.values())
    spec=importlib.util.spec_from_file_location('evaluation_truth',protocol['evaluation_truth']);truth=importlib.util.module_from_spec(spec);spec.loader.exec_module(truth)
    target=run/'development_evaluation_time_aligned';target.mkdir();qdev=0.;qdev_before_end=0.;maximum_record=None;summaries={};started=time.monotonic();count=0
    with(target/'errors.csv').open('x',newline='')as stream:
        writer=csv.writer(stream);writer.writerow(['mode','episode','tick','origin','tau','inside_original_task','score','position_error','velocity_error','rotation_error','omega_error']+['e'+str(i)for i in range(12)]+['linear_sigma','quadratic_sigma'])
        for mode in ['development_prefixes','development_stream']:
            with(run/mode/'predictions.csv').open()as source:
                reader=csv.reader(source);header=next(reader);assert len(header)==114
                for row in reader:
                    episode=row[0];tick=int(row[1]);origin=float(row[2]);tau=float(row[3]);numeric=np.array(list(map(float,row[5:])));t=forecast_elapsed(origin,tau)
                    p,v,q,w=truth.profile_truth(profiles[episode],np.array([t]));body=np.array([.2*t,-.1*t,-5.]);velocity=np.array([.2,-.1,0.])
                    rotation=Rotation.from_quat(np.roll(numeric[9:13],-1));true_rotation=Rotation.from_quat(np.roll(q[0],-1));angular=(rotation.inv()*true_rotation).as_rotvec()
                    error=np.r_[p[0]-body-numeric[:3],v[0]-velocity-numeric[3:6],angular,w[0]-numeric[13:16]]
                    covariance=np.zeros((12,12));index=31
                    for i in range(12):
                        for j in range(i,12):covariance[i,j]=covariance[j,i]=numeric[index];index+=1
                    whitened=np.linalg.solve(np.linalg.cholesky(covariance),error);score=float(np.linalg.norm(whitened));assert math.isfinite(score)
                    norms=[float(np.linalg.norm(error[i:i+3]))for i in [0,3,6,9]];linear,quadratic=terms(covariance,numeric[9:13]);eligible=t<=protocol['task_budget_s']
                    writer.writerow([mode,episode,tick,origin,tau,int(eligible),score]+norms+error.tolist()+[linear,quadratic]);count+=1
                    if score>qdev:qdev=score;maximum_record=dict(mode=mode,episode=episode,tick=tick,tau=tau,score=score,inside_original_task=eligible,errors=norms)
                    if eligible:qdev_before_end=max(qdev_before_end,score)
                    summary=summaries.setdefault(episode,dict(points=0,maximum_errors=[0.]*4,maximum_score=0.))
                    summary['points']+=1;summary['maximum_score']=max(summary['maximum_score'],score);summary['maximum_errors']=[max(a,b)for a,b in zip(summary['maximum_errors'],norms)]
            print(json.dumps(dict(mode=mode,points_so_far=count,development_score_max=qdev)),flush=True)
        stream.flush();os.fsync(stream.fileno())
    assert count==4020+50946
    possible={episode:0 for episode in summaries};before={episode:0 for episode in summaries};best={episode:None for episode in summaries}
    with(target/'ideal_budgets.csv').open('x',newline='')as stream:
        writer=csv.writer(stream);writer.writerow(['mode','episode','tick','origin','tau','inside_original_task','development_scale','gap_budget','ideal_gap_possible','actual_window_qualified'])
        for row in csv.DictReader((target/'errors.csv').open()):
            episode=row['episode'];value=budget(qdev,float(row['linear_sigma']),float(row['quadratic_sigma']));yes=value<.005;eligible=row['inside_original_task']=='1'
            writer.writerow([row['mode'],episode,row['tick'],row['origin'],row['tau'],int(eligible),qdev,value,int(yes),0])
            if yes:possible[episode]+=1;before[episode]+=int(eligible)
            if best[episode]is None or value<best[episode]['gap_budget_m']:best[episode]=dict(mode=row['mode'],tick=int(row['tick']),tau=float(row['tau']),gap_budget_m=value,inside_original_task=eligible)
        stream.flush();os.fsync(stream.fileno())
    result=dict(evaluation_completed=True,points=count,q_dev=qdev,q_dev_before_task_end_diagnostic=qdev_before_end,maximum_score_record=maximum_record,summary_by_episode=summaries,
                ideal_possible_points=possible,ideal_possible_points_before_original_task_end=before,best_gap_budget_by_episode=best,calibrated=False,independent_probability_claim=False,
                q_dev_not_controller_input=True,GT_evaluation_only=True,all_evaluated_points_retained=True,not_a_continuous_window_certificate=True,
                elapsed_s=time.monotonic()-started,H_s=0,landing_success=None,actual_window_or_execution_qualified=False)
    with(target/'report.json').open('x')as stream:json.dump(result,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    print(json.dumps(result),flush=True)


if __name__=='__main__':main()

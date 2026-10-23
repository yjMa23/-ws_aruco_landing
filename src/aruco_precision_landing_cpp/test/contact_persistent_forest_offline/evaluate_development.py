"""Original development GT only after full math; no controller/model input or tuning."""
import argparse,csv,hashlib,importlib.util,json,lzma,os,sys
from fractions import Fraction as F
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parents[1];sys.path.insert(0,str(HERE/'contact_joint_continuous_offline'))
path=HERE/'contact_joint_continuous_offline/evaluate_development.py';loader=importlib.util.spec_from_file_location('qualified_continuous_development_gt',path);parent=importlib.util.module_from_spec(loader);loader.loader.exec_module(parent)
from verify_continuous import scalar

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1];assert load(r/'independent_report.json')['pass_math']
    protocol=load(r/'evaluation_protocol_before_execution.json')
    for name,h in protocol['sha256'].items():assert sha(root/name)==h,name
    assert sha(r/'evaluation_inputs/canonical_profiles.csv')==protocol['profiles_sha256'];profiles={v['episode']:v for v in csv.DictReader((r/'evaluation_inputs/canonical_profiles.csv').open())};assert len(profiles)==5 and all(v['split']=='development'for v in profiles.values());index=load(r/'inputs/prefixes.json');names=index['episode_names'];jobs={e:load(r/'inputs/prefixes'/(name+'_100.json'))for e,name in enumerate(names)};out=r/'development_evaluation';out.mkdir();counts={'all_ready_anchor_points':0,'snapshot_node_and_interior_points':0,'native_anchor_violations':0,'continuous_error_violations':0,'ball_violations':0,'ideal_foot_budget_violations':0,'ideal_false_safe':0};scenes={}
    with lzma.open(out/'errors.csv.xz','xt',preset=1,newline='')as target:
        writer=csv.writer(target);writer.writerow(['episode','tick','tau','category','inside_original_task']+[key+str(j)+'_d'+str(d)for key in ['truth','mean','lower','upper']for j in range(6)for d in range(3)]+['p_error','v_error','R_error','omega_error','alpha_error']+['ideal_foot_error'+str(j)for j in range(4)]+['ideal_gap_budget'])
        with lzma.open(r/'native_raw.jsonl.xz','rb')as data:
            for line in data:
                if b'"record":"frame"'not in line:continue
                frame=json.loads(line)
                if not frame['ready']:continue
                ep=frame['episode'];profile=profiles[names[ep]];curves=[a['curve']for a in frame['axes']];scene=scenes.setdefault(profile['scene'],{'ready_frames':0,'anchor_points':0,'snapshot_points':0});scene['ready_frames']+=1
                queries=[(F(tau),'anchor',k,None)for k,tau in enumerate([.05,.25,1.])]
                if frame['proof_snapshot']:
                    cells=frame['continuous']['cells'];queries += [(F(float(k/200)),'node',min(k,199),cells[min(k,199)])for k in range(201)];queries += [((F(c['start'])+F(c['end']))/2,'interior',k,c)for k,c in enumerate(cells)]
                for tau,category,k,cell in queries:
                    absolute=F(frame['origin'])+tau;truth=parent.truth(profile,absolute,jobs[ep]);mean=np.array([[float(v)for v in scalar(c,frame['origin'],tau)]for c in curves]);metrics,feet,alpha=parent.measure(mean,truth);budget=None
                    if category=='anchor':
                        lower=np.array([[a['lower'][d][k]for d in range(3)]for a in frame['axes']]);upper=np.array([[a['upper'][d][k]for d in range(3)]for a in frame['axes']]);counts['native_anchor_violations']+=int(np.any(truth<lower)or np.any(truth>upper));counts['all_ready_anchor_points']+=1;scene['anchor_points']+=1
                    else:
                        err_lo=np.array([[v[0]for v in a]for a in cell['axis_error']]);err_hi=np.array([[v[1]for v in a]for a in cell['axis_error']]);error=truth-mean;lower=mean+err_lo;upper=mean+err_hi;counts['continuous_error_violations']+=int(np.any(error<err_lo)or np.any(error>err_hi));counts['ball_violations']+=int(any(v>b for v,b in zip(metrics,cell['balls'])));budget=cell['ideal_gap_budget_m'];foot=max(map(abs,feet));counts['ideal_foot_budget_violations']+=int(foot>budget);counts['ideal_false_safe']+=int(cell['ideal_cell_sufficient']and foot>=.005);counts['snapshot_node_and_interior_points']+=1;scene['snapshot_points']+=1
                    writer.writerow([ep,frame['tick'],float(tau),category,int(absolute<=1030),*truth.flat,*mean.flat,*lower.flat,*upper.flat,*metrics,alpha,*feet,budget])
        target.flush()
    with(out/'errors.csv.xz').open('rb')as f:os.fsync(f.fileno())
    report={'GT_evaluation_only':True,'after_complete_math_pass':True,'counts':counts,'by_scene':scenes,'exact_stored_origin_plus_tau_clock':True,'not_actual_UAV_trajectory_control_contact_or_unseen':True,'ideal_aligned_body_for_foot_diagnostic_only':True,'H_s':0,'full_source_gate_pass':False}
    with(out/'report.json').open('x')as f:json.dump(report,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps(report),flush=True)
    if any(counts[k]for k in ['native_anchor_violations','continuous_error_violations','ball_violations','ideal_foot_budget_violations','ideal_false_safe']):raise SystemExit(1)
if __name__=='__main__':main()

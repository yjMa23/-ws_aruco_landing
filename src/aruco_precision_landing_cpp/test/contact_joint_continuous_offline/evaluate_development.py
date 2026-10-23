"""Exact-clock development GT only after complete mathematical verification."""
import argparse,csv,hashlib,importlib.util,json,lzma,math,os
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from verify_continuous import mf,scalar
path=Path(__file__).resolve().parents[1]/'contact_local_coefficient_offline/evaluate_development.py';loader=importlib.util.spec_from_file_location('qualified_GT_kinematics',path);parent=importlib.util.module_from_spec(loader);loader.loader.exec_module(parent)


def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def truth(profile,absolute,job):
    import mpmath as mp
    time=mf(F(absolute)-1000);value=np.zeros((6,3));scene=profile['scene']
    if scene in ['constant','combined']:
        for i,name in enumerate(['vx','vy','vz']):value[i,0]=float(mf(float(profile[name]))*time);value[i,1]=float(profile[name])
    for axis,name,active in [(2,'heave',['heave','combined']),(4,'roll',['rollpitch','combined']),(5,'pitch',['rollpitch','combined'])]:
        if scene in active:
            a,w,phase=[mf(float(profile[name+suffix]))for suffix in ['_amp','_freq','_phase']];angle=w*time+phase;value[axis]+=np.array([float(a*mp.sin(angle)),float(a*w*mp.cos(angle)),float(-a*w*w*mp.sin(angle))])
    for i in range(3):
        body=mf(job['first_body'][i])+mf(job['first_velocity'][i])*mf(F(absolute)-F(job['first_time']));value[i,0]=float(mf(value[i,0])-body);value[i,1]=float(mf(value[i,1])-mf(job['first_velocity'][i]))
    return value
def measure(mean,actual,point=None):
    assumed,omega,alpha=parent.motion(mean);real,true_omega,true_alpha=parent.motion(actual)
    if point is not None:assumed=Rotation.from_quat(np.roll(point['mean_rotation_wxyz'],-1)).as_matrix();omega=np.array(point['mean_omega_coasting_axes']);alpha=np.array(point['mean_alpha_coasting_axes'])
    metrics=[float(np.linalg.norm(mean[:3,0]-actual[:3,0])),float(np.linalg.norm(mean[:3,1]-actual[:3,1])),float(Rotation.from_matrix(assumed.T@real).magnitude()),float(np.linalg.norm(omega-true_omega))];feet=[]
    for x in [-.125,.125]:
        for y in [-.132,.132]:feet.append(float(real[:,2]@(mean[:3,0]-actual[:3,0]+assumed@np.array([x,y,.005]))-.005))
    return metrics,feet,float(np.linalg.norm(alpha-true_alpha))
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);r=parser.parse_args().run.resolve();root=r.parents[1]
    for name,digest in load(r/'evaluation_protocol_before_execution.json')['sha256'].items():assert sha(root/name)==digest,name
    assert load(r/'independent_report.json')['pass_'];profiles={row['episode']:row for row in csv.DictReader((r/'evaluation_inputs/canonical_profiles.csv').open())};assert len(profiles)==5 and all(p['split']=='development'for p in profiles.values());index=load(r/'development_index.json')['cases'];inputs=load(r/'inputs/index.json')['cases'];output=r/'development_evaluation';output.mkdir();count=violations=ball_violations=gap_violations=unsafe=0;minimum=float('inf');maximum=np.zeros((6,3));scenes={}
    with lzma.open(output/'errors.csv.xz','xt',preset=1,newline='')as f:
        writer=csv.writer(f);writer.writerow(['case','tau','location','cell','inside_original_task','ideal_cell_sufficient']+[key+str(i)+'_d'+str(j)for key in ['truth','mean','error','lower','upper']for i in range(6)for j in range(3)]+['position_error_m','velocity_error_mps','SO3_error_rad','omega_error_radps','alpha_error_radps2']+['foot'+str(i)+'_gap_error_m'for i in range(4)]+['cell_ideal_gap_budget_m'])
        for entry,input_entry in zip(index,inputs):
            assert entry['case']==input_entry['case'];snapshot=load(r/'inputs'/input_entry['file']);result=load(r/'cases'/entry['file']);profile=profiles[entry['episode']];summary=scenes.setdefault(profile['scene'],{'cases':0,'evaluated_points':0,'inside_task_ideal_cells':0,'best_inside_gap_budget_m':None});summary['cases']+=1;summary['inside_task_ideal_cells']+=sum(c['ideal_cell_sufficient']for c in result['cells'])
            values=[(F(p['tau']),'node',p['cell'],p)for p in result['forecast']]+[((F(c['start'])+F(c['end']))/2,'interior',c['index'],None)for c in result['cells']]
            for tau,location,cell_index,point in values:
                cell=result['cells'][cell_index];actual=truth(profile,F(snapshot['origin'])+tau,snapshot['job']);mean=np.array(point['native_mean_value_d1_d2'])if point is not None else np.array([[float(v)for v in scalar(c,snapshot['origin'],tau)]for c in result['curves']]);error=actual-mean;lower=np.array([[float(F(pair[0]))-2e-10 for pair in axis]for axis in cell['axis_error']]);upper=np.array([[float(F(pair[1]))+2e-10 for pair in axis]for axis in cell['axis_error']]);slack=np.minimum(error-lower,upper-error);metrics,feet,alpha=measure(mean,actual,point);foot=max(map(abs,feet));budget=cell['ideal_gap_budget_m'];count+=1;summary['evaluated_points']+=1;violations+=int(np.any(slack<0));ball_violations+=int(any(e>b for e,b in zip(metrics,cell['bounds'])));gap_violations+=int(foot>budget);unsafe+=int(cell['ideal_cell_sufficient']and foot>=.005);minimum=min(minimum,float(slack.min()));maximum=np.maximum(maximum,abs(error))
                if cell['inside_original_task']:summary['best_inside_gap_budget_m']=min(budget,summary['best_inside_gap_budget_m']if summary['best_inside_gap_budget_m']is not None else float('inf'))
                writer.writerow([entry['case'],float(tau),location,cell_index,int(cell['inside_original_task']),int(cell['ideal_cell_sufficient']),*actual.flat,*mean.flat,*error.flat,*lower.flat,*upper.flat,*metrics,alpha,*feet,budget])
            print(json.dumps({'case':entry['case'],'GT_points':401}),flush=True)
    with(output/'errors.csv.xz').open('rb')as f:os.fsync(f.fileno())
    assert count==8020;report={'evaluation_completed':True,'GT_evaluation_only':True,'exact_stored_origin_plus_tau_clock':True,'points':count,'native18_error_interval_violations':violations,'four_ball_violations':ball_violations,'whole_cell_ideal_gap_budget_violations':gap_violations,'ideal_cell_but_gap_outside5mm':unsafe,'maximum_abs_native_value_d1_d2_errors':maximum.tolist(),'minimum_expanded_error_slack_mixed_units':minimum,'summary_by_scene':scenes,'all_scenes_have_original_budget_ideal_cell':all(x['inside_task_ideal_cells']>0 for x in scenes.values()),'sampling_is_regression_not_continuous_proof':True,'H_s':0,'landing_success':None,'not_actual_UAV_or_contact_or_heldout':True,'full_source_gate_pass':False};
    with(output/'report.json').open('x')as f:json.dump(report,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    if violations or ball_violations or gap_violations or unsafe:raise SystemExit(1)


if __name__=='__main__':main()

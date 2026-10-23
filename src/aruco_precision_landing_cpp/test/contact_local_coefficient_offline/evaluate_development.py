"""Sealed-output development GT evaluation only; never imported by the source."""
import argparse,csv,hashlib,json,math,os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def save(path,value):
    with path.open('x')as f:json.dump(value,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def truth(profile,absolute,job):
    t=absolute-1000.;value=np.zeros((6,3));scene=profile['scene']
    if scene in ['constant','combined']:
        velocity=np.array([float(profile[k])for k in ['vx','vy','vz']]);value[:3,0]=t*velocity;value[:3,1]=velocity
    for axis,prefix,active in [(2,'heave',['heave','combined']),(4,'roll',['rollpitch','combined']),(5,'pitch',['rollpitch','combined'])]:
        if scene in active:
            a,w,p=[float(profile[prefix+k])for k in ['_amp','_freq','_phase']];value[axis]+=np.array([a*math.sin(w*t+p),a*w*math.cos(w*t+p),-a*w*w*math.sin(w*t+p)])
    value[:3,0]-=np.array(job['first_body'])+np.array(job['first_velocity'])*(absolute-job['first_time']);value[:3,1]-=np.array(job['first_velocity']);return value
def motion(value):
    yaw,roll,pitch=value[3:,0];yd,rd,pd=value[3:,1];ydd,rdd,pdd=value[3:,2];l=np.diag([1.,-1.,-1.]);rz=Rotation.from_euler('z',yaw).as_matrix();rx=Rotation.from_euler('x',roll).as_matrix();ry=Rotation.from_euler('y',pitch).as_matrix();z=np.array([0.,0.,1.]);a=rz[:,0];b=(rz@rx)[:,1];return l@rz@rx@ry,l@(yd*z+rd*a+pd*b),l@(ydd*z+rdd*a+pdd*b+rd*yd*np.cross(z,a)+pd*yd*np.cross(z,b)+pd*rd*np.cross(a,b))
def errors(point,actual):
    mean=np.array(point['native_mean_value_d1_d2']);lo=np.array(point['native_lower_value_d1_d2']);hi=np.array(point['native_upper_value_d1_d2']);assumed,omega,alpha=motion(mean);real,true_omega,true_alpha=motion(actual);feet=[]
    for x in [-.125,.125]:
        for y in [-.132,.132]:feet.append(float(real[:,2]@(mean[:3,0]-actual[:3,0]+assumed@np.array([x,y,.005]))-.005))
    metrics=[float(np.linalg.norm(mean[:3,0]-actual[:3,0])),float(np.linalg.norm(mean[:3,1]-actual[:3,1])),float(Rotation.from_matrix(assumed.T@real).magnitude()),float(np.linalg.norm(omega-true_omega))];return mean-actual,np.minimum(actual-lo,hi-actual),metrics,feet,float(np.linalg.norm(alpha-true_alpha))
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for name,digest in json.loads((r/'evaluation_protocol_before_execution.json').read_text())['sha256'].items():assert sha(root/name)==digest,name
    assert json.loads((r/'independent_report.json').read_text())['pass_'];index=json.loads((r/'development_index.json').read_text());profiles={x['episode']:x for x in csv.DictReader((root/'build/contact_retained_halfspace_20261019/evaluation_inputs/canonical_profiles.csv').open())};assert len(profiles)==5 and all(x['split']=='development'for x in profiles.values());output=r/'development_evaluation';output.mkdir();scenes={};count=inside=violations=ball_violations=foot_violations=unsafe=0;maximum=np.zeros((6,3));minimum=float('inf');max_foot=max_alpha=0.
    with(output/'errors.csv').open('x')as f:
        writer=csv.writer(f);writer.writerow(['episode','tick','origin','tau','inside_task','ideal_sufficient']+[kind+str(i)+'_d'+str(j)for kind in ['truth','mean','lower','upper','error','slack']for i in range(6)for j in range(3)]+['position_error_m','velocity_error_mps','attitude_error_rad','omega_error_radps','alpha_error_radps2']+['foot'+str(i)+'_error_m'for i in range(4)]+['ideal_gap_budget_m'])
        for entry in index['cases']:
            job=json.loads((r/'cases'/entry['case']/'input.json').read_text());profile=profiles[entry['episode']];summary=scenes.setdefault(profile['scene'],{'points':0,'inside_task_points':0,'ideal_sufficient_points':0,'minimum_inside_task_gap_budget_m':None,'max_position_error_m':0.,'max_velocity_error_mps':0.,'max_attitude_error_rad':0.,'max_omega_error_radps':0.,'max_alpha_error_radps2':0.,'max_ideal_foot_error_m':0.})
            for point in entry['forecasts']:
                actual=truth(profile,job['origin']+point['tau'],job);error,slack,metrics,feet,alpha=errors(point,actual);foot=max(map(abs,feet));budget=point['ideal_gap_budget_m'];count+=1;inside+=point['inside_original_task'];violations+=int(np.any(slack<0));ball_violations+=int(any(x>y for x,y in zip(metrics,point['conservative_state_balls'])));foot_violations+=int(foot>budget);unsafe+=int(point['ideal_point_sufficient']and foot>=.005);maximum=np.maximum(maximum,abs(error));minimum=min(minimum,float(np.min(slack)));max_foot=max(max_foot,foot);max_alpha=max(max_alpha,alpha);summary['points']+=1;summary['inside_task_points']+=point['inside_original_task'];summary['ideal_sufficient_points']+=point['ideal_point_sufficient']
                if point['inside_original_task']:summary['minimum_inside_task_gap_budget_m']=min(budget,summary['minimum_inside_task_gap_budget_m']if summary['minimum_inside_task_gap_budget_m']is not None else float('inf'))
                for key,value in zip(['max_position_error_m','max_velocity_error_mps','max_attitude_error_rad','max_omega_error_radps','max_alpha_error_radps2','max_ideal_foot_error_m'],metrics+[alpha,foot]):summary[key]=max(summary[key],value)
                writer.writerow([entry['episode'],entry['tick'],job['origin'],point['tau'],int(point['inside_original_task']),int(point['ideal_point_sufficient']),*actual.flat,*np.array(point['native_mean_value_d1_d2']).flat,*np.array(point['native_lower_value_d1_d2']).flat,*np.array(point['native_upper_value_d1_d2']).flat,*error.flat,*slack.flat,*metrics,alpha,*feet,budget])
        f.flush();os.fsync(f.fileno())
    assert count==60 and inside==45;report={'evaluation_completed':True,'GT_evaluation_only':True,'points':count,'inside_original_task_points':inside,'native_value_d1_d2_bound_violation_points':violations,'conservative_state_ball_violation_points':ball_violations,'ideal_foot_budget_violation_points':foot_violations,'ideal_sufficient_but_GT_gap_outside_points':unsafe,'maximum_abs_native_errors_value_d1_d2':maximum.tolist(),'minimum_native_containment_slack_mixed_units':minimum,'max_ideal_foot_error_m':max_foot,'max_alpha_error_radps2':max_alpha,'summary_by_scene':scenes,'all_scenes_original_budget_ideal_point':all(x['ideal_sufficient_points']>0 for x in scenes.values()),'H_s':0,'landing_success':None,'no_actual_UAV_or_plant_trajectory':True,'not_calibration_or_heldout':True,'development_full_source_gate_pass':False,'reason':'FINITE_NATIVE_DERIVATIVES_REFERENCE_ONLY; NO_CONTINUOUS_REACHABLE_WINDOW_BODY_EXECUTION_OR_REALTIME_QUALIFICATION'};save(output/'report.json',report);print(json.dumps(report),flush=True)
    if violations or ball_violations or foot_violations or unsafe:raise SystemExit(1)


if __name__=='__main__':main()

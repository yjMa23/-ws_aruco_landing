"""Development GT stays here; no model tuning or new calibration/test generation."""
import argparse,csv,hashlib,json,math,os
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
import numpy as np
from scipy.spatial.transform import Rotation
from verify_development import parameter_groups,predictions


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,v):
    with p.open('x')as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def exact_score(q,e):
    n=len(e);a=[[F(v)for v in row]for row in q];l=[[F(int(i==j))for j in range(n)]for i in range(n)];d=[]
    for j in range(n):
        d.append(a[j][j]-sum((l[j][k]**2*d[k]for k in range(j)),F(0)));assert d[-1]>0
        for i in range(j+1,n):l[i][j]=(a[i][j]-sum((l[i][k]*l[j][k]*d[k]for k in range(j)),F(0)))/d[j]
    y=[]
    for i in range(n):y.append(F(e[i])-sum((l[i][k]*y[k]for k in range(i)),F(0)))
    return sum((v*v/t for v,t in zip(y,d)),F(0))
def truth(profile,t,first):
    n=len(t);x=np.zeros((n,6,3));scene=profile['scene'];velocity=np.zeros(3)
    if scene in ['constant','combined']:velocity=np.array([float(profile[k])for k in ['vx','vy','vz']])
    coasting_time=t-(first['first_time']-1000.)
    x[:,:3,0]=t[:,None]*velocity-first['first_body']-coasting_time[:,None]*first['first_velocity'];x[:,:3,1]=velocity-first['first_velocity']
    for axis,prefix,allowed in [(2,'heave',['heave','combined']),(4,'roll',['rollpitch','combined']),(5,'pitch',['rollpitch','combined'])]:
        if scene in allowed:
            a,w,p=[float(profile[prefix+'_'+k])for k in ['amp','freq','phase']];x[:,axis,0]+=a*np.sin(w*t+p);x[:,axis,1]+=a*w*np.cos(w*t+p);x[:,axis,2]-=a*w*w*np.sin(w*t+p)
    r,p=x[:,4,0],x[:,5,0];rd,pd=x[:,4,1],x[:,5,1];cr,sr,cp,sp=np.cos(r),np.sin(r),np.cos(p),np.sin(p)
    rx=np.zeros((n,3,3));ry=np.zeros_like(rx);rx[:,0,0]=1;rx[:,1,1]=rx[:,2,2]=cr;rx[:,1,2]=-sr;rx[:,2,1]=sr;ry[:,0,0]=ry[:,2,2]=cp;ry[:,0,2]=sp;ry[:,2,0]=-sp;ry[:,1,1]=1
    rotation=np.diag([1.,-1.,-1.])@rx@ry;omega=np.column_stack((rd,-cr*pd,-sr*pd));return x,rotation,omega
def coefficients(profile,axis,first):
    scene=profile['scene'];velocity=0.
    if axis<3 and scene in ['constant','combined']:velocity=float(profile[['vx','vy','vz'][axis]])
    reference=F(first['reference'])-F(1000)
    a0=F(velocity)*reference-F(first['first_body'][axis])-F(first['first_velocity'][axis])*(F(first['reference'])-F(first['first_time']))if axis<3 else F(0);b=F(velocity)-F(first['first_velocity'][axis])if axis<3 else F(0);c=d=F(0);frequency=None
    prefix='heave'if axis==2 else 'roll'if axis==4 else 'pitch';allowed=['heave','combined']if axis==2 else ['rollpitch','combined']
    if axis in [2,4,5]and scene in allowed:
        amplitude,frequency,phase=[float(profile[prefix+'_'+k])for k in ['amp','freq','phase']]
        with mp.workdps(70):
            phase_at_reference=mp.mpf(phase)+mp.mpf(frequency)*mp.mpf(reference.numerator)/reference.denominator
            c=F(float(mp.mpf(amplitude)*mp.cos(phase_at_reference)));d=F(float(mp.mpf(amplitude)*mp.sin(phase_at_reference)))
        a0+=d
    return [a0,b,c,d],frequency
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();run=args.run.resolve();protocol=json.loads((run/'evaluation_protocol_before_execution.json').read_text())
    assert sha(run/'independent_report.json')==protocol['math_report_sha256']and json.loads((run/'independent_report.json').read_text())['pass_']
    for name,value in protocol['evaluation_source_sha256'].items():assert sha(Path(name))==value
    profiles={r['episode']:r for r in csv.DictReader(Path(protocol['profiles']).open())};assert len(profiles)==5 and all(p['split']=='development'for p in profiles.values());parameters=parameter_groups(run/'development_prefixes/parameters.csv')
    output=run/'development_evaluation';output.mkdir();hypotheses=0;max_score=F(0);hyp_bad=0
    with(output/'parameter_membership.csv').open('x',newline='')as f:
        writer=csv.writer(f);writer.writerow(['episode','tick','axis','leaf','true_frequency','active','inside_prior_box','exact_score_square','inside_ellipsoid'])
        for (episode,tick),axes in parameters.items():
            for axis,leaves in enumerate(axes):
                base,frequency=coefficients(profiles[episode],axis,leaves[0]);matches=leaves if frequency is None else [leaf for leaf in leaves if leaf['lo']<=frequency<=leaf['hi']];assert matches
                for leaf in matches:
                    physical=base.copy()
                    if leaf['harmonic']:
                        w=F(leaf['frequency'])if frequency is None else F(frequency);physical += [base[2]*(w-F(leaf['frequency'])),base[3]*(w-F(leaf['frequency']))]
                    else:physical += [F(0),F(0)]
                    theta=[]
                    for i,value in enumerate(physical):
                        if i==0:value-=F(leaf['offset'])
                        scale=F(leaf['scale'][i])*(F(leaf['radius'])if leaf['harmonic']and i>=4 else 1);theta.append(value/scale)
                    prior=all(abs(v)<=1 for v in theta);score=exact_score(leaf['shape'],[v-F(c)for v,c in zip(theta,leaf['center'])]);inside=bool(leaf['active'])and score<=1;max_score=max(max_score,score);hypotheses+=1;hyp_bad+=not(prior and inside)
                    writer.writerow([episode,tick,axis,leaf['index'],frequency,int(leaf['active']),int(prior),str(score),int(inside)])
        f.flush();os.fsync(f.fileno())
    summaries={};count=violations=0
    with(output/'errors.csv').open('x',newline='')as f:
        writer=csv.writer(f);writer.writerow(['mode','episode','tick','origin','tau','inside_original_task','position_error','velocity_error','rotation_error','omega_error','native_bound_min_margin','ideal_gap_budget','ideal_gap_possible','motion_valid'])
        for mode in ['development_prefixes','development_stream']:
            for episode,record in predictions(run/mode/'predictions.csv'):
                t=(record[:,1]+record[:,2])-1000.;first=parameters[episode,100][0][0];actual,rotation,omega=truth(profiles[episode],t,first);native=record[:,4:22].reshape(-1,6,3);bounds=record[:,22:58].reshape(-1,6,3,2)
                margin=np.minimum(actual-bounds[:,:,:,0],bounds[:,:,:,1]-actual).min(axis=(1,2));bad=margin<0;violations+=int(bad.sum());rhat=Rotation.from_quat(np.roll(record[:,67:71],-1,axis=1));rtrue=Rotation.from_matrix(rotation)
                errors=np.column_stack((np.linalg.norm(actual[:,:3,0]-record[:,58:61],axis=1),np.linalg.norm(actual[:,:3,1]-record[:,61:64],axis=1),np.linalg.norm((rhat.inv()*rtrue).as_rotvec(),axis=1),np.linalg.norm(omega-record[:,71:74],axis=1)))
                summary=summaries.setdefault(episode,{'points':0,'ideal_points_inside_task':0,'ideal_points_total':0,'bound_violations':0,'maximum_errors':[0.]*4,'best_gap_budget':math.inf,'mean_motion_valid_points':0})
                summary['points']+=len(record);summary['maximum_errors']=np.maximum(summary['maximum_errors'],errors.max(axis=0)).tolist();summary['bound_violations']+=int(bad.sum());summary['best_gap_budget']=min(summary['best_gap_budget'],float(record[:,77].min()));summary['ideal_points_total']+=int(record[:,78].sum());summary['ideal_points_inside_task']+=int(((record[:,1]+record[:,2]<=1030.)&(record[:,78]==1)).sum());summary['mean_motion_valid_points']+=int(record[:,3].sum())
                for row,e,m in zip(record,errors,margin):writer.writerow([mode,episode,int(row[0]),row[1],row[2],int(row[1]+row[2]<=1030.),*e.tolist(),m,row[77],int(row[78]),int(row[3])])
                count+=len(record);print(json.dumps({'mode':mode,'episode':episode,'points':count,'bound_violations':violations}),flush=True)
        f.flush();os.fsync(f.fileno())
    assert count==54966
    result={'evaluation_completed':True,'points':count,'true_parameter_hypotheses':hypotheses,'true_parameter_failures':hyp_bad,'maximum_exact_parameter_score_square':str(max_score),'native_bound_violations':violations,'summary_by_episode':summaries,'development_gate_pass':False,'reason':'NO_ORIGINAL_5MM_IDEAL_POINTS_AND_REALTIME_FAILURE','GT_evaluation_only':True,'new_calibration_test_generated':False,'not_physical_impossibility':True,'H_s':0,'landing_success':None}
    save(output/'report.json',result);print(json.dumps(result),flush=True)
    if hyp_bad or violations:raise RuntimeError('development truth containment failure preserved')


if __name__=='__main__':main()

"""Independent matrix/rational reader; imports no tested predictor or evaluator."""
import argparse,csv,hashlib,json,math,os
from fractions import Fraction as F
from pathlib import Path
import numpy as np


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def load(path):return json.loads(path.read_text())
def save(path,value):
    with path.open('x')as stream:
        json.dump(value,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
def multiply(a,b):
    w,x,y,z=a;v,i,j,k=b
    return [w*v-x*i-y*j-z*k,w*i+x*v+y*k-z*j,w*j-x*k+y*v+z*i,w*k+x*j-y*i+z*v]
def exact_normal(q):
    q=list(map(F,q));conjugate=[q[0],-q[1],-q[2],-q[3]]
    return [x/sum((v*v for v in q),F(0))for x in multiply(multiply(q,[F(0),F(0),F(0),F(1)]),conjugate)[1:]]
def required_square(matrix,error):
    n=len(error);a=[[F(v)for v in row]for row in matrix];e=list(map(F,error));l=[[F(int(i==j))for j in range(n)]for i in range(n)];d=[]
    for j in range(n):
        d.append(a[j][j]-sum((l[j][k]**2*d[k]for k in range(j)),F(0)));assert d[-1]>0
        for i in range(j+1,n):l[i][j]=(a[i][j]-sum((l[i][k]*l[j][k]*d[k]for k in range(j)),F(0)))/d[j]
    y=[]
    for i in range(n):y.append(e[i]-sum((l[i][k]*y[k]for k in range(i)),F(0)))
    return sum((v*v/t for v,t in zip(y,d)),F(0))
def exact_leverage(times,now):
    n=len(times);s1=sum(times,F(0));s2=sum((t*t for t in times),F(0));now=F(now)
    assert n>=20 and now>=max(times)
    return (s2-2*now*s1+n*now*now)/(n*s2-s1*s1)
def verify_down(value,stored):
    lower=float(stored);assert F(lower)<=value<F(math.nextafter(lower,math.inf));return lower
def prediction_rows(path):
    with path.open()as stream:
        rows=csv.reader(stream);header=next(rows);assert len(header)==114
        for row in rows:yield row,np.array(list(map(float,row[5:])))
def covariance(numeric):
    out=np.zeros((12,12));i,j=np.triu_indices(12);out[i,j]=numeric[31:];out[j,i]=numeric[31:];return out
def rotation(q):
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
def truth(profile,t):
    p=np.zeros(3);v=np.zeros(3);roll=pitch=rd=pd=0.
    if profile['scene']in ['constant','combined']:
        v=np.array([float(profile[k])for k in ['vx','vy','vz']]);p=t*v
    if profile['scene']in ['heave','combined']:
        a,f,s=[float(profile[k])for k in ['heave_amp','heave_freq','heave_phase']]
        p[2]+=a*math.sin(f*t+s);v[2]+=a*f*math.cos(f*t+s)
    if profile['scene']in ['rollpitch','combined']:
        a,f,s=[float(profile[k])for k in ['roll_amp','roll_freq','roll_phase']];roll=a*math.sin(f*t+s);rd=a*f*math.cos(f*t+s)
        a,f,s=[float(profile[k])for k in ['pitch_amp','pitch_freq','pitch_phase']];pitch=a*math.sin(f*t+s);pd=a*f*math.cos(f*t+s)
    cr,sr,cp,sp=math.cos(roll),math.sin(roll),math.cos(pitch),math.sin(pitch)
    rx=np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]]);ry=np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])
    drx=rd*np.array([[0,0,0],[0,-sr,-cr],[0,cr,-sr]]);dry=pd*np.array([[-sp,0,cp],[0,0,0],[-cp,0,-sp]])
    base=np.diag([1.,-1.,-1.]);r=base@rx@ry;dr=base@(drx@ry+rx@dry);skew=dr@r.T
    return p,v,r,np.array([skew[2,1],skew[0,2],skew[1,0]])
def independent_error(profile,row,x):
    t=(float(row[2])+float(row[3]))-1000.;p,v,r,w=truth(profile,t);relative=rotation(x[9:13]).T@r
    anti=np.array([relative[2,1]-relative[1,2],relative[0,2]-relative[2,0],relative[1,0]-relative[0,1]])/2
    sine=np.linalg.norm(anti);angle=math.atan2(sine,(np.trace(relative)-1)/2)
    angular=anti*(angle/sine)if sine>1e-15 else anti
    return np.r_[p-np.array([.2*t,-.1*t,-5.])-x[:3],v-np.array([.2,-.1,0.])-x[3:6],angular,w-x[13:16]]
def independent_terms(s,q):
    n=rotation(q)[:,2];linear=0.
    for a in [-.125,.125]:
        for b in [-.132,.132]:
            h=np.r_[-n,-b,a,0.];indices=[0,1,2,6,7,8];linear=max(linear,math.sqrt(h@s[np.ix_(indices,indices)]@h))
    tp=np.trace(s[:3,:3]);tr=np.trace(s[6:9,6:9]);arm=math.sqrt(.125**2+.132**2+.005**2)
    return linear,arm*tr/2+math.sqrt(tp*tr)
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();run=args.run.resolve();root=run.parents[1]
    protocol=load(run/'independent_evaluation_protocol.json')
    for name,value in protocol['sha256'].items():assert sha(root/name)==value
    source=load(run/'development_freeze.json')
    for name,value in source['sha256'].items():assert sha(run/name)==value
    evaluation=run/'development_evaluation_time_aligned';report=load(evaluation/'report.json');proof=load(run/'capture_exclusion/report.json')
    assert proof['scope']=='THIS_PROXY_ONLY_NOT_OBSERVATIONAL_IMPOSSIBILITY'and report['H_s']==0
    profiles={r['episode']:r for r in csv.DictReader(Path(load(run/'evaluation_protocol_before_implementation.json')['evaluation_profiles']).open())}
    assert len(profiles)==5 and all(p['split']=='development'for p in profiles.values())
    witness=proof['scale_witness'];e=[float(witness['e'+str(i)])for i in range(12)];q2=required_square(proof['scale_witness_matrix'],e)
    assert str(q2)==proof['exact_required_scale_square']and F(report['q_dev'])**2>=q2
    threshold=F(.005)**2;sigma2=min(F(.01)**2,F(.01*.01));assert str(threshold)==proof['gap_threshold_square']and str(sigma2)==proof['sigma_floor_square']
    histories={};generations={};origin_rows=iter(csv.DictReader((run/'capture_exclusion/origin_lower_bounds.csv').open()));origins=0;excluded_origins=0
    for row in csv.DictReader((run/'development_stream/journal.csv').open()):
        episode=row['episode'];generation=int(row['generation']);history=histories.setdefault(episode,[])
        if generations.get(episode,generation)!=generation:history.clear()
        generations[episode]=generation
        if row['available']=='1':
            history.append(F(float(row['origin'])))
            while len(history)>601 or history[-1]-history[0]>30:history.pop(0)
        assert len(history)==int(row['samples'])
        if row['prediction_valid']!='1':continue
        stored=next(origin_rows);assert [stored[k]for k in ['episode','tick','origin','samples']]==[row[k]for k in ['episode','tick','origin','samples']]
        value=q2*sigma2*exact_leverage(history,float(row['origin']));lower=verify_down(value,stored['projected_square_lower']);excluded=F(lower)>threshold
        assert int(stored['excluded_in_exact_proxy_definition'])==excluded;origins+=1;excluded_origins+=excluded
    assert next(origin_rows,None)is None
    errors=iter(csv.DictReader((evaluation/'errors.csv').open()));budgets=iter(csv.DictReader((evaluation/'ideal_budgets.csv').open()));bounds=iter(csv.DictReader((run/'capture_exclusion/point_lower_bounds.csv').open()))
    count=eligible_count=excluded_count=eligible_excluded=0;max_error=max_score=max_terms=0.;qmax=0.;before_max=0.;best={};witness_seen=False
    for mode in ['development_prefixes','development_stream']:
        for row,x in prediction_rows(run/mode/'predictions.csv'):
            er=next(errors);br=next(budgets);pr=next(bounds);identity=[mode,row[0],int(row[1]),float(row[2]),float(row[3])]
            for stored in [er,br,pr]:assert [stored['mode'],stored['episode'],int(stored['tick']),float(stored['origin']),float(stored['tau'])]==identity
            s=covariance(x);error=independent_error(profiles[row[0]],row,x);recorded=np.array([float(er['e'+str(i)])for i in range(12)])
            difference=float(np.max(np.abs(error-recorded)));max_error=max(max_error,difference);assert difference<=2e-12
            values,vectors=np.linalg.eigh(s);assert values.min()>0;score=float(np.sqrt(np.sum((vectors.T@error)**2/values)))
            stored_score=float(er['score']);difference=abs(score-stored_score)/max(1.,stored_score);max_score=max(max_score,difference);assert difference<=2e-6
            for i,key in zip([0,3,6,9],['position_error','velocity_error','rotation_error','omega_error']):assert abs(float(er[key])-np.linalg.norm(error[i:i+3]))<=2e-12
            linear,quadratic=independent_terms(s,x[9:13])
            for actual,key in [(linear,'linear_sigma'),(quadratic,'quadratic_sigma')]:
                difference=abs(actual-float(er[key]));max_terms=max(max_terms,difference);assert difference<=2e-14+2e-12*abs(actual)
            scale=F(report['q_dev']);exact=scale*F(float(er['linear_sigma']))+scale**2*F(float(er['quadratic_sigma']));stored_budget=float(br['gap_budget'])
            assert F(math.nextafter(stored_budget,-math.inf))<exact<=F(stored_budget)
            eligible=float(row[2])+float(row[3])<=1030.;assert int(er['inside_original_task'])==int(br['inside_original_task'])==int(pr['inside_original_task'])==eligible
            assert float(br['development_scale'])==report['q_dev']and int(br['actual_window_qualified'])==0 and int(br['ideal_gap_possible'])==(stored_budget<.005)
            assert np.count_nonzero(s[:3,6:9])==0;n=exact_normal(x[9:13]);value=q2*sum((n[i]*F(s[i,j])*n[j]for i in range(3)for j in range(3)),F(0))
            lower=verify_down(value,pr['projected_square_lower']);excluded=F(lower)>threshold;assert int(pr['certified_proxy_empty'])==excluded
            count+=1;eligible_count+=eligible;excluded_count+=excluded;eligible_excluded+=eligible and excluded;qmax=max(qmax,stored_score)
            if eligible:before_max=max(before_max,stored_score)
            best[row[0]]=min(best.get(row[0],math.inf),stored_budget)
            if [mode,row[0],row[1],float(row[3])]==[witness['mode'],witness['episode'],witness['tick'],float(witness['tau'])]:
                assert np.array_equal(s,np.array(proof['scale_witness_matrix']))and np.array_equal(recorded,np.array(e));witness_seen=True
        print(json.dumps(dict(mode=mode,checked_points=count)),flush=True)
    assert all(next(rows,None)is None for rows in [errors,budgets,bounds])and witness_seen
    assert qmax==report['q_dev']and before_max==report['q_dev_before_task_end_diagnostic']
    assert origins==proof['valid_origins']==2426 and excluded_origins==proof['origins_excluded_in_exact_proxy_definition']
    assert count==proof['exported_points']==54966 and excluded_count==proof['actual_point_proxy_exclusions']
    assert eligible_count==proof['points_inside_original_task']and eligible_excluded==proof['excluded_points_inside_original_task']
    for episode,value in best.items():assert value==report['best_gap_budget_by_episode'][episode]['gap_budget_m']
    result=dict(pass_=True,points=count,valid_origins=origins,origins_excluded=excluded_origins,points_excluded=excluded_count,points_inside_task=eligible_count,maximum_error_difference=max_error,maximum_score_relative_difference=max_score,maximum_support_difference=max_terms,exact_witness_LDLT=True,exact_normal_Hamilton=True,exact_raw_moment_leverage=True,GT_evaluation_only=True,H_s=0,landing_success=None,source_sha256=protocol['sha256'])
    save(args.output,result);print(json.dumps({k:v for k,v in result.items()if k!='source_sha256'}),flush=True)


if __name__=='__main__':main()

"""No tested module/optimizer: reconstruct trees, exact duals, 70-digit bases and GT errors."""
from __future__ import annotations
import argparse,csv,hashlib,importlib.util,json,math,os
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
import numpy as np
from scipy.spatial.transform import Rotation
mp.mp.dps=70
BOX=((1000.,2.),(1000.,2.),(1000.,2.,1.,1.),(1.,3.,.35,.35),(1.,3.,.35,.35))
TAUS=(.05,.25,1.)

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):return json.loads(p.read_text())
def exact(a,b,box,pairs,c=None):
    assert len({i for i,_ in pairs})==len(pairs)
    weights={i:F(v)for i,v in pairs};assert all(0<=i<len(b)and v>=0 for i,v in weights.items())
    if c is None:
        norm=sum(weights.values(),F(0));assert norm>0;weights={i:v/norm for i,v in weights.items()}
    d=[sum((v*F(float(a[i,j]))for i,v in weights.items()),F(0))for j in range(len(box))]
    rhs=sum((v*F(float(b[i]))for i,v in weights.items()),F(0))
    if c is None:return -rhs-sum((F(B)*abs(v)for B,v in zip(box,d)),F(0))
    return rhs+sum((F(B)*abs(F(float(x))-v)for B,x,v in zip(box,c,d)),F(0))

def design(s,w,derivative=0):
    s=np.asarray(s);one=np.ones_like(s);zero=np.zeros_like(s)
    if w is None:return np.stack((one,s)if derivative==0 else (zero,one if derivative==1 else zero),axis=-1)
    sn,cs=np.sin(w*s),np.cos(w*s)
    return np.stack((one,s,sn,cs)if derivative==0 else
                    (zero,one,w*cs,-w*sn)if derivative==1 else (zero,zero,-w*w*sn,-w*w*cs),axis=-1)

def check_basis(s,w,matrix,derivative,maximum):
    if w is None:return maximum
    for x,row in zip(np.atleast_1d(s),np.atleast_2d(matrix)):
        z=mp.mpf(float(w))*mp.mpf(float(x));sn,cs=mp.sin(z),mp.cos(z)
        expected=[1,mp.mpf(float(x)),sn,cs]if derivative==0 else [0,1,mp.mpf(w)*cs,-mp.mpf(w)*sn]if derivative==1 else [0,0,-mp.mpf(w)**2*sn,-mp.mpf(w)**2*cs]
        maximum=max(maximum,max(float(abs(mp.mpf(float(v))-e))for v,e in zip(row,expected)))
    assert maximum<2e-12,'basis arithmetic exceeds declared 2e-10 measurement padding'
    return maximum

def channel_replay(times,values,origin,c,maximum):
    i=c['channel'];box=BOX[i];amplitude=box[-1]if i>=2 else 0.;ref=(times[0]+times[-1])*.5
    assert ref==c['reference'];noise=c['noise'];pending=[(None,0)]if i<2 else [((.1,3.),0)]
    low=np.full((3,3),np.inf);high=-low.copy();leaves=[]
    for n,node in enumerate(c['nodes']):
        interval,depth=pending.pop();assert node['interval']==(None if interval is None else list(interval))and node['depth']==depth
        w=None if interval is None else sum(interval)*.5;half=0. if interval is None else (interval[1]-interval[0])*.5
        s=np.array(times)-ref;x=design(s,w);maximum=check_basis(s,w,x,0,maximum)
        a=np.concatenate((x,-x));tolerance=noise+amplitude*half*np.abs(s)+2e-10
        b=np.concatenate((np.array(values)+tolerance,-np.array(values)+tolerance))
        kind=node['kind']
        if kind=='EXACT_DUAL_PRUNED':
            lb=exact(a,b,box,node['dual']);assert lb>F(1e-10)and F(node['lower'])<=lb
        elif kind=='SPLIT':
            assert interval is not None and depth<15;mid=sum(interval)*.5
            pending.extend([((mid,interval[1]),depth+1),((interval[0],mid),depth+1)])
        else:
            assert kind=='RETAINED_LEAF'and(interval is None or depth==15);leaves.append(n)
            assert len(node['coefficient'])==len(box)and all(abs(v)<=B+1e-8 for v,B in zip(node['coefficient'],box))
            assert len(node['support'])==9
            for k,p in enumerate(node['support']):
                derivative=k//3;h=k%3;assert p['derivative']==derivative and p['horizon']==TAUS[h]
                future=origin+TAUS[h]-ref;objective=design(future,w,derivative)
                maximum=check_basis([future],w,objective,derivative,maximum)
                pad=amplitude*half*([abs(future),1.+3.*abs(future),6.+9.*abs(future)][derivative])+2e-10
                neg=exact(a,b,box,p['dual'][0],-objective)+F(pad)
                pos=exact(a,b,box,p['dual'][1],objective)+F(pad)
                assert F(-p['lower'])>=neg and F(p['upper'])>=pos
                assert float(F(-p['lower'])-neg)<1e-10 and float(F(p['upper'])-pos)<1e-10
                low[derivative,h]=min(low[derivative,h],p['lower']);high[derivative,h]=max(high[derivative,h],p['upper'])
    assert pending==[(None if v[0]is None else tuple(v[0]),v[1])for v in c['frontier']]
    if not c['complete']:
        assert pending or not leaves
        assert c['reason']==('BUDGET_EXHAUSTED'if pending else 'EMPTY_MODEL_CLASS')
        return maximum
    assert not pending and leaves==c['leaves']
    np.testing.assert_array_equal(low,c['lower']);np.testing.assert_array_equal(high,c['upper'])
    nominal=c['nominal'];choice=min((c['nodes'][j]for j in leaves),key=lambda x:x['phase_value'])
    assert nominal['coefficient']==choice['coefficient']and nominal['phase_value']==choice['phase_value']
    for derivative in range(3):
        values=[float(design(origin+t-ref,nominal['frequency'],derivative)@nominal['coefficient'])for t in TAUS]
        np.testing.assert_allclose(values,c['mean'][derivative],atol=1e-12,rtol=0)
    return maximum

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    run=args.run.resolve();protocol=load(run/'protocol_pose_order_corrected.json');index=load(run/'development_index.json')
    assert index['operational_pass']and len(index['cases'])==20
    actual=lambda p:run/'inputs'/Path(p).name if (run/'inputs'/Path(p).name).is_file()else Path(p)
    for name,expected in protocol['inputs'].items():assert sha(actual(name))==expected
    obs=next(actual(p)for p in protocol['inputs']if Path(p).name=='observations.csv')
    met=next(actual(p)for p in protocol['inputs']if Path(p).name=='frame_meta.csv')
    rows=list(csv.DictReader(obs.open()));meta={(v['episode'],int(v['tick'])):v for v in csv.DictReader(met.open())}
    profiles={v['episode']:v for v in csv.DictReader((run/'inputs/canonical_profiles.csv').open())}
    truth_file=run/'reader_truth.py'
    spec=importlib.util.spec_from_file_location('independent_truth',truth_file);truth=importlib.util.module_from_spec(spec);spec.loader.exec_module(truth)
    maximum=0.;results=[];nodes=0;all_inside=True
    for entry in index['cases']:
        directory=run/'cases'/Path(entry['directory']).name;record=load(directory/'result.json');job=load(directory/'input.json')
        assert sha(directory/'result.json')==entry['result_sha256']and sha(directory/'input.json')==record['input_sha256']
        prefix=[v for v in rows if v['episode']==entry['episode']and int(v['tick'])<=entry['tick']]
        assert len(prefix)==entry['tick']+1 and job['times'][-1]<=record['origin']
        accepted=[v for v in prefix if int(meta[v['episode'],int(v['tick'])]['status'])in [0,1,2]]
        times=[float(v['time_s'])-1000. for v in accepted];assert job['times']==times
        positions=np.array([[float(v['rel_p'+a])+float(v['uav_p'+a])for a in 'xyz']for v in accepted])
        quats=np.array([[float(v[k])for k in ['qx','qy','qz','qw']]for v in accepted])
        relative=(Rotation.from_quat([1.,0.,0.,0.]).inv()*Rotation.from_quat(quats)).as_matrix()
        eulers=np.column_stack((np.arctan2(-relative[:,1,2],relative[:,2,2]),np.arcsin(relative[:,0,2])))
        observed=np.column_stack((positions,eulers));np.testing.assert_allclose(np.array(job['values']).T,observed,atol=3e-15,rtol=0)
        actual_meta=meta[entry['episode'],entry['tick']];assert record['raw_supported']==(int(actual_meta['supported'])==1)
        row=dict(episode=entry['episode'],tick=entry['tick'],supported=record['raw_supported'],complete=record['complete'],elapsed_s=record['elapsed_s'])
        if not record['raw_supported']:
            assert record['reason']=='RAW_SOURCE_UNSUPPORTED'and record['forecast']is None;results.append(row);continue
        for column,c in zip(job['values'],record['channels']):
            maximum=channel_replay(times,column,record['origin'],c,maximum);nodes+=len(c['nodes'])
        if not record['complete']:
            assert record['forecast']is None;results.append(row);continue
        p=profiles[entry['episode']]
        assert all(abs(float(p[key]))<=1. for key in ['heave_amp'])and all(abs(float(p[key]))<=.35 for key in ['roll_amp','pitch_amp'])
        assert all(float(p[amp])==0. or .1<=float(p[freq])<=3. for amp,freq in [('heave_amp','heave_freq'),('roll_amp','roll_freq'),('pitch_amp','pitch_freq')])
        gt_p,gt_v,gt_q,gt_w=truth.profile_truth(p,np.array([record['origin']+t for t in TAUS]))
        errors=[]
        for k,forecast in enumerate(record['forecast']):
            cs=record['channels'];means=np.array([c['mean']for c in cs]);lo=np.array([c['lower']for c in cs]);hi=np.array([c['upper']for c in cs])
            radius=np.maximum(np.abs(lo[:,:,k]-means[:,:,k]),np.abs(hi[:,:,k]-means[:,:,k]))
            expected=[np.linalg.norm(radius[:3,0]),np.linalg.norm(radius[:3,1]),sum(radius[3:,0]),radius[3,1]+radius[4,1]+abs(means[4,1,k])*radius[3,0]]
            np.testing.assert_allclose(forecast['bounds'],expected,atol=1e-12,rtol=0)
            err=[np.linalg.norm(np.array(forecast['p'])-gt_p[k]),np.linalg.norm(np.array(forecast['v'])-gt_v[k]),
                 (Rotation.from_quat(np.roll(forecast['q'],-1)).inv()*Rotation.from_quat(np.roll(gt_q[k],-1))).magnitude(),
                 np.linalg.norm(np.array(forecast['w'])-gt_w[k])]
            inside=all(float(e)<=float(b)for e,b in zip(err,forecast['bounds']));all_inside=all_inside and inside
            errors.append(dict(tau=forecast['tau'],errors=list(map(float,err)),bounds=forecast['bounds'],inside=inside))
        row['truth']=errors;row['position_50ms_within_original_5mm']=record['forecast'][0]['bounds'][0]<=.005
        results.append(row)
    scene_pass={name:any(v.get('position_50ms_within_original_5mm',False)for v in results if name in v['episode'])for name in ['static','constant','heave','rollpitch','combined']}
    costs=np.array([r['elapsed_s']for r in results if r['supported']])
    report=dict(pass_=all_inside,independent_tree_dual_and_basis_verified=True,cases=results,nodes=nodes,maximum_basis_error=maximum,
        scene_5mm_gate=scene_pass,development_continue_gate=all_inside and all(scene_pass.values()),
        model_math_wall_s=dict(mean=float(np.mean(costs)),P95=float(np.quantile(costs,.95)),P99=float(np.quantile(costs,.99)),max=float(np.max(costs)),deadline_50ms_misses=int(sum(costs>.05))),
        timing_scope='Per-case model math and certificates under four-process contention; excludes inputs, image frontend, control, plant, result file serialization; no cycle/WCET claim.',
        H_s=0,GOAL='ACTIVE',reader_sha256=sha(Path(__file__)))
    with args.output.open('x')as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    assert all_inside,'a true trajectory left the conditional set; no model retuning/replacement'
    print(json.dumps({k:v for k,v in report.items()if k not in ['cases']}),flush=True)

if __name__=='__main__':main()

"""Independent interval coverage, rational duals, 70-digit arithmetic and GT reader."""
import argparse,csv,hashlib,importlib.util,json,lzma,math,os,time
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
import numpy as np
from scipy.spatial.transform import Rotation
from independent_replay import BOX,TAUS,channel_replay,design,exact
mp.mp.dps=70


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def load(path):return json.loads(path.read_text())
def up(q):
    value=float(q)
    return float(np.nextafter(value,math.inf)) if F(value)<q else value
def rows(s,w,j):
    s=np.asarray(s);sn,cs=np.sin(w*s),np.cos(w*s)
    e=[s*cs,cs-w*s*sn,-2*w*sn-w*w*s*cs][j]
    h=[-s*sn,-sn-w*s*cs,-2*w*cs+w*w*s*sn][j]
    return np.concatenate((design(s,w,j),np.stack((e,h),axis=-1)),axis=-1)
def rem(s,radius,amplitude,j):
    s=abs(F(s));factor=(s*s,2*s+3*s*s,2+12*s+9*s*s)[j]
    return F(amplitude)*F(radius)**2*factor/2


def arithmetic_errors(float_s,exact_s,w,j):
    matrix=rows(float_s,w,j);maximum=np.zeros(6);mw=mp.mpf(w)
    for s,row in zip(exact_s,np.atleast_2d(matrix)):
        ms=mp.mpf(s.numerator)/s.denominator;phase=mw*ms+j*mp.pi/2
        sn,cs=mp.sin(phase),mp.cos(phase)
        first=0 if j==0 else j*mw**(j-1)
        expected=[1 if j==0 else 0,ms if j==0 else 1 if j==1 else 0,
                  mw**j*sn,mw**j*cs,first*sn+mw**j*ms*cs,first*cs-mw**j*ms*sn]
        for k,(value,truth)in enumerate(zip(row,expected)):
            error=float(abs(mp.mpf(float(value))-truth))
            maximum[k]=max(maximum[k],np.nextafter(error,math.inf))
    return maximum


def verify_channel(job,c,cache=None):
    channel=c['channel'];times=job['times'];origin=job['origin'];values=job['values'][channel]
    if channel<2:return channel_replay(times,values,origin,c,0.)
    if cache is None:cache={}
    reference=(times[0]+times[-1])/2;assert reference==c['reference']
    amplitude=BOX[channel][-1];noise=job['noise'][channel];assert c['noise']==noise
    exact_times=[F(t)-F(reference)for t in times];s=np.array(times)-reference
    maximum_s=max([abs(t)for t in exact_times]+[abs(F(origin)+F(tau)-F(reference))for tau in TAUS])
    pending=[((.1,3.),0)];leaves=[];low=np.full((3,3),np.inf);high=-low.copy();maximum=0.
    for n,node in enumerate(c['nodes']):
        interval,depth=pending.pop();assert node['interval']==list(interval)and node['depth']==depth
        center=sum(interval)/2;radius=up(max(F(center)-F(interval[0]),F(interval[1])-F(center)))
        assert node['center']==center and node['radius']==radius
        extra=up(F(amplitude)*F(radius));box=BOX[channel]+(extra,extra)
        key=('history',center)
        if key not in cache:cache[key]=arithmetic_errors(s,exact_times,center,0)
        maximum=max(maximum,float(np.dot(cache[key],box)));assert maximum<2e-10
        x=rows(s,center,0);a=np.r_[x,-x]
        tolerance=[F(noise)+rem(t,radius,amplitude,0)+F(2e-10)for t in exact_times]
        b=np.array([up(F(v)+e)for v,e in zip(values,tolerance)]+[up(-F(v)+e)for v,e in zip(values,tolerance)])
        for event in node.get('numerical_events',[]):
            assert event['first_status']==4 and event['replacement_method']=='highs-ipm'and event['replacement_status']==0
            if event['stage']=='phase1':np.testing.assert_array_equal(event['c'],np.r_[np.zeros(6),1.])
            elif event['stage']=='nominal_phase1':np.testing.assert_array_equal(event['c'],np.r_[np.zeros(4),1.])
            else:
                assert event['stage']=='support'
                objectives=[sign*rows(origin+tau-reference,center,j)for j in range(3)for tau in TAUS for sign in [-1.,1.]]
                assert any(np.array_equal(event['c'],objective)for objective in objectives)
        kind=node['kind'];resolution=rem(maximum_s,radius,amplitude,0)<=F(noise)/64
        if kind=='EXACT_DUAL_PRUNED':
            lower=exact(a,b,box,node['dual']);assert lower>F(1e-10)and F(node['lower'])<=lower
        elif kind=='SPLIT':
            assert not resolution and depth<15
            pending.extend([((center,interval[1]),depth+1),((interval[0],center),depth+1)])
        else:
            assert kind=='OUTER_LEAF'and len(node['support'])==9
            assert node['stop']==('NOISE_RESOLUTION'if resolution else'MAX_DEPTH')
            assert resolution or depth==15
            leaves.append(n)
            nominal=node['nominal'];assert nominal['frequency']==center
            assert len(nominal['coefficient'])==4 and all(abs(v)<=B+1e-8 for v,B in zip(nominal['coefficient'],BOX[channel]))
            for k,proof in enumerate(node['support']):
                derivative=k//3;h=k%3;assert proof['derivative']==derivative and proof['horizon']==TAUS[h]
                future=origin+TAUS[h]-reference;exact_future=F(origin)+F(TAUS[h])-F(reference)
                key=('future',center,derivative,h)
                if key not in cache:cache[key]=arithmetic_errors([future],[exact_future],center,derivative)
                maximum=max(maximum,float(np.dot(cache[key],box)));assert maximum<2e-10
                objective=rows(future,center,derivative);pad=rem(exact_future,radius,amplitude,derivative)+F(2e-10)
                neg=exact(a,b,box,proof['dual'][0],-objective)+pad
                pos=exact(a,b,box,proof['dual'][1],objective)+pad
                assert F(-proof['lower'])>=neg and F(proof['upper'])>=pos
                assert F(-proof['lower'])-neg<F(1e-10)and F(proof['upper'])-pos<F(1e-10)
                low[derivative,h]=min(low[derivative,h],proof['lower']);high[derivative,h]=max(high[derivative,h],proof['upper'])
    assert pending==[(tuple(item[0]),item[1])for item in c['frontier']]
    assert leaves==c['leaves']and c['resolution_noise_fraction']==[1,64]
    if not c['complete']:
        assert c['reason']==('BUDGET_EXHAUSTED'if pending else'EMPTY_MODEL_CLASS')
        return maximum
    assert not pending and leaves
    np.testing.assert_array_equal(low,c['lower']);np.testing.assert_array_equal(high,c['upper'])
    choice=min((c['nodes'][i]['nominal']for i in leaves),key=lambda row:row['phase_value'])
    assert c['nominal']==choice
    for j in range(3):
        expected=[float(design(origin+tau-reference,choice['frequency'],j)@choice['coefficient'])for tau in TAUS]
        np.testing.assert_allclose(expected,c['mean'][j],atol=1e-12,rtol=0)
    return maximum


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();run=args.run.resolve()
    freeze=load(run/'prediction_freeze.json')
    for filename,expected in freeze['sha256'].items():assert sha(run/filename)==expected
    for filename,expected in load(run/'implementation_freeze.json')['source_sha256'].items():
        assert sha(run.parents[1]/filename)==expected
    profiles={row['episode']:row for row in csv.DictReader((run/'evaluation/canonical_profiles.csv').open())}
    spec=importlib.util.spec_from_file_location('frozen_independent_truth',run/'evaluation/reader_truth.py')
    truth=importlib.util.module_from_spec(spec);spec.loader.exec_module(truth)
    index=load(run/'development/index.json');assert len(index['cases'])==20
    results=[];maximum=0.;nodes=0;all_inside=True;started=time.monotonic()
    for entry in index['cases']:
        directory=run/'development'/entry['case'];job=load(directory/'input.json');record=load(directory/'result.json')
        assert sha(directory/'input.json')==record['input_sha256']and sha(directory/'result.json')==entry['result_sha256']
        row=dict(case=entry['case'],complete=record['complete'],operational_pass=record['operational_pass'],math_s=record['math_s'])
        channels=[];cache={}
        for item in record['channels']:
            path=directory/item['file'];assert sha(path)==item['sha256']
            with lzma.open(path,'rt')as stream:c=json.load(stream)
            maximum=max(maximum,verify_channel(job,c,cache));nodes+=len(c['nodes']);channels.append(c)
        if not record['complete']:
            assert record['forecast']is None;row['reason']=record['reason'];results.append(row);continue
        assert len(channels)==5
        profile=profiles[job['episode']]
        for amp,freq,limit in [('heave_amp','heave_freq',1.),('roll_amp','roll_freq',.35),('pitch_amp','pitch_freq',.35)]:
            assert abs(float(profile[amp]))<=limit
            assert float(profile[amp])==0. or .1<=float(profile[freq])<=3.
        gp,gv,gq,gw=truth.profile_truth(profile,np.array([job['origin']+tau for tau in TAUS]))
        errors=[]
        for k,forecast in enumerate(record['forecast']):
            means=np.array([c['mean']for c in channels]);lo=np.array([c['lower']for c in channels]);hi=np.array([c['upper']for c in channels])
            radius=np.maximum(np.abs(lo[:,:,k]-means[:,:,k]),np.abs(hi[:,:,k]-means[:,:,k]))
            expected=[np.linalg.norm(radius[:3,0]),np.linalg.norm(radius[:3,1]),sum(radius[3:,0]),radius[3,1]+radius[4,1]+abs(means[4,1,k])*radius[3,0]]
            np.testing.assert_allclose(forecast['bounds'],expected,atol=1e-12,rtol=0)
            err=[np.linalg.norm(np.array(forecast['p'])-gp[k]),np.linalg.norm(np.array(forecast['v'])-gv[k]),
                 (Rotation.from_quat(np.roll(forecast['q'],-1)).inv()*Rotation.from_quat(np.roll(gq[k],-1))).magnitude(),
                 np.linalg.norm(np.array(forecast['w'])-gw[k])]
            inside=all(float(e)<=float(b)for e,b in zip(err,expected));all_inside=all_inside and inside
            errors.append(dict(tau=TAUS[k],errors=list(map(float,err)),bounds=forecast['bounds'],inside=inside))
        row.update(truth=errors,position_50ms_within_original_5mm=record['forecast'][0]['bounds'][0]<=.005)
        results.append(row);print(json.dumps(dict(case=row['case'],verified=True,elapsed_s=time.monotonic()-started)),flush=True)
    scene_pass={scene:any(row.get('position_50ms_within_original_5mm',False)for row in results if '_'+scene+'_'in row['case'])for scene in ['static','constant','heave','rollpitch','combined']}
    costs=np.array([row['math_s']for row in results]);complete=all(row['complete']for row in results)
    report=dict(pass_=all_inside,complete_20=complete,cases=results,nodes=nodes,maximum_weighted_arithmetic_error=maximum,
                scene_5mm_gate=scene_pass,development_continue_gate=complete and all_inside and all(scene_pass.values()),
                model_math_s=dict(mean=float(costs.mean()),P95=float(np.quantile(costs,.95)),P99=float(np.quantile(costs,.99)),max=float(costs.max()),deadline_50ms_misses=int(sum(costs>.05))),
                timing_scope='Four-process development model math; excludes input loading, channel serialization, image frontend, controller, plant; not a cycle/WCET claim.',H_s=0,landing_success=None)
    with args.output.open('x')as stream:json.dump(report,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    assert all_inside,'true state left conditional set; preserve counterexample'
    print(json.dumps({k:v for k,v in report.items()if k!='cases'}),flush=True)
    return 0 if report['development_continue_gate']else 1


if __name__=='__main__':raise SystemExit(main())

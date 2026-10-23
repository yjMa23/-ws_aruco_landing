"""Independent cube-gradient, RHS-update, exclusion, mean and GT verification."""
import argparse,csv,hashlib,importlib.util,json,lzma,math,os
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
import numpy as np
from scipy.spatial.transform import Rotation
from independent_replay import BOX,TAUS,design,exact
from verify_lifted_enclosure import rem,rows,up
from verify_forecast_consistency import check
mp.mp.dps=70


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def load(path):return json.loads(path.read_text())
def number(value):
    value=F(value);return mp.mpf(value.numerator)/value.denominator
def expected_noise(r,p):
    rho=mp.sqrt(3)*number(.003);path=number(.35)+mp.sqrt(3)*rho
    assert mp.sqrt(3)*rho/mp.cos(path)<number(.010)
    endpoints=[number(r)-number(.010),number(r)+number(.010)]
    support=max(abs(mp.sin(t))+abs(mp.cos(t))for t in endpoints)
    pitch=[max(-path,number(p)-number(.010)),min(path,number(p)+number(.010))]
    assert pitch[0]<=pitch[1]
    tangent=max(abs(mp.tan(t))for t in pitch)
    return [rho*(1+tangent*support),rho*support]


def verify_refinements(job,parent,child,epsilon):
    channel=parent['channel'];assert child['channel']==channel and child['reference']==parent['reference']
    if channel<3:
        assert parent['lower']==child['lower']and parent['upper']==child['upper']
        return 0,0
    reference=parent['reference'];times=[F(t)-F(reference)for t in job['times']];old_noise=F(.010)
    s=np.array(job['times'])-reference;values=job['values'][channel];amplitude=BOX[channel][-1]
    assert [record['parent_index']for record in child['refinements']]==parent['leaves']
    lower=np.full((3,3),np.inf);upper=-lower.copy();pruned=0;fallback=0;retained=0
    for record,index in zip(child['refinements'],parent['leaves']):
        leaf=parent['nodes'][index];center=leaf['center'];radius=leaf['radius'];extra=up(F(amplitude)*F(radius));box=BOX[channel]+(extra,extra)
        x=rows(s,center,0);a=np.r_[x,-x]
        tolerance=[old_noise+rem(t,radius,amplitude,0)+F(2e-10)for t in times]
        b=np.array([up(F(v)+e)for v,e in zip(values,tolerance)]+[up(-F(v)+e)for v,e in zip(values,tolerance)])
        new_b=np.array([up(F(float(v))+F(epsilon[i%len(epsilon)][channel-3])-old_noise)for i,v in enumerate(b)])
        assert np.all(new_b<=b)
        expected=[]
        for proof in leaf['support']:
            bounds=[]
            for old,weights in zip([-F(proof['lower']),F(proof['upper'])],proof['dual']):
                bounds.append(old+sum((F(weight)*(F(float(new_b[i]))-F(float(b[i])))for i,weight in weights),F(0)))
            expected.append((-up(bounds[0]),up(bounds[1])))
        if record['kind']=='EXACT_UPDATED_DUAL_PRUNED':
            certificate=exact(a,new_b,box,record['dual']);assert certificate>F(1e-10)and F(record['lower'])<=certificate
            pruned+=1;continue
        if record['kind']=='PARENT_COVER_FALLBACK':
            assert any(lo>hi for lo,hi in expected)
            assert record['support']==leaf['support'];fallback+=1
        else:
            assert record['kind']=='UPDATED_LEAF'
            for actual,parent_proof,(lo,hi)in zip(record['support'],leaf['support'],expected):
                assert actual['dual']==parent_proof['dual']and actual['lower']==lo and actual['upper']==hi and lo<=hi
        assert len(record['support'])==9;retained+=1
        for proof in record['support']:
            j=proof['derivative'];k=TAUS.index(proof['horizon'])
            lower[j,k]=min(lower[j,k],proof['lower']);upper[j,k]=max(upper[j,k],proof['upper'])
    assert bool(retained)==child['complete']
    if retained:np.testing.assert_array_equal(lower,child['lower']);np.testing.assert_array_equal(upper,child['upper'])
    return pruned,fallback


def verify_nominal(parent,child,origin):
    nominal=child['nominal'];old=parent['nominal']
    offset=float((F(child['lower'][0][0])+F(child['upper'][0][0]))/2-F(parent['mean'][0][0]))
    assert child['offset']==offset and nominal['frequency']==old['frequency']
    assert nominal['coefficient'][1:]==old['coefficient'][1:]and nominal['coefficient'][0]==float(F(old['coefficient'][0])+F(offset))
    for j in range(3):
        expected=[float(design(origin+tau-child['reference'],nominal['frequency'],j)@nominal['coefficient'])for tau in TAUS]
        np.testing.assert_allclose(expected,child['mean'][j],atol=1e-12,rtol=0)
    np.testing.assert_array_equal(child['mean'][1:],parent['mean'][1:])


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True);parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();run=args.run.resolve();protocol=load(run/'protocol_before_implementation.json');parent=Path(protocol['parent_run'])
    assert sha(Path(protocol['parent_proof']))==protocol['parent_proof_sha256']
    parent_proof=load(Path(protocol['parent_proof']));assert parent_proof['pass_']and parent_proof['complete_20']
    for name,expected in load(run/'prediction_freeze.json')['sha256'].items():assert sha(run/name)==expected
    for name,expected in load(parent/'prediction_freeze.json')['sha256'].items():assert sha(parent/name)==expected
    profiles={p['episode']:p for p in csv.DictReader((parent/'evaluation/canonical_profiles.csv').open())}
    spec=importlib.util.spec_from_file_location('frozen_truth',parent/'evaluation/reader_truth.py');truth=importlib.util.module_from_spec(spec);spec.loader.exec_module(truth)
    index=load(run/'development/index.json');assert len(index['cases'])==20
    results=[];all_inside=True;pruned=0;fallback=0;maximum_epsilon_slack=0.
    for entry in index['cases']:
        directory=run/'development'/entry['case'];record=load(directory/'result.json');job=load(directory/'input.json')
        assert sha(directory/'result.json')==entry['result_sha256']and sha(directory/'input.json')==record['input_sha256']
        epsilon=load(directory/'noise_envelope.json');assert len(epsilon)==len(job['times'])
        for r,p,values in zip(job['values'][3],job['values'][4],epsilon):
            exact_values=expected_noise(r,p)
            for v,e in zip(values,exact_values):
                assert mp.mpf(v)>=e and mp.mpf(v)-e<mp.mpf('1e-12');maximum_epsilon_slack=max(maximum_epsilon_slack,float(mp.mpf(v)-e))
        old=load(parent/'development'/entry['case']/'result.json');assert record['parent_result_sha256']==sha(parent/'development'/entry['case']/'result.json')
        channels=[]
        for item,parent_item in zip(record['channels'],old['channels']):
            path=directory/item['file'];assert sha(path)==item['sha256']
            with lzma.open(path,'rt')as stream:child=json.load(stream)
            with lzma.open(parent/'development'/entry['case']/parent_item['file'],'rt')as stream:old_channel=json.load(stream)
            n,f=verify_refinements(job,old_channel,child,epsilon);pruned+=n;fallback+=f
            if child['complete']:verify_nominal(old_channel,child,job['origin'])
            channels.append(child)
        result=dict(case=entry['case'],complete=record['complete'],update_s=record.get('update_s'))
        if not record['complete']:
            assert record['forecast']is None;results.append(result);continue
        gp,gv,gq,gw=truth.profile_truth(profiles[job['episode']],np.array([job['origin']+tau for tau in TAUS]));errors=[]
        for k,point in enumerate(record['forecast']):
            check(channels,point,k)
            radius=[[max(abs(F(c['lower'][j][k])-F(c['mean'][j][k])),abs(F(c['upper'][j][k])-F(c['mean'][j][k])))for j in range(3)]for c in channels]
            for j in [0,1]:assert F(point['bounds'][j])**2>=sum((radius[i][j]**2 for i in range(3)),F(0))
            assert F(point['bounds'][2])>=radius[3][0]+radius[4][0]
            assert F(point['bounds'][3])>=radius[3][1]+radius[4][1]+abs(F(channels[4]['mean'][1][k]))*radius[3][0]
            error=[np.linalg.norm(np.array(point['p'])-gp[k]),np.linalg.norm(np.array(point['v'])-gv[k]),
                   (Rotation.from_quat(np.roll(point['q'],-1)).inv()*Rotation.from_quat(np.roll(gq[k],-1))).magnitude(),np.linalg.norm(np.array(point['w'])-gw[k])]
            inside=all(float(e)<=b for e,b in zip(error,point['bounds']));all_inside=all_inside and inside
            arm=mp.sqrt(number(.125)**2+number(.132)**2+number(.005)**2)
            budget=number(point['bounds'][0])+2*arm*mp.sin(min(mp.pi,number(point['bounds'][2]))/2)
            assert number(point['ideal_deck_only_gap_budget_m'])>=budget
            errors.append(dict(tau=TAUS[k],errors=list(map(float,error)),bounds=point['bounds'],inside=inside,
                               ideal_deck_only_gap_budget_m=point['ideal_deck_only_gap_budget_m']))
        result['truth']=errors;results.append(result);print(json.dumps(dict(case=entry['case'],verified=True)),flush=True)
    report=dict(pass_=all_inside,complete_20=all(r['complete']for r in results),cases=results,new_pruned_leaves=pruned,parent_cover_fallbacks=fallback,
                maximum_noise_envelope_rounding_slack=maximum_epsilon_slack,parent_full_proof_sha256=protocol['parent_proof_sha256'],
                original_noise_distribution_unchanged=True,no_new_LP_solves=True,actual_window_or_execution_qualified=False,real_time_qualified=False,H_s=0,landing_success=None)
    with args.output.open('x')as stream:json.dump(report,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    assert all_inside and report['complete_20']
    print(json.dumps({k:v for k,v in report.items()if k!='cases'}),flush=True)


if __name__=='__main__':main()

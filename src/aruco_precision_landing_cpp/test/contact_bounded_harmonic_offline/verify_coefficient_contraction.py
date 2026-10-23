"""Independent Fraction contraction/partition verification and later GT evaluation."""
import argparse,csv,importlib.util,json,lzma,math,os
from pathlib import Path
from fractions import Fraction as F
import mpmath as mp
import numpy as np
from scipy.spatial.transform import Rotation
from independent_replay import BOX,TAUS,exact,load,sha
from verify_lifted_enclosure import arithmetic_errors,rem,rows,up
from verify_state_rotation_enclosure import verify_nominal
from verify_forecast_consistency import check
mp.mp.dps=70


def verify_coefficients(a,b,box,record):
    phase=record['phase'];value=exact(a,b,box,phase['dual'])
    assert F(phase['lower'])<=value
    proofs=record['coefficient_support'];assert len(proofs)<=2
    caps=[];contradiction=False
    for index,proof in zip([2,3],proofs):
        assert proof['index']==index
        objective=np.eye(6)[index]
        lower=-up(exact(a,b,box,proof['dual'][0],-objective));upper=up(exact(a,b,box,proof['dual'][1],objective))
        assert proof['lower']==lower and proof['upper']==upper
        contradiction=contradiction or lower>upper;caps.append(min(box[index],max(abs(lower),abs(upper))))
    if record['kind']=='EXACT_CONTRACTION_PRUNED':
        assert exact(a,b,box,record.get('pruning_dual',phase['dual']))>F(1e-10)
        return None
    assert value<=F(1e-10)
    if contradiction:
        assert record['kind']=='PARENT_COVER_FALLBACK'and 'caps'not in record
        return None
    assert len(proofs)==2 and record['caps']==caps
    return caps


def verify_channel(job,base,parent,child,epsilon,cache):
    channel=base['channel'];assert child['channel']==channel and child['reference']==base['reference']
    if channel<2:
        assert child['lower']==parent['lower']and child['upper']==parent['upper'];return dict(pruned=0,fallback=0,contracted=0,maximum_future_arithmetic=0.)
    assert [r['parent_index']for r in child['refinements']]==base['leaves']
    previous={r['parent_index']:r for r in parent.get('refinements',[])}
    times=[F(t)-F(base['reference'])for t in job['times']];s=np.array(job['times'])-base['reference'];amplitude=BOX[channel][-1]
    low=np.full((3,3),np.inf);high=-low.copy();count=dict(pruned=0,fallback=0,contracted=0,maximum_future_arithmetic=0.);retained=0
    for record,index in zip(child['refinements'],base['leaves']):
        node=base['nodes'][index];old=previous.get(index)
        if old and old['kind']=='EXACT_UPDATED_DUAL_PRUNED':assert record['kind']=='PARENT_CERTIFIED_PRUNED';continue
        assert record['kind']!='PARENT_CERTIFIED_PRUNED'
        supports=old['support']if old else node['support'];center=node['center'];radius=node['radius'];extra=up(F(amplitude)*F(radius));box=list(BOX[channel])+[extra,extra]
        design=rows(s,center,0);a=np.concatenate((design,-design));tolerance=[F(base['noise'])+rem(t,radius,amplitude,0)+F(2e-10)for t in times]
        b=np.array([up(F(v)+e)for v,e in zip(job['values'][channel],tolerance)]+[up(-F(v)+e)for v,e in zip(job['values'][channel],tolerance)])
        if channel>=3:b=np.array([up(F(float(v))+F(epsilon[i%len(epsilon)][channel-3])-F(.010))for i,v in enumerate(b)])
        for event in record['numerical_events']:
            assert event['first_status']==4 and event['replacement_method']=='highs-ipm'and event['replacement_status']==0
            if event['stage']=='contraction_phase1':np.testing.assert_array_equal(event['c'],np.r_[np.zeros(6),1.])
            else:assert event['stage']=='coefficient_support'and any(np.array_equal(event['c'],sign*np.eye(6)[k])for k in [2,3]for sign in [-1.,1.])
        caps=verify_coefficients(a,b,box,record)
        if record['kind']=='EXACT_CONTRACTION_PRUNED':count['pruned']+=1;continue
        expected=[]
        if caps is not None:
            effective=record['amplitude'];norm_square=F(caps[0])**2+F(caps[1])**2
            assert 0<=effective<=amplitude and (effective==amplitude or F(effective)**2>=norm_square)
            if effective==0:assert norm_square==0
            elif effective<amplitude:assert F(math.nextafter(effective,-math.inf))**2<norm_square
            tight_box=box[:2]+caps+[up(F(radius)*F(v))for v in caps];assert record['box']==tight_box
            delta=[rem(t,radius,amplitude,0)-rem(t,radius,effective,0)for t in times]
            new_b=np.array([up(F(float(v))-delta[i%len(times)])for i,v in enumerate(b)])
            assert np.all(new_b<=b)and np.all(np.array(tight_box)<=box)
            if record['kind']=='EXACT_TIGHTENED_PRUNED':
                assert exact(a,new_b,tight_box,record['pruning_dual'])>F(1e-10);count['pruned']+=1;continue
            for k,proof in enumerate(supports):
                j,h=k//3,k%3;future=F(job['origin'])+F(TAUS[h])-F(base['reference']);key=(center,j,h)
                if key not in cache:cache[key]=arithmetic_errors([float(future)],[future],center,j)
                arithmetic=float(np.dot(cache[key],box));assert arithmetic<2e-10;count['maximum_future_arithmetic']=max(count['maximum_future_arithmetic'],arithmetic)
                objective=rows(float(future),center,j);pad=rem(future,radius,effective,j)+F(2e-10)
                lo=max(proof['lower'],-up(exact(a,new_b,tight_box,proof['dual'][0],-objective)+pad))
                hi=min(proof['upper'],up(exact(a,new_b,tight_box,proof['dual'][1],objective)+pad));expected.append((lo,hi))
        if record['kind']=='PARENT_COVER_FALLBACK':
            assert caps is None or any(lo>hi for lo,hi in expected)
            assert record['support']==supports;count['fallback']+=1
        else:
            assert record['kind']=='CONTRACTED_LEAF'and len(record['support'])==9
            for actual,proof,(lo,hi)in zip(record['support'],supports,expected):
                assert actual['dual']==proof['dual']and actual['derivative']==proof['derivative']and actual['horizon']==proof['horizon']
                assert actual['lower']==lo and actual['upper']==hi and lo<=hi
            count['contracted']+=1
        retained+=1
        for proof in record['support']:
            j=proof['derivative'];h=TAUS.index(proof['horizon']);low[j,h]=min(low[j,h],proof['lower']);high[j,h]=max(high[j,h],proof['upper'])
    assert child['complete']==bool(retained)
    if retained:np.testing.assert_array_equal(child['lower'],low);np.testing.assert_array_equal(child['upper'],high)
    return count


def channels(directory,record):
    result=[]
    for item in record['channels']:
        path=directory/item['file'];assert sha(path)==item['sha256']
        with lzma.open(path,'rt')as stream:result.append(json.load(stream))
    return result


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();run=args.run.resolve()
    protocol=load(run/'protocol_before_implementation.json');base=Path(protocol['base_run']);parent=Path(protocol['parent_run'])
    for key in ['base','parent']:
        assert sha(Path(protocol[key+'_proof']))==protocol[key+'_proof_sha256']and load(Path(protocol[key+'_proof']))['pass_']
    assert sha(parent/'prediction_freeze.json')==protocol['parent_prediction_freeze_sha256']
    for directory in [base,parent,run]:
        for name,value in load(directory/'prediction_freeze.json')['sha256'].items():assert sha(directory/name)==value
    profiles={row['episode']:row for row in csv.DictReader((base/'evaluation/canonical_profiles.csv').open())}
    spec=importlib.util.spec_from_file_location('fixed_truth',base/'evaluation/reader_truth.py');truth=importlib.util.module_from_spec(spec);spec.loader.exec_module(truth)
    index=load(run/'development/index.json');assert len(index['cases'])==20;results=[];total=dict(pruned=0,fallback=0,contracted=0,maximum_future_arithmetic=0.);all_inside=True
    for entry in index['cases']:
        directory=run/'development'/entry['case'];record=load(directory/'result.json');job=load(directory/'input.json')
        assert sha(directory/'result.json')==entry['result_sha256']and sha(directory/'input.json')==record['input_sha256']
        pd=parent/'development'/entry['case'];bd=base/'development'/entry['case']
        assert sha(pd/'result.json')==record['parent_result_sha256']and sha(pd/'input.json')==sha(directory/'input.json')==sha(bd/'input.json')
        assert record['operational_pass']and record['complete']
        bases=channels(bd,load(bd/'result.json'));parents=channels(pd,load(pd/'result.json'));children=channels(directory,record);epsilon=load(pd/'noise_envelope.json');cache={};counts=[]
        for old,previous,child in zip(bases,parents,children):
            count=verify_channel(job,old,previous,child,epsilon,cache);counts.append(count);verify_nominal(old,child,job['origin'])
            for key in total:total[key]=max(total[key],count[key])if key=='maximum_future_arithmetic'else total[key]+count[key]
        gp,gv,gq,gw=truth.profile_truth(profiles[job['episode']],np.array([job['origin']+tau for tau in TAUS]));points=[]
        for k,point in enumerate(record['forecast']):
            check(children,point,k);rad=[[max(abs(F(c['lower'][j][k])-F(c['mean'][j][k])),abs(F(c['upper'][j][k])-F(c['mean'][j][k])))for j in range(3)]for c in children]
            for j in [0,1]:assert F(point['bounds'][j])**2>=sum((rad[i][j]**2 for i in range(3)),F(0))
            assert F(point['bounds'][2])>=rad[3][0]+rad[4][0]
            assert F(point['bounds'][3])>=rad[3][1]+rad[4][1]+abs(F(children[4]['mean'][1][k]))*rad[3][0]
            error=[np.linalg.norm(np.array(point['p'])-gp[k]),np.linalg.norm(np.array(point['v'])-gv[k]),(Rotation.from_quat(np.roll(point['q'],-1)).inv()*Rotation.from_quat(np.roll(gq[k],-1))).magnitude(),np.linalg.norm(np.array(point['w'])-gw[k])]
            inside=all(e<=b for e,b in zip(error,point['bounds']));all_inside=all_inside and inside
            arm=mp.sqrt(mp.mpf(.125)**2+mp.mpf(.132)**2+mp.mpf(.005)**2);budget=mp.mpf(point['bounds'][0])+2*arm*mp.sin(min(mp.pi,mp.mpf(point['bounds'][2]))/2)
            assert mp.mpf(point['ideal_deck_only_gap_budget_m'])>=budget
            t=min(F(point['bounds'][2]),F(1));sine=t-t**3/6+t**5/120-t**7/5040
            diagonal=math.nextafter(math.sqrt(.25**2+.264**2),-math.inf);assert F(diagonal)**2<=F(.25)**2+F(.264)**2
            excess=2*F(point['bounds'][0])+F(diagonal)*sine-F(.01)
            points.append(dict(tau=TAUS[k],errors=list(map(float,error)),bounds=point['bounds'],inside=inside,ideal_deck_only_gap_budget_m=point['ideal_deck_only_gap_budget_m'],product_status='CERTIFIED_PRODUCT_SET_EMPTY'if excess>0 else'UNRESOLVED',product_excess_lower_m=float(excess)))
        results.append(dict(case=entry['case'],complete=True,channels=counts,truth=points));print(json.dumps(dict(case=entry['case'],verified=True,counts=counts)),flush=True)
    result=dict(pass_=all_inside,complete_20=True,cases=results,**total,H_s=0,landing_success=None,real_time_qualified=False,actual_window_or_execution_qualified=False,parent_proof_sha256=protocol['parent_proof_sha256'],base_proof_sha256=protocol['base_proof_sha256'])
    with args.output.open('x')as stream:json.dump(result,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    assert all_inside;print(json.dumps({k:v for k,v in result.items()if k!='cases'}),flush=True)


if __name__=='__main__':main()

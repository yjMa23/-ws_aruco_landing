"""Independent Hermite linear systems, Bernstein collocation, scalar and GT reader."""
import argparse,csv,importlib.util,json,lzma,math,os
from functools import lru_cache
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
import numpy as np
from scipy.spatial.transform import Rotation
from independent_replay import BOX,load,sha
from verify_forecast_consistency import check
mp.mp.dps=70
ANCHORS=[F(.05),F(.25),F(1.)];PAD=F(2e-10)


def inverse(matrix):
    n=len(matrix);rows=[[F(v)for v in row]+[F(int(i==j))for j in range(n)]for i,row in enumerate(matrix)]
    for k in range(n):
        pivot=next(i for i in range(k,n)if rows[i][k]);rows[k],rows[pivot]=rows[pivot],rows[k]
        value=rows[k][k];rows[k]=[x/value for x in rows[k]]
        for i in range(n):
            if i!=k:
                value=rows[i][k];rows[i]=[a-value*b for a,b in zip(rows[i],rows[k])]
    return [row[n:]for row in rows]


def evaluate(polynomial,t):
    result=F(0)
    for coefficient in reversed(polynomial):result=result*t+coefficient
    return result


@lru_cache(maxsize=6)
def hermite(a,b,derivative):
    count=3-derivative;n=2*count
    matrix=[[F(math.factorial(k),math.factorial(k-j))*t**(k-j)if k>=j else F(0)for k in range(n)]for t in [a,b]for j in range(count)]
    inv=inverse(matrix)
    return [(side,j+derivative,[inv[k][side*count+j]for k in range(n)])for side in [0,1]for j in range(count)]


@lru_cache(maxsize=3)
def collocation_inverse(degree):
    nodes=[F(i,degree)for i in range(degree+1)]
    return inverse([[math.comb(degree,j)*u**j*(1-u)**(degree-j)for j in range(degree+1)]for u in nodes])


def bernstein_range(polynomial,left,right):
    degree=len(polynomial)-1
    if degree==0:return polynomial[0],polynomial[0]
    values=[evaluate(polynomial,left+(right-left)*F(i,degree))for i in range(degree+1)]
    coefficients=[sum((a*b for a,b in zip(row,values)),F(0))for row in collocation_inverse(degree)]
    return min(coefficients),max(coefficients)


@lru_cache(maxsize=600)
def basis_cell(derivative,left,right):
    first=0 if right<=ANCHORS[1]else 1;a,b=ANCHORS[first:first+2]
    weights=[(first+side,j,bernstein_range(polynomial,left,right))for side,j,polynomial in hermite(a,b,derivative)]
    multiplicity=3-derivative
    factor=max(abs(left-a),abs(right-a))**multiplicity*max(abs(left-b),abs(right-b))**multiplicity/math.factorial(2*multiplicity)
    return weights,6-derivative,factor


def independent_cell(anchor,j,interval,caps):
    weights,order,factor=basis_cell(j,*interval);lower=F(0);upper=F(0)
    for endpoint,derivative,weight in weights:
        values=[x*y for x in anchor[derivative][endpoint]for y in weight];lower+=min(values);upper+=max(values)
    return lower-caps[order]*factor,upper+caps[order]*factor


def nominal_value(channel,origin,tau,j):
    nominal=channel['nominal'];coefficient=[mp.mpf(F(v).numerator)/F(v).denominator for v in nominal['coefficient']]
    s=F(origin)+F(tau)-F(channel['reference']);s=mp.mpf(s.numerator)/s.denominator;frequency=nominal['frequency']
    if frequency is None:return coefficient[0]+coefficient[1]*s if j==0 else coefficient[1]if j==1 else mp.mpf(0)
    w=mp.mpf(frequency);sin,cos=mp.sin(w*s),mp.cos(w*s);a,b,c,d=coefficient
    return a+b*s+c*sin+d*cos if j==0 else b+c*w*cos-d*w*sin if j==1 else -c*w*w*sin-d*w*w*cos


def verify_payload(job,parents,bases,result):
    assert result['complete']and result['H_s']==0 and len(result['cells'])==200 and len(result['forecast'])==201 and len(result['channels'])==5
    anchors=[];caps=[];amplitudes=[]
    for i,(parent,base,channel,stored_amp,stored_cap)in enumerate(zip(parents,bases,result['channels'],result['nominal_amplitudes'],result['error_derivative_caps'])):
        assert channel['channel']==i and channel['nominal']==parent['nominal']and channel['reference']==parent['reference']
        assert 'lower'not in channel and 'upper'not in channel
        frequency=parent['nominal']['frequency'];amp=F(stored_amp);true={k:F(0)for k in [4,5,6]}
        if frequency is None:assert amp==0
        else:
            squared=sum((F(v)**2 for v in parent['nominal']['coefficient'][2:]),F(0));assert F(float(amp))==amp and amp*amp>=squared
            assert (amp==0 and squared==0)or F(math.nextafter(float(amp),-math.inf))**2<squared
            assert [r['parent_index']for r in parent['refinements']]==base['leaves'];retained=0
            for r in parent['refinements']:
                if r['kind']in ['PARENT_CERTIFIED_PRUNED','EXACT_CONTRACTION_PRUNED','EXACT_TIGHTENED_PRUNED']:continue
                assert r['kind']in ['CONTRACTED_LEAF','PARENT_COVER_FALLBACK'];retained+=1
                amplitude=F(r['amplitude'])if r['kind']=='CONTRACTED_LEAF'else F(BOX[i][-1]);omega=F(base['nodes'][r['parent_index']]['interval'][1])
                for k in true:true[k]=max(true[k],amplitude*omega**k)
            assert retained
        exact_caps={k:v+(F(0)if frequency is None else amp*abs(F(frequency))**k)for k,v in true.items()}
        assert {int(k):F(v)for k,v in stored_cap.items()}==exact_caps;caps.append(exact_caps);amplitudes.append(amp)
        anchors.append([[(F(parent['lower'][j][k])-F(parent['mean'][j][k])-PAD,F(parent['upper'][j][k])-F(parent['mean'][j][k])+PAD)for k in range(3)]for j in range(3)])
    pitch=parents[4]['nominal'];pdmax=abs(F(pitch['coefficient'][1]))+amplitudes[4]*abs(F(pitch['frequency']))
    for index,cell in enumerate(result['cells']):
        interval=(F(float(index/200)),F(float((index+1)/200)))
        assert cell['index']==index and F(cell['start'])==interval[0]and F(cell['end'])==interval[1]
        if index:assert result['cells'][index-1]['end']==cell['start']
        error=[[independent_cell(anchor,j,interval,cap)for j in range(3)]for anchor,cap in zip(anchors,caps)]
        assert [[[F(v)for v in pair]for pair in axis]for axis in cell['axis_error']]==[[list(pair)for pair in axis]for axis in error]
        radius=[[max(abs(lo),abs(hi))+PAD for lo,hi in axis]for axis in error]
        for j in [0,1]:
            square=sum((radius[i][j]**2 for i in range(3)),F(0));actual=cell['bounds'][j]
            assert F(actual)**2>=square and F(math.nextafter(actual,-math.inf))**2<square
        for actual,required in zip(cell['bounds'][2:],[radius[3][0]+radius[4][0]+PAD,radius[3][1]+radius[4][1]+pdmax*radius[3][0]+PAD]):
            assert F(actual)>=required and F(math.nextafter(actual,-math.inf))<required
    maximum_scalar_error=0.
    for k,point in enumerate(result['forecast']):
        tau=float(k/200);assert point['tau']==tau and point['bounds']==result['cells'][min(k,199)]['bounds']
        for channel in result['channels']:
            for j in range(3):
                error=float(abs(mp.mpf(channel['mean'][j][k])-nominal_value(channel,job['origin'],tau,j)))
                assert error<float(PAD);maximum_scalar_error=max(maximum_scalar_error,error)
        check(result['channels'],point,k)
        arm=mp.sqrt(mp.mpf(.125)**2+mp.mpf(.132)**2+mp.mpf(.005)**2)
        assert mp.mpf(point['ideal_deck_only_gap_budget_m'])>=mp.mpf(point['bounds'][0])+2*arm*mp.sin(min(mp.pi,mp.mpf(point['bounds'][2]))/2)
    return maximum_scalar_error


def read_channels(directory,record):
    result=[]
    for item in record['channels']:
        path=directory/item['file'];assert sha(path)==item['sha256']
        with lzma.open(path,'rt')as stream:result.append(json.load(stream))
    return result


def analytic_point(channels,origin,tau):
    mean=np.array([[float(nominal_value(c,origin,tau,j))for j in range(3)]for c in channels]);r,p=mean[3,0],mean[4,0];rd,pd=mean[3,1],mean[4,1]
    sr,cr,sp,cp=math.sin(r),math.cos(r),math.sin(p),math.cos(p)
    rx=np.array([[1.,0,0],[0,cr,-sr],[0,sr,cr]]);ry=np.array([[cp,0,sp],[0,1.,0],[-sp,0,cp]])
    dr=np.array([[0.,0,0],[0,-sr,-cr],[0,cr,-sr]]);dp=np.array([[-sp,0,cp],[0,0.,0],[-cp,0,-sp]])
    level=np.diag([1.,-1.,-1.]);rotation=level@rx@ry;first=level@(dr*rd@ry+rx@dp*pd);omega=first@rotation.T
    return dict(p=mean[:3,0],v=mean[:3,1],q=np.roll(Rotation.from_matrix(rotation).as_quat(),1),w=[omega[2,1],omega[0,2],omega[1,0]])


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();run=args.run.resolve()
    protocol=load(run/'protocol_before_implementation.json');receipt=load(run/'verified_parent_receipt.json');parent=Path(protocol['parent_run']);base=Path(protocol['base_run'])
    assert receipt['pass_']and receipt['report']['path']==protocol['expected_parent_proof']and sha(Path(protocol['expected_parent_proof']))==receipt['report']['sha256']
    parent_proof=load(Path(protocol['expected_parent_proof']));assert parent_proof['pass_']and parent_proof['complete_20']and len(parent_proof['cases'])==20
    assert sha(parent/'prediction_freeze.json')==protocol['parent_prediction_freeze_sha256']
    for name,value in load(run/'implementation_freeze.json')['source_sha256'].items():assert sha(run.parents[1]/name)==value
    for directory in [base,parent,run]:
        for name,value in load(directory/'prediction_freeze.json')['sha256'].items():assert sha(directory/name)==value
    index=load(run/'development/index.json');assert len(index['cases'])==20
    profiles={r['episode']:r for r in csv.DictReader((base/'evaluation/canonical_profiles.csv').open())}
    spec=importlib.util.spec_from_file_location('frozen_truth',base/'evaluation/reader_truth.py');truth=importlib.util.module_from_spec(spec);spec.loader.exec_module(truth)
    records=[];maximum=0.;inside_all=True
    for entry in index['cases']:
        directory=run/'development'/entry['case'];record=load(directory/'result.json');job=load(directory/'input.json')
        assert sha(directory/'result.json')==entry['result_sha256']and sha(directory/'input.json')==record['input_sha256']and record['complete']and record['operational_pass']
        path=directory/record['prediction_file'];assert sha(path)==record['prediction_sha256']
        with lzma.open(path,'rt')as stream:result=json.load(stream)
        pd=parent/'development'/entry['case'];bd=base/'development'/entry['case'];assert sha(pd/'result.json')==record['parent_result_sha256']and sha(pd/'input.json')==sha(directory/'input.json')==sha(bd/'input.json')
        old=load(pd/'result.json');assert record['original_anchor_forecast']==old['forecast']
        parents=read_channels(pd,old);bases=read_channels(bd,load(bd/'result.json'));maximum=max(maximum,verify_payload(job,parents,bases,result))
        points=[(p['tau'],'node',p,result['cells'][min(k,199)]['bounds'])for k,p in enumerate(result['forecast'])]
        for cell in result['cells']:
            tau=float((F(cell['start'])+F(cell['end']))/2);points.append((tau,'interior',analytic_point(result['channels'],job['origin'],tau),cell['bounds']))
        times=np.array([job['origin']+tau for tau,_,_,_ in points]);gp,gv,gq,gw=truth.profile_truth(profiles[job['episode']],times);errors=[]
        for k,(tau,location,point,bounds)in enumerate(points):
            error=[np.linalg.norm(np.array(point['p'])-gp[k]),np.linalg.norm(np.array(point['v'])-gv[k]),(Rotation.from_quat(np.roll(point['q'],-1)).inv()*Rotation.from_quat(np.roll(gq[k],-1))).magnitude(),np.linalg.norm(np.array(point['w'])-gw[k])]
            inside=all(e<=b for e,b in zip(error,bounds));inside_all=inside_all and inside
            errors.append(dict(tau=tau,location=location,errors=list(map(float,error)),bounds=bounds,inside=inside))
        good=[k for k,p in enumerate(result['forecast'][:200])if p['ideal_deck_only_gap_budget_m']<.005]
        records.append(dict(case=entry['case'],cells_verified=200,fields_verified=201,GT_replay=errors,ideal_budget_cells=good,not_actual_window=True))
        print(json.dumps(dict(case=entry['case'],verified=True,cells=200,nodes=201,GT_points=401,ideal_budget_cells=len(good))),flush=True)
    report=dict(pass_=inside_all,complete_20=True,cases=records,cells_verified=4000,fields_verified=4020,GT_replay_points=8020,maximum_nominal_scalar_error=maximum,
                exact_continuous_certificate=True,GT_sampling_is_only_regression=True,H_s=0,landing_success=None,real_time_qualified=False,actual_window_or_execution_qualified=False,parent_proof_sha256=receipt['report']['sha256'])
    with args.output.open('x')as stream:json.dump(report,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    assert inside_all;print(json.dumps({k:v for k,v in report.items()if k!='cases'}),flush=True)


if __name__=='__main__':main()

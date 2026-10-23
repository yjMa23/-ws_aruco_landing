"""Independent Fraction feasibility/relations and 80-digit original-curve replay."""
import argparse,csv,hashlib,importlib.util,json,lzma,os
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
import numpy as np
parent_file=Path(__file__).resolve().parents[1]/'contact_retained_halfspace_offline/verify_development.py'
spec=importlib.util.spec_from_file_location('qualified_parent_support_reader',parent_file);parent=importlib.util.module_from_spec(spec);spec.loader.exec_module(parent);mp.mp.dps=80


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def real(q):
    q=F(q);return mp.mpf(q.numerator)/q.denominator
def original_curve(values,reference,time):
    s=real(F(time)-F(reference));v={k:real(x)for k,x in values.items()};return v['offset']+v['a0']+v['b']*s+v['c']*mp.sin(v['omega']*s)+v['d']*(mp.cos(v['omega']*s)-1)
def exact_feasibility(a,b,point):return [sum((F(x)*F(y)for x,y in zip(row,point)),F(0))-F(rhs)for row,rhs in zip(a,b)]
def check_record(record,job,raw):
    assert record['status']=='EXACT_FEASIBLE_OUTER_POINT';a=record['A'];b=record['b'];x=list(map(F,record['proposal']));z=list(map(F,record['interior']));u=list(map(F,record['point']));rho=F(record['rho']);g=exact_feasibility(a,b,x);slacks=[-x for x in exact_feasibility(a,b,z)];assert min(slacks)>0
    threshold=max([F(0)]+[violation/(violation+slack)for violation,slack in zip(g,slacks)if violation>0]);assert rho==threshold+(1-threshold)/2**20 and all(ui==(1-rho)*xi+rho*zi for ui,xi,zi in zip(u,x,z));assert max(exact_feasibility(a,b,u))<0
    sp=record['spec'];sc=list(map(F,sp['scale']));v={'offset':F(sp['offset']),'a0':sc[0]*u[0],'b':sc[1]*u[1],'c':sc[2]*u[2],'d':sc[3]*u[3],'omega':F(sp['frequency'])+F(sp['radius'])*u[6]};assert v=={k:F(x)for k,x in record['curve_parameters'].items()}
    rel={'e_product_residual_normalized':u[4]-F(sp['product_factor'])*u[2]*u[6],'h_product_residual_normalized':u[5]-F(sp['product_factor'])*u[3]*u[6],'amplitude_circle_margin_normalized':1-u[2]**2-u[3]**2,'e_product_residual_m_per_s':sc[4]*u[4]-v['c']*F(sp['radius'])*u[6],'h_product_residual_m_per_s':sc[5]*u[5]-v['d']*F(sp['radius'])*u[6],'absolute_deck_drift':v['b']+F(job['first_velocity'][2]),'absolute_deck_intercept_at_reference':v['offset']+v['a0']+F(job['first_body'][2])+F(job['first_velocity'][2])*(F(sp['reference'])-F(job['first_time']))-v['d']}
    assert rel=={k:F(x)for k,x in record['relationships'].items()};amp=rel['amplitude_circle_margin_normalized']>=0;frequency=F(sp['interval'][0])<=v['omega']<=F(sp['interval'][1]);prior=abs(rel['absolute_deck_drift'])<=2 and abs(rel['absolute_deck_intercept_at_reference'])<=1000
    assert record['amplitude_ok']==amp and record['frequency_in_original_leaf']==frequency and record['absolute_deck_prior_ok']==prior
    check=record['noise_check'];half_lo,half_hi=map(F,check['noise_half_interval']);assert 0<half_lo<=half_hi and half_lo**2<=3*F(.015)**2<=half_hi**2;assert len(raw)==len(check['rows']);all_inside=True;any_outside=False;minimum_noise_margin=F(1)
    for source,entry in zip(raw,check['rows']):
        t=F(float(source['time_s']));observed=F(float(source['rel_pz']))+F(float(source['uav_pz']))-F(job['first_body'][2])-F(job['first_velocity'][2])*(t-F(job['first_time']));assert F(entry['time'])==t and F(entry['observed_exact'])==observed
        lo,hi=map(F,entry['curve_interval']);expected=original_curve(v,sp['reference'],t);assert real(lo)<=expected<=real(hi)
        difference=(lo-observed,hi-observed);minimum=F(0)if difference[0]<=0<=difference[1]else min(map(abs,difference));maximum=max(map(abs,difference));absolute_lower=F(entry['residual_abs_lower']);absolute_upper=F(entry['residual_abs_upper']);assert 0<=absolute_lower<=minimum and absolute_upper>=maximum
        inside=absolute_upper<=half_lo;outside=absolute_lower>half_hi;assert entry['inside_certified']==inside and entry['outside_certified']==outside;all_inside&=inside;any_outside|=outside;minimum_noise_margin=min(minimum_noise_margin,half_lo-absolute_upper)
    status='STRICT_NOISE_CONSISTENCY'if all_inside else'CERTIFIED_NOISE_VIOLATION'if any_outside else'ROUNDING_UNRESOLVED';assert check['status']==status and record['scalar_candidate_certified']==bool(amp and frequency and prior and all_inside)
    future=F(job['origin'])+F(.05);expected=original_curve(v,sp['reference'],future);lo,hi=map(F,record['future_curve_interval']);assert real(lo)<=expected<=real(hi);lifted=sum((F(q)*ui for q,ui in zip(record['objective'],u)),F(0))+F(sp['offset']);assert lifted==F(record['lifted_future_exact']);dlo,dhi=map(F,record['future_curve_minus_lifted_interval']);assert dlo<=lo-lifted and dhi>=hi-lifted
    displacement=abs(sum((F(q)*(ui-xi)for q,ui,xi in zip(record['objective'],u,x)),F(0)))
    if 'source_value_limit'in record:
        if record['sign']<0:assert F(record['source_value_limit'])<=lifted-F(record['future_pad'])
        else:assert F(record['source_value_limit'])>=lifted+F(record['future_pad'])
    return {'rho':float(rho),'exact_product_residual_nonzero':rel['e_product_residual_normalized']!=0 or rel['h_product_residual_normalized']!=0,'min_noise_margin_m':float(minimum_noise_margin),'mix_lifted_value_displacement_m':float(displacement),'future_curve_minus_lifted_interval_m':[float(dlo),float(dhi)],'scalar_candidate_certified':record['scalar_candidate_certified']}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1];protocol=json.loads((r/'independent_protocol_before_execution.json').read_text())
    for name,digest in protocol['sha256'].items():assert sha(root/name)==digest,name
    with lzma.open(r/'records.json.xz','rt')as f:records=json.load(f)['records']
    assert len(records)==40;old=root/'build/contact_retained_halfspace_20261019';index=json.loads((old/'development_index.json').read_text());raw=list(csv.DictReader((old/'inputs/observations.csv').open()));proofs=[]
    for i,entry in enumerate(index['cases']):
        directory=old/'cases'/entry['case'];job=json.loads((directory/'input.json').read_text());assert sha(directory/'input.json')==entry['input_sha256']
        with lzma.open(directory/'axis2.json.xz','rt')as f:axis=json.load(f)
        selected=[x for x in raw if x['episode']==entry['episode']and x['available']=='1'and int(x['tick'])<=entry['tick']]
        for k,sign in enumerate([-1.,1.]):
            record=records[2*i+k];assert record['case']==entry['case']and record['sign']==sign;leaf=min(axis['leaves'],key=lambda n:axis['nodes'][n]['support'][0]['lower'])if sign<0 else max(axis['leaves'],key=lambda n:axis['nodes'][n]['support'][0]['upper']);node=axis['nodes'][leaf];assert record['leaf_index']==leaf and record['spec']==dict(node['spec'],interval=node['interval']);assert record['source_axis_sha256']==sha(directory/'axis2.json.xz')and record['source_case_input_sha256']==entry['input_sha256']
            a,b,_,_=parent.matrix_replay(job['axes'][2],node['spec']);n=a.shape[1];np.testing.assert_array_equal(record['A'],np.r_[a,np.eye(n),-np.eye(n)]);np.testing.assert_array_equal(record['b'],np.r_[b,np.ones(2*n)]);q,pad,_=parent.recipe(node['spec'],parent.I(job['origin'])+parent.I(.05));np.testing.assert_array_equal(record['objective'],q)
            p=check_record(record,job,selected);p.update(case=entry['case'],sign=sign);proofs.append(p)
    assert all(not x['scalar_candidate_certified']for x in proofs);result={'pass_':True,'identities':40,'exact_feasible_outer_points':40,'nonlinear_product_residual_points':sum(x['exact_product_residual_nonzero']for x in proofs),'original_curve_noise_violation_points':40,'max_rho':max(x['rho']for x in proofs),'max_mixed_objective_displacement_m':max(x['mix_lifted_value_displacement_m']for x in proofs),'proofs':proofs,'GT_read':False,'not_a_full_world_or_all_time_control_impossibility_proof':True,'H_s':0}
    with args.output.open('x')as f:json.dump(result,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print('independent fixed40 exact and original-curve checks PASS',flush=True)


if __name__=='__main__':main()

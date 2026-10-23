"""Exact feasible outer witnesses and original scalar-curve checks; no GT/plant."""
import math,sys
from fractions import Fraction as F
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_retained_halfspace_offline'))
from retained_halfspace import I,sincos,lp,EnclosureFailure,matrix,future_direction


def rational_interval(value):
    value=F(value);middle=float(value)
    if not math.isfinite(middle):raise ValueError('nonfinite parameter')
    return I(np.nextafter(middle,-np.inf)if F(middle)>value else middle,np.nextafter(middle,np.inf)if F(middle)<value else middle)
def inequalities(a,b):return [[F(float(x))for x in row]for row in a],[F(float(x))for x in b]
def residuals(a,b,point):return [sum((x*y for x,y in zip(row,point)),F(0))-rhs for row,rhs in zip(a,b)]
def mix_witness(a,b,proposal,interior):
    x=list(map(F,proposal));z=list(map(F,interior));g=residuals(a,b,x);h=[-v for v in residuals(a,b,z)]
    if not h or min(h)<=0:raise ValueError('no exactly certified strict interior')
    required=max([F(0)]+[v/(v+slack)for v,slack in zip(g,h)if v>0]);rho=required+(1-required)/2**20;point=[(1-rho)*p+rho*q for p,q in zip(x,z)]
    assert 0<rho<=1 and max(residuals(a,b,point))<0
    return point,rho
def parameters(spec,point,job):
    scale=list(map(F,spec['scale']));w=F(spec['frequency']);delta=F(spec['radius']);gamma=F(spec['product_factor']);p=point
    values={'offset':F(spec['offset']),'a0':scale[0]*p[0],'b':scale[1]*p[1],'c':scale[2]*p[2],'d':scale[3]*p[3],'omega':w+delta*p[6]}
    relationships={'e_product_residual_normalized':p[4]-gamma*p[2]*p[6],'h_product_residual_normalized':p[5]-gamma*p[3]*p[6],'amplitude_circle_margin_normalized':1-p[2]**2-p[3]**2,'e_product_residual_m_per_s':scale[4]*p[4]-values['c']*delta*p[6],'h_product_residual_m_per_s':scale[5]*p[5]-values['d']*delta*p[6]}
    world_b=values['b']+F(job['first_velocity'][2]);world_a=values['offset']+values['a0']+F(job['first_body'][2])+F(job['first_velocity'][2])*(F(spec['reference'])-F(job['first_time']))-values['d']
    relationships.update(absolute_deck_drift=world_b,absolute_deck_intercept_at_reference=world_a)
    return values,relationships
def curve(values,reference,time):
    v={k:rational_interval(x)for k,x in values.items()};s=rational_interval(F(time)-F(reference));sn,cs=sincos(v['omega']*s)
    return v['offset']+v['a0']+v['b']*s+v['c']*sn+v['d']*(cs-1)
def exact_observation(row,job):
    return F(float(row['rel_pz']))+F(float(row['uav_pz']))-F(job['first_body'][2])-F(job['first_velocity'][2])*(F(float(row['time_s']))-F(job['first_time']))
def noise_check(values,reference,rows,job):
    half=I(3.).root()*I(.015);records=[];all_inside=True;any_outside=False
    for row in rows:
        time=F(float(row['time_s']));observed=exact_observation(row,job);value=curve(values,reference,time);residual=value-rational_interval(observed);lower=0. if float(residual.lo)<=0<=float(residual.hi)else min(abs(float(residual.lo)),abs(float(residual.hi)));upper=float(residual.magnitude());inside=upper<=float(half.lo);outside=lower>float(half.hi);all_inside&=inside;any_outside|=outside
        records.append({'time':str(time),'observed_exact':str(observed),'curve_interval':[float(value.lo),float(value.hi)],'residual_abs_lower':lower,'residual_abs_upper':upper,'noise_margin_lower':float(half.lo)-upper,'inside_certified':inside,'outside_certified':outside})
    return {'status':'STRICT_NOISE_CONSISTENCY'if all_inside else'CERTIFIED_NOISE_VIOLATION'if any_outside else'ROUNDING_UNRESOLVED','noise_half_interval':[float(half.lo),float(half.hi)],'rows':records}
def inspect(history,spec,job,raw_rows,sign):
    a,b=matrix(history,spec);q,pad=future_direction(spec,job['origin'],.05);n=len(q);events=[]
    support=lp(-sign*q,a,b,[(-1.,1.)]*n,'diagnostic_support',events)
    full_a=np.r_[a,np.eye(n),-np.eye(n)];full_b=np.r_[b,np.ones(2*n)]
    interior=lp(np.r_[np.zeros(n),1.],np.c_[full_a,-np.ones(len(full_b))],full_b,[(-1.,1.)]*n+[(None,None)],'diagnostic_strict_interior',events)
    if not np.isfinite(np.r_[support.x,interior.x,interior.fun]).all():
        return {'status':'INVALID_NUMERIC_PROPOSAL','A':full_a.tolist(),'b':full_b.tolist(),'objective':q.tolist(),'proposal_repr':repr(support.x),'interior_repr':repr(interior.x),'events':events}
    rational_a,rational_b=inequalities(full_a,full_b);data={'A':full_a.tolist(),'b':full_b.tolist(),'objective':q.tolist(),'future_pad':pad,'proposal':support.x.tolist(),'interior':interior.x[:-1].tolist(),'interior_phase':float(interior.fun),'events':events}
    try:point,rho=mix_witness(rational_a,rational_b,list(map(F,support.x)),list(map(F,interior.x[:-1])))
    except ValueError:
        data.update(status='NO_CERTIFIED_INTERIOR',maximum_exact_interior_residual=str(max(residuals(rational_a,rational_b,list(map(F,interior.x[:-1]))))));return data
    values,relationships=parameters(spec,point,job);check=noise_check(values,spec['reference'],raw_rows,job);future=curve(values,spec['reference'],F(job['origin'])+F(.05));leaf=spec['interval'];amplitude_ok=relationships['amplitude_circle_margin_normalized']>=0;frequency_ok=F(leaf[0])<=values['omega']<=F(leaf[1]);world_prior_ok=abs(relationships['absolute_deck_drift'])<=2 and abs(relationships['absolute_deck_intercept_at_reference'])<=1000
    lifted=sum((F(float(x))*v for x,v in zip(q,point)),F(0))+F(spec['offset']);difference=future-rational_interval(lifted)
    data.update(status='EXACT_FEASIBLE_OUTER_POINT',point=[str(v)for v in point],rho=str(rho),relationships={k:str(v)for k,v in relationships.items()},curve_parameters={k:str(v)for k,v in values.items()},noise_check=check,amplitude_ok=amplitude_ok,frequency_in_original_leaf=frequency_ok,absolute_deck_prior_ok=world_prior_ok,scalar_candidate_certified=bool(amplitude_ok and frequency_ok and world_prior_ok and check['status']=='STRICT_NOISE_CONSISTENCY'),future_curve_interval=[float(future.lo),float(future.hi)],lifted_future_exact=str(lifted),future_curve_minus_lifted_interval=[float(difference.lo),float(difference.hi)],not_full_world_or_control_proof=True)
    return data

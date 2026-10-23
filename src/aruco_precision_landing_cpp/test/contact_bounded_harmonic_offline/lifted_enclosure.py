"""Continuous-frequency outer sets with certified second-order Taylor remainders."""
from fractions import Fraction as F
import math
import numpy as np
from scipy.optimize import linprog
from bounded_harmonic import BOUNDS, LP_OPTIONS, PAD, basis, bound, outward, sparse, solve_channel


class EnclosureFailure(RuntimeError):
    """Operational failure with the actual LP and the complete processed prefix."""
    def __init__(self, details):
        super().__init__(details['stage']+': '+details['message'])
        self.details = details


def geometry(interval):
    lo, hi = interval
    center = (lo+hi)/2
    radius = outward(max(F(center)-F(lo), F(hi)-F(center)), 1)
    return center, radius


def lifted_basis(s, frequency, derivative=0):
    s = np.asarray(s, dtype=float); w = frequency
    sn, cs = np.sin(w*s), np.cos(w*s)
    if derivative == 0:
        last = (s*cs, -s*sn)
    elif derivative == 1:
        last = (cs-w*s*sn, -sn-w*s*cs)
    elif derivative == 2:
        last = (-2*w*sn-w*w*s*cs, -2*w*cs+w*w*s*sn)
    else:
        raise ValueError('derivative must be 0/1/2')
    return np.concatenate((basis(s, w, derivative), np.stack(last, axis=-1)), axis=-1)


def remainder(s, radius, amplitude, derivative):
    s = abs(F(s)); w = F(3)
    factor = [s*s, 2*s+w*s*s, 2+4*w*s+w*w*s*s][derivative]
    return F(amplitude)*F(radius)**2*factor/2


def matrix(times, values, noise, reference, interval, channel):
    center, radius = geometry(interval); amplitude = BOUNDS[channel][-1]
    x = lifted_basis(np.array(times)-reference, center)
    tolerance = [F(noise)+remainder(F(t)-F(reference),radius,amplitude,0)+F(PAD) for t in times]
    rhs = [outward(F(y)+eps, 1) for y,eps in zip(values,tolerance)]
    rhs += [outward(-F(y)+eps, 1) for y,eps in zip(values,tolerance)]
    extra = outward(F(amplitude)*F(radius), 1)
    return np.r_[x,-x], np.array(rhs), BOUNDS[channel]+(extra,extra)


def lp(c, a, b, bounds, stage, events=None):
    result = linprog(c, A_ub=a, b_ub=b, bounds=bounds, method='highs-ds', options=LP_OPTIONS)
    method='highs-ds'
    if not result.success and result.status==4:
        event=dict(stage=stage,c=np.asarray(c).tolist(),first_status=int(result.status),first_message=result.message)
        # 只采用事前核验的一次IPM候选；原失败状态不承担任何支持或排除资格。
        method='highs-ipm'
        result=linprog(c,A_ub=a,b_ub=b,bounds=bounds,method=method,options=LP_OPTIONS)
        event.update(replacement_method=method,replacement_status=int(result.status),replacement_message=result.message)
        if events is not None:events.append(event)
    if not result.success:
        raise EnclosureFailure(dict(stage=stage, status=int(result.status), message=result.message,
                                    c=np.asarray(c).tolist(), A_ub=a.tolist(), b_ub=b.tolist(),
                                    bounds=bounds, method=method, options=LP_OPTIONS,numerical_events=events or []))
    return result


def solve(times, values, noise, channel, origin, horizons=(.05,.25,1.), max_nodes=8191, max_depth=15):
    if len(times)<4 or len(times)!=len(values) or not np.all(np.isfinite([times,values])):
        raise ValueError('finite matching history with at least four samples required')
    if not math.isfinite(origin) or not math.isfinite(noise) or noise<=0 or channel not in range(5):
        raise ValueError('invalid origin/noise/channel')
    if tuple(horizons)!=(.05,.25,1.) or max_nodes<1 or max_depth<0 or max_depth>15:
        raise ValueError('invalid prediction or resource contract')
    if any(t>=u for t,u in zip(times,times[1:])) or times[-1]>origin or origin-times[0]>30.+1e-9:
        raise ValueError('noncausal/nonmonotone/out-of-domain history')
    if channel<2:
        return solve_channel(times,values,noise,channel,origin,horizons,max_nodes,max_depth)
    reference=(times[0]+times[-1])/2; amplitude=BOUNDS[channel][-1]
    maximum_s=max([abs(F(t)-F(reference)) for t in times]+
                  [abs(F(origin)+F(tau)-F(reference)) for tau in horizons])
    nodes=[];leaves=[];frontier=[((.1,3.),0)];best=None
    lower=np.full((3,3),np.inf);upper=-lower.copy()
    interval=None;depth=0
    try:
        while frontier and len(nodes)<max_nodes:
            interval,depth=frontier.pop();center,radius=geometry(interval)
            events=[]
            a,b,box=matrix(times,values,noise,reference,interval,channel)
            phase=lp(np.r_[np.zeros(6),1.],np.column_stack((a,-np.ones(len(b)))),b,
                     [(-v,v) for v in box]+[(None,None)],'phase1',events)
            dual=sparse(phase.ineqlin.marginals);certificate=bound(a,b,box,dual)
            node=dict(interval=list(interval),depth=depth,center=center,radius=radius,phase_value=float(phase.fun),numerical_events=events)
            nodes.append(node)
            if certificate is not None and certificate>F(1e-10):
                node.update(kind='EXACT_DUAL_PRUNED',dual=dual,lower=outward(certificate,-1));continue
            resolution_ok=remainder(maximum_s,radius,amplitude,0)<=F(noise)/64
            if not resolution_ok and depth<max_depth:
                node['kind']='SPLIT'
                frontier.extend([((center,interval[1]),depth+1),((interval[0],center),depth+1)]);continue
            node.update(kind='OUTER_LEAF',stop='NOISE_RESOLUTION' if resolution_ok else 'MAX_DEPTH',support=[])
            # 名义曲线只提供球心；安全覆盖完全由六变量外集合和余项承担。
            nominal_x=basis(np.array(times)-reference,center)
            nominal_b=np.array([outward(F(y)+F(noise)+F(PAD),1) for y in values]+
                               [outward(-F(y)+F(noise)+F(PAD),1) for y in values])
            nominal_a=np.column_stack((np.r_[nominal_x,-nominal_x],-np.ones(len(b))))
            nominal=lp(np.r_[np.zeros(4),1.],nominal_a,nominal_b,
                       [(-v,v) for v in BOUNDS[channel]]+[(None,None)],'nominal_phase1',events)
            node['nominal']=dict(phase_value=float(nominal.fun),frequency=center,coefficient=nominal.x[:-1].tolist())
            if best is None or nominal.fun<best['phase_value']:best=node['nominal']
            for derivative in range(3):
                for k,tau in enumerate(horizons):
                    objective=lifted_basis(origin+tau-reference,center,derivative)
                    pad=remainder(F(origin)+F(tau)-F(reference),radius,amplitude,derivative)+F(PAD)
                    limits=[];proofs=[]
                    for sign in [-1.,1.]:
                        candidate=lp(-sign*objective,a,b,[(-v,v) for v in box],'support',events)
                        weights=sparse(candidate.ineqlin.marginals)
                        limits.append(outward(bound(a,b,box,weights,sign*objective)+pad,1));proofs.append(weights)
                    lo,hi=-limits[0],limits[1]
                    lower[derivative,k]=min(lower[derivative,k],lo);upper[derivative,k]=max(upper[derivative,k],hi)
                    node['support'].append(dict(derivative=derivative,horizon=tau,lower=lo,upper=hi,dual=proofs))
            leaves.append(len(nodes)-1)
    except EnclosureFailure as error:
        error.details.update(channel=channel,interval=interval,depth=depth,nodes=nodes,frontier=frontier)
        raise
    shared=dict(reference=reference,noise=noise,channel=channel,nodes=nodes,frontier=frontier,
                leaves=leaves,resolution_noise_fraction=[1,64],H_s=0)
    if frontier or not leaves:
        return dict(complete=False,reason='BUDGET_EXHAUSTED' if frontier else 'EMPTY_MODEL_CLASS',**shared)
    means=[[float(basis(origin+tau-reference,best['frequency'],j)@best['coefficient']) for tau in horizons] for j in range(3)]
    return dict(complete=True,nominal=best,mean=means,lower=lower.tolist(),upper=upper.tolist(),**shared)

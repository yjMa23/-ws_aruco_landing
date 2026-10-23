"""Development-only causal outer sets; no source registration, GT, or control."""
from __future__ import annotations
from fractions import Fraction as Q
import math
import numpy as np
from scipy.optimize import linprog

PAD = 2e-10
LP_OPTIONS = dict(presolve=False, primal_feasibility_tolerance=1e-9,
                  dual_feasibility_tolerance=1e-9)
BOUNDS = ((1000., 2.), (1000., 2.), (1000., 2., 1., 1.),
          (1., 3., .35, .35), (1., 3., .35, .35))


def basis(s, frequency, derivative=0):
    s = np.asarray(s, dtype=float)
    if frequency is None:
        return np.stack((np.ones_like(s), s), axis=-1) if derivative == 0 else np.stack(
            (np.zeros_like(s), np.ones_like(s) if derivative == 1 else np.zeros_like(s)), axis=-1)
    w = frequency
    if derivative == 0:
        return np.stack((np.ones_like(s), s, np.sin(w*s), np.cos(w*s)), axis=-1)
    if derivative == 1:
        return np.stack((np.zeros_like(s), np.ones_like(s), w*np.cos(w*s), -w*np.sin(w*s)), axis=-1)
    return np.stack((np.zeros_like(s), np.zeros_like(s), -w*w*np.sin(w*s), -w*w*np.cos(w*s)), axis=-1)


def sparse(marginals):
    return [[i, float(-x)] for i, x in enumerate(marginals) if x < 0.]


def bound(a, b, box, dual, objective=None):
    """Exact rational dual bound; finite box covers stationarity residuals."""
    weights = [(i, Q(value)) for i, value in dual]
    if any(i < 0 or i >= len(b) or weight < 0 for i, weight in weights):
        raise ValueError('invalid dual')
    if len({i for i, _ in weights}) != len(weights):
        raise ValueError('duplicate dual entry')
    if objective is None:
        total = sum((weight for _, weight in weights), Q(0))
        if total <= 0: return None
        weights = [(i, weight/total) for i, weight in weights]
    ab = [sum((weight*Q(float(a[i, j])) for i, weight in weights), Q(0)) for j in range(len(box))]
    rhs = sum((weight*Q(float(b[i])) for i, weight in weights), Q(0))
    if objective is None:
        return -rhs-sum((Q(B)*abs(x) for B, x in zip(box, ab)), Q(0))
    return rhs+sum((Q(B)*abs(Q(float(c))-x) for B, c, x in zip(box, objective, ab)), Q(0))


def outward(value, direction):
    result = float(value)
    if (direction > 0 and Q(result) < value) or (direction < 0 and Q(result) > value):
        result = float(np.nextafter(result, math.inf if direction > 0 else -math.inf))
    return result


def constraints(times, values, noise, reference, interval, amplitude):
    w = None if interval is None else (interval[0]+interval[1])*.5
    half = 0. if interval is None else (interval[1]-interval[0])*.5
    s = np.asarray(times)-reference
    x = basis(s, w)
    tolerance = noise + amplitude*half*np.abs(s) + PAD
    return np.vstack((x, -x)), np.r_[np.asarray(values)+tolerance, -np.asarray(values)+tolerance]


def solve_channel(times, values, noise, channel, origin, horizons=(.05,.25,1.), max_nodes=8191, max_depth=15):
    if len(times) < 4 or len(times) != len(values) or not np.all(np.isfinite([times, values])):
        raise ValueError('finite matching history with at least four measurements required')
    if not all(a < b for a,b in zip(times,times[1:])) or times[-1] > origin or origin-times[0] > 30.+1e-9:
        raise ValueError('noncausal/nonmonotone/out-of-domain history')
    if channel not in range(5) or noise <= 0.: raise ValueError('invalid channel/noise')
    box = BOUNDS[channel];amplitude=box[-1] if channel>=2 else 0.
    reference = (times[0]+times[-1])*.5
    frontier=[(None,0)] if channel<2 else [((.1,3.),0)]
    nodes=[];leaves=[];best=None;lower=np.full((3,len(horizons)),np.inf);upper=-lower.copy()
    while frontier and len(nodes)<max_nodes:
        interval,depth=frontier.pop();a,b=constraints(times,values,noise,reference,interval,amplitude)
        phase=linprog(np.r_[np.zeros(len(box)),1.], A_ub=np.column_stack((a,-np.ones(len(b)))),
                      b_ub=b,bounds=[(-B,B)for B in box]+[(None,None)],method='highs-ds',options=LP_OPTIONS)
        if not phase.success: raise RuntimeError('phase1 operational solver failure: '+phase.message)
        dual=sparse(phase.ineqlin.marginals);certificate=bound(a,b,box,dual)
        node=dict(interval=interval,depth=depth,phase_value=float(phase.fun))
        nodes.append(node)
        if certificate is not None and certificate>Q(1e-10):
            node.update(kind='EXACT_DUAL_PRUNED',dual=dual,lower=outward(certificate,-1));continue
        if interval is not None and depth<max_depth:
            mid=(interval[0]+interval[1])*.5;node['kind']='SPLIT'
            frontier.extend([((mid,interval[1]),depth+1),((interval[0],mid),depth+1)]);continue
        node['kind']='RETAINED_LEAF';w=None if interval is None else sum(interval)*.5
        coefficient=list(map(float,phase.x[:-1]));node['coefficient']=coefficient;node['support']=[]
        if best is None or phase.fun<best['phase_value']:
            best=dict(phase_value=float(phase.fun),frequency=w,coefficient=coefficient)
        half=0. if interval is None else (interval[1]-interval[0])*.5
        for derivative in range(3):
            for k,tau in enumerate(horizons):
                s=origin+tau-reference;c=basis(s,w,derivative)
                remainder=amplitude*half*([abs(s),1.+3.*abs(s),6.+9.*abs(s)][derivative])+PAD
                limits=[];proofs=[]
                for sign in [-1.,1.]:
                    # 原低频近相关基在默认缩放后会违反原始模型；对偶界仍须精确复核。
                    lp=linprog(-sign*c,A_ub=a,b_ub=b,bounds=[(-B,B)for B in box],method='highs-ds',options=LP_OPTIONS)
                    # Outer leaf nonemptiness is not inferred from phase1 tolerance.
                    if not lp.success: raise RuntimeError('support operational solver failure: '+lp.message)
                    lam=sparse(lp.ineqlin.marginals);limit=bound(a,b,box,lam,sign*c)+Q(remainder)
                    limits.append(outward(limit,1));proofs.append(lam)
                lo,hi=-limits[0],limits[1]
                lower[derivative,k]=min(lower[derivative,k],lo);upper[derivative,k]=max(upper[derivative,k],hi)
                node['support'].append(dict(derivative=derivative,horizon=tau,lower=lo,upper=hi,dual=proofs))
        leaves.append(len(nodes)-1)
    if frontier or not leaves:
        return dict(complete=False,reason='BUDGET_EXHAUSTED'if frontier else 'EMPTY_MODEL_CLASS',nodes=nodes,frontier=frontier,
                    reference=reference,noise=noise,channel=channel)
    means=np.array([[basis(origin+tau-reference,best['frequency'],j)@best['coefficient']for tau in horizons]for j in range(3)])
    return dict(complete=True,reference=reference,noise=noise,channel=channel,nodes=nodes,frontier=[],leaves=leaves,
                nominal=best,mean=means.tolist(),lower=lower.tolist(),upper=upper.tolist())


def angles(quaternion):
    q=np.asarray(quaternion,dtype=float)
    if q.shape!=(4,) or not np.all(np.isfinite(q)) or abs(np.linalg.norm(q)-1.)>1e-8:
        raise ValueError('finite unit observation quaternion required')
    # Left multiplication by R_level inverse, as in the actual original trajectory.
    w,x,y,z=q[1],-q[0],q[3],-q[2]
    r02=2.*(x*z+w*y)
    if abs(r02)>.5: raise ValueError('observation outside canonical attitude chart')
    return [math.atan2(-2.*(y*z-w*x),1.-2.*(x*x+y*y)),math.asin(r02)]


def trajectory(channels,horizons=(.05,.25,1.)):
    if len(channels)!=5 or not all(c['complete']for c in channels):return None
    out=[]
    for k,tau in enumerate(horizons):
        m=np.array([c['mean']for c in channels]);lo=np.array([c['lower']for c in channels]);hi=np.array([c['upper']for c in channels])
        radius=np.maximum(np.abs(lo[:,:,k]-m[:,:,k]),np.abs(hi[:,:,k]-m[:,:,k]))
        roll,pitch=m[3,0,k],m[4,0,k];rd,pd=m[3,1,k],m[4,1,k];rdd,pdd=m[3,2,k],m[4,2,k]
        sr,cr=math.sin(roll/2),math.cos(roll/2);sp,cp=math.sin(pitch/2),math.cos(pitch/2)
        q=[-sr*cp,cr*cp,-sr*sp,cr*sp]
        omega=[rd,-math.cos(roll)*pd,-math.sin(roll)*pd]
        alpha=[rdd,-math.cos(roll)*pdd+math.sin(roll)*rd*pd,-math.sin(roll)*pdd-math.cos(roll)*rd*pd]
        bounds=[float(np.linalg.norm(radius[:3,0])),float(np.linalg.norm(radius[:3,1])),float(sum(radius[3:,0])),
                float(radius[3,1]+radius[4,1]+abs(pd)*radius[3,0])]
        out.append(dict(tau=tau,p=m[:3,0,k].tolist(),v=m[:3,1,k].tolist(),q=q,w=omega,alpha=alpha,bounds=bounds))
    return out

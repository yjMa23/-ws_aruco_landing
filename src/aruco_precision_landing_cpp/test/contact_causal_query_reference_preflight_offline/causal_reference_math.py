"""Same-current-P reference algebra and continuous bounds; no source/LP/GT entry."""
from fractions import Fraction as F
import math
from pathlib import Path
import sys
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_certificate_coverage_preflight_offline'))
    from coverage_math import prior,old,physical,need
    import coverage_polynomial as functions
finally:
    sys.path[:]=_saved
g=old.geometry
H=F(.16)


def affine(bounds):
    need(len(bounds)==2 and all(len(v)==2 for v in bounds),'TWO_ENDPOINT_INTERVALS');pairs=[physical.pair(v)for v in bounds];values=[[float(a),float(b)]for a,b in pairs];need(all(math.isfinite(x)for p in values for x in p),'FINITE_ENDPOINTS');p=[a/2.+b/2. for a,b in values];v=(p[1]-p[0])/.16;need(all(math.isfinite(x)for x in p+[v]),'FINITE_PUBLISHED_REFERENCE');return [p[0],v,0.]


def value(coefficients,t):
    result=F(0)
    for c in reversed(coefficients):result=result*t+c
    return result


def maximum(coefficients,period):
    need(1<=len(coefficients)<=4,'CUBIC_OR_LOWER');c=list(map(F,coefficients))+[F(0)]*(4-len(coefficients));left,right=physical.pair(period);need(0<=left<=right<=1,'ORIGINAL_CELL_TIME');result=max(value(c,left),value(c,right));a,b,d=c[1],2*c[2],3*c[3]
    if d==0:
        if b:
            t=-a/b
            if left<=t<=right:result=max(result,value(c,t))
        return result
    discriminant=b*b-4*d*a
    if discriminant<0:return result
    g.mp.iv.dps=80;root=g.mp.iv.sqrt(g.iv(discriminant))
    for sign in (-1,1):
        lo,hi=g.bounds((-g.iv(b)+sign*root)/g.iv(2*d));lo=max(lo,left);hi=min(hi,right)
        if lo<=hi:
            t=g.interval(lo,hi);evaluated=g.iv(0)
            for x in reversed(c):evaluated=evaluated*t+g.iv(x)
            result=max(result,g.bounds(evaluated)[1])
    return result


def baseline(axes,means):
    need(len(axes)==len(means)==6,'SIX_COMMON_REFERENCE_AXES');prepared=[]
    for axis,mean in zip(axes,means):
        lower=list(map(F,axis['current_lower']));upper=list(map(F,axis['current_upper']));r=list(map(F,mean));J=F(axis['physical_jerk_cap']);need(len(lower)==len(upper)==len(r)==3 and all(a<=b for a,b in zip(lower,upper))and J>=0,'ORIGINAL_ABSOLUTE_STATE_AND_JERK');low=[lower[0]-r[0],lower[1]-r[1],(lower[2]-r[2])/2,-J/6];high=[upper[0]-r[0],upper[1]-r[1],(upper[2]-r[2])/2,J/6];derivatives=[]
        for d in range(3):
            derivatives.append((low,high));low=[(j+1)*x for j,x in enumerate(low[1:])];high=[(j+1)*x for j,x in enumerate(high[1:])]
        prepared.append(derivatives)
    return [[[(-maximum([-x for x in lo],(F(k/200.),F((k+1)/200.))),maximum(hi,(F(k/200.),F((k+1)/200.))))for lo,hi in axis]for axis in prepared]for k in range(200)]


def nominal(mean,t):
    a,b,c=map(F,mean);return a+b*t+c*t*t/2


def endpoints(data,parts):
    original={};absolute=[];means=[a['curve']['mean_pva']for a in data['reference_axes']]
    for axis,records in enumerate(parts):
        models=sorted(data['axes'][axis]['models'],key=lambda m:m['id']);groups=[r for r in records if r['record']=='group'];need([r['ordinal']for r in groups]==list(range(4)),'FOUR_ORIGINAL_ENDPOINT_GROUPS');by_group=[{p['leaf']:p['upper']for p in r['proofs']}for r in groups];bounds=[]
        for leaf,m in enumerate(models):original[m['id']]=[[-F(by_group[2*e][leaf]),F(by_group[2*e+1][leaf])]for e in range(2)]
        for e,t in enumerate((F(0),H)):
            center=nominal(means[axis],t);lo=min(original[m['id']][e][0]for m in models)+center;hi=max(original[m['id']][e][1]for m in models)+center;bounds.append([physical.outward(lo,False),physical.outward(hi)])
        absolute.append(bounds)
    return original,absolute


def transported(original,models,old_means,new_means):
    need(len({m['id']for m in models})==len(models)and len(old_means)==len(new_means)==6,'ALL_ORIGINAL_MODELS_AND_REFERENCES');out={}
    for m in models:
        axis=m['axis'];need(type(axis)is int and 0<=axis<6 and m['id']in original and len(original[m['id']])==2,'SAME_ORIGINAL_AXIS_AND_TWO_ENDPOINTS');out[m['id']]=[]
        for pair,t in zip(original[m['id']],(F(0),H)):
            lo,hi=physical.pair(pair);delta=nominal(old_means[axis],t)-nominal(new_means[axis],t);out[m['id']].append([lo+delta,hi+delta])
    return out

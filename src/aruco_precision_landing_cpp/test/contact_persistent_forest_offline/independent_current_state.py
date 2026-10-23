"""Exact rational current-state reference and physical jerk remainder, no GT."""
import math
import sys
from pathlib import Path
from fractions import Fraction as F
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_native_continuous_offline'))
from verify_current_state_taylor import add,poly

KIND='current_state_taylor'
def means(curve):
    assert curve['kind']==KIND
    values=curve['mean_pva'];assert len(values)==3
    assert all(type(x)in [int,float]and math.isfinite(x)for x in [curve['reference'],*values])
    return tuple(map(F,values))
def elapsed(curve,origin,period):
    means(curve);age=F(origin)-F(curve['reference']);assert 0<=age<=1
    left,right=map(F,period);assert 0<=left<=right<=1
    return age+left,age+right
def reference(curve,origin,derivative,period):
    assert derivative in [0,1,2]
    return poly([(v,v)for v in means(curve)],derivative,elapsed(curve,origin,period))
def error(axis,origin,derivative,period):
    assert derivative in [0,1,2]
    curve=axis['curve'];center=means(curve);h=elapsed(curve,origin,period)
    lower,upper=axis['current_lower'],axis['current_upper'];assert len(lower)==len(upper)==3
    assert all(type(x)in [int,float]and math.isfinite(x)for x in [*lower,*upper,axis['physical_jerk_cap']])
    assert all(F(a)<=F(b)and F(a/2.+b/2.)==m for a,b,m in zip(lower,upper,center))
    assert axis['current_time']==curve['reference'];J=F(axis['physical_jerk_cap']);assert J>=0
    centered=[(F(a)-m,F(b)-m)for a,b,m in zip(lower,upper,center)]
    radius=J*max(map(abs,h))**(3-derivative)/math.factorial(3-derivative)
    return add(poly(centered,derivative,h),(-radius,radius))

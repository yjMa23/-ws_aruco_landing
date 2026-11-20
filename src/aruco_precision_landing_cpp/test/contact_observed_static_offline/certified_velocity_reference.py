"""Pure exact-rational current-velocity intersection; caller must certify original P inputs first."""
from fractions import Fraction as F
import math


class Rejected(ValueError):
    pass


def need(ok,why):
    if not ok:raise Rejected(why)


def number(value):
    need(type(value) in (int,float) and math.isfinite(value),'FINITE_BINARY64_REQUIRED')
    return F(value)


def pair(value):
    need(len(value)==2,'INTERVAL_SHAPE');a,b=map(number,value)
    need(a<=b,'ORDERED_INTERVAL_REQUIRED');return a,b


def velocity_error(axis,origin,period):
    """Derive the whole-cell error with exact arithmetic on the saved binary64 inputs."""
    need(number(origin)==number(axis['current_time'])==number(axis['curve']['reference']),'CURRENT_TIME_MISMATCH')
    need(axis['curve']['kind']=='current_state_taylor','CURRENT_REFERENCE_KIND')
    lower,upper,mean=axis['current_lower'],axis['current_upper'],axis['curve']['mean_pva']
    need(len(lower)==len(upper)==len(mean)==3,'CURRENT_STATE_SHAPE')
    bounds=[pair([a,b]) for a,b in zip(lower,upper)];center=list(map(number,mean))
    need(all(number(float(a)/2.+float(b)/2.)==m for (a,b),m in zip(bounds,center)),'CURRENT_MEAN_MISMATCH')
    h=pair(period);need(F(0)<=h[0]<=h[1]<=F(1),'CELL_OUTSIDE_HORIZON')
    jerk=number(axis['physical_jerk_cap']);need(jerk>=0,'NEGATIVE_PHYSICAL_JERK')
    v=tuple(x-center[1] for x in bounds[1]);a=tuple(x-center[2] for x in bounds[2])
    products=[t*x for t in h for x in a];r=jerk*max(map(abs,h))**2/2
    return v[0]+min(products)-r,v[1]+max(products)+r


def intersection(old,new):
    lo,hi=max(old[0],new[0]),min(old[1],new[1])
    need(lo<=hi,'EMPTY_CERTIFIED_VELOCITY_INTERSECTION');return lo,hi


def intersect_errors(errors,axes,origin):
    """Refine only translation d1 in independently derived200-cell errors; never read producer output."""
    need(len(errors)==200 and len(axes)==6,'COMPLETE_SIX_AXIS_200_CELLS_REQUIRED')
    result=[]
    for k,cell in enumerate(errors):
        need(len(cell)==6 and all(len(axis)==3 for axis in cell),'SIX_AXIS_THREE_DERIVATIVES')
        copied=[]
        for axis in cell:
            values=[]
            for interval in axis:
                need(len(interval)==2,'INTERVAL_SHAPE');a,b=map(F,interval)
                need(a<=b,'ORDERED_INTERVAL_REQUIRED');values.append((a,b))
            copied.append(values)
        for j in range(3):
            copied[j][1]=intersection(copied[j][1],velocity_error(axes[j],origin,[k/200.,(k+1)/200.]))
        result.append(copied)
    return result

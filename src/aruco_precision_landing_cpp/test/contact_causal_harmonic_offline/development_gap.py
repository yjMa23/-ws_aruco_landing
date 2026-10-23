"""Ideal gap support for a development-only joint ellipsoid; no control qualification."""
import math
from fractions import Fraction as F
import mpmath as mp
import numpy as np


def number(value):
    value=F(float(value));return mp.mpf(value.numerator)/value.denominator


def up(value):
    result=float(value)
    if mp.mpf(result)<value:result=math.nextafter(result,math.inf)
    return result


def terms(shape,quaternion):
    shape=np.asarray(shape)
    if shape.shape!=(12,12)or not np.isfinite(shape).all()or len(quaternion)!=4 or not np.isfinite(quaternion).all():raise ValueError('finite joint shape and rotation required')
    with mp.workdps(70):
        q=[number(v)for v in quaternion];norm=mp.sqrt(sum(v*v for v in q))
        if abs(norm-1)>mp.mpf('1e-10'):raise ValueError('unit mean rotation required')
        w,x,y,z=[v/norm for v in q];normal=[2*(x*z+w*y),2*(y*z-w*x),1-2*(x*x+y*y)]
        # PSD边际的trace严格上界λmax，避免把浮点特征值低估当成安全半径。
        trace_p=sum(number(shape[i,i])for i in range(3));trace_r=sum(number(shape[i,i])for i in range(6,9))
        if trace_p<0 or trace_r<0:raise ValueError('nonnegative marginal traces required')
        p=mp.sqrt(trace_p);r=mp.sqrt(trace_r);maximum=mp.mpf(0)
        for foot_x in [-.125,.125]:
            for foot_y in [-.132,.132]:
                indices=[0,1,2,6,7];h=[-v for v in normal]+[-number(foot_y),number(foot_x)]
                variance=sum(h[i]*number(shape[a,b])*h[j]for i,a in enumerate(indices)for j,b in enumerate(indices))
                if variance<0:raise ValueError('negative joint directional variance')
                maximum=max(maximum,mp.sqrt(variance))
        arm=mp.sqrt(number(.125)**2+number(.132)**2+number(.005)**2)
        return up(maximum),up(arm*r*r/2+r*p)


def budget(scale,linear,quadratic):
    if not all(math.isfinite(v)and v>=0 for v in [scale,linear,quadratic]):raise ValueError('finite nonnegative scale required')
    value=F(scale)*F(linear)+F(scale)**2*F(quadratic);result=float(value)
    return math.nextafter(result,math.inf)if F(result)<value else result

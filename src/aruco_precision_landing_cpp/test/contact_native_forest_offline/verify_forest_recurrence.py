"""Independent interval angle addition; the original running reader stays unchanged."""
import math
from fractions import Fraction as F
import verify_forest as reference
mp=reference.mp;iv=reference.iv;bounds=reference.bounds;mag=reference.mag
STEP=F(.05)
SIN=[iv(F((-1)**j,math.factorial(2*j+1)))for j in range(10)]
COS=[iv(F((-1)**j,math.factorial(2*j)))for j in range(11)]
SIN_ERROR=F(1,10)**21/math.factorial(21);COS_ERROR=F(1,10)**22/math.factorial(22)
def interval_error(x):return mp.iv.mpf([-iv(x).b,iv(x).b])
def trig(w,s,cache):
    key='_angle_grid'
    if key not in cache:cache[key]=([iv(0)],[iv(1)],mp.iv.sin(iv(w)*iv(STEP)),mp.iv.cos(iv(w)*iv(STEP)))
    sn,cs,sd,cd=cache[key];k=round(F(s)/STEP)
    if k<0 or k>1000:return mp.iv.sin(iv(w)*iv(s)),mp.iv.cos(iv(w)*iv(s))
    while len(sn)<=k:
        old_s,old_c=sn[-1],cs[-1];sn.append(old_s*cd+old_c*sd);cs.append(old_c*cd-old_s*sd)
    r=iv(w)*iv(F(s)-k*STEP)
    if mag(r)>F(1,10):return mp.iv.sin(iv(w)*iv(s)),mp.iv.cos(iv(w)*iv(s))
    r2=r*r;a=SIN[-1];b=COS[-1]
    for c in reversed(SIN[:-1]):a=a*r2+c
    for c in reversed(COS[:-1]):b=b*r2+c
    sr=r*a+interval_error(SIN_ERROR);cr=b+interval_error(COS_ERROR)
    return sn[k]*cr+cs[k]*sr,cs[k]*cr-sn[k]*sr
def basis(s,t,d,cache):
    key=(F(t),d)
    if key in cache:return cache[key]
    x=iv(F(t)-F(s['reference']));g=[iv(0)for _ in s['scale']]
    if d==0:g[0],g[1]=iv(1),x
    if d==1:g[1]=iv(1)
    if s['harmonic']:
        w=iv(s['frequency']);sn,cs=trig(s['frequency'],F(t)-F(s['reference']),cache)
        if d==0:g[2:6]=[sn,cs-iv(1),x*cs,-x*sn]
        if d==1:g[2:6]=[w*cs,-w*sn,cs-w*x*sn,-sn-w*x*cs]
        if d==2:g[2:6]=[-w*w*sn,-w*w*cs,-2*w*sn-w*w*x*cs,-2*w*cs+w*w*x*sn]
    if '_scale'not in cache:cache['_scale']=list(map(iv,s['scale']))
    result=[x*scale for x,scale in zip(g,cache['_scale'])];cache[key]=result;return result
def padding(s,t,d,q,cap,cache):
    key=('coefficient_error',F(t),d,tuple(q))
    if key not in cache:cache[key]=sum((mag(x-iv(y))for x,y in zip(basis(s,t,d,cache),q)),F(0))
    x=abs(F(t)-F(s['reference']));factor=[x*x,2*x+3*x*x,2+12*x+9*x*x][d]
    return cache[key]+F(cap)*F(s['radius'])**2*factor/2
if __name__=='__main__':
    reference.basis=basis;reference.padding=padding;reference.main()

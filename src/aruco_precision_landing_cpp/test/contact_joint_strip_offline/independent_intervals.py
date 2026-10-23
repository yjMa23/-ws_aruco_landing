"""Vectorized outward arithmetic and analytic queries; never calls native code."""
import math
from fractions import Fraction as F
import numpy as np
np.seterr(under='ignore')


class I:
    def __init__(self,lo=0.,hi=None):self.lo=np.asarray(lo,dtype=float);self.hi=self.lo if hi is None else np.asarray(hi,dtype=float)
    @staticmethod
    def value(x):return x if isinstance(x,I)else I(x)
    def __add__(self,x):
        x=I.value(x);return I(np.nextafter(self.lo+x.lo,-np.inf),np.nextafter(self.hi+x.hi,np.inf))
    __radd__=__add__
    def __neg__(self):return I(-self.hi,-self.lo)
    def __sub__(self,x):
        x=I.value(x);return I(np.nextafter(self.lo-x.hi,-np.inf),np.nextafter(self.hi-x.lo,np.inf))
    def __mul__(self,x):
        x=I.value(x);a,b,c,d=self.lo*x.lo,self.lo*x.hi,self.hi*x.lo,self.hi*x.hi
        return I(np.nextafter(np.minimum(np.minimum(a,b),np.minimum(c,d)),-np.inf),np.nextafter(np.maximum(np.maximum(a,b),np.maximum(c,d)),np.inf))
    __rmul__=__mul__
    def __truediv__(self,x):
        x=I.value(x);assert not np.any((x.lo<=0)&(x.hi>=0));return self*I(np.nextafter(1/x.hi,-np.inf),np.nextafter(1/x.lo,np.inf))
    def midpoint(self):return np.clip(self.lo/2+self.hi/2,self.lo,self.hi)
    def magnitude(self):return np.maximum(abs(self.lo),abs(self.hi))
    def square(self):
        low=np.where((self.lo<=0)&(self.hi>=0),0.,np.maximum(0.,np.nextafter(np.minimum(self.lo*self.lo,self.hi*self.hi),-np.inf)))
        return I(low,np.nextafter(np.maximum(self.lo*self.lo,self.hi*self.hi),np.inf))
    def root(self):
        assert np.all(self.hi>=0);return I(np.maximum(0.,np.nextafter(np.sqrt(np.maximum(0.,self.lo)),-np.inf)),np.nextafter(np.sqrt(self.hi),np.inf))


def factorial(n):
    value=I(1.)
    for k in range(2,n+1):value=value*k
    return value
SIN=[I(-1. if k%2 else 1.)/factorial(2*k+1)for k in range(10)]
COS=[I(-1. if k%2 else 1.)/factorial(2*k)for k in range(11)]
def sincos(x):
    pi2=float.fromhex('0x1.921fb54442d18p+0');k=np.rint(x.midpoint()/pi2).astype(int);r=x-I(k)*I(pi2,np.nextafter(pi2,np.inf));r2=r.square();a=SIN[-1];b=COS[-1]
    for coefficient in reversed(SIN[:-1]):a=a*r2+coefficient
    for coefficient in reversed(COS[:-1]):b=b*r2+coefficient
    es=(I(1.)/factorial(21)).hi;ec=(I(1.)/factorial(22)).hi;a=r*a+I(-es,es);b=b+I(-ec,ec)
    quadrant=k%4;answers=[a,b,-a,-b];answers2=[b,-a,-b,a]
    lower=np.select([quadrant==j for j in range(4)],[v.lo for v in answers]);upper=np.select([quadrant==j for j in range(4)],[v.hi for v in answers])
    lower2=np.select([quadrant==j for j in range(4)],[v.lo for v in answers2]);upper2=np.select([quadrant==j for j in range(4)],[v.hi for v in answers2]);fallback=r.magnitude()>1
    return I(np.where(fallback,-1.,lower),np.where(fallback,1.,upper)),I(np.where(fallback,-1.,lower2),np.where(fallback,1.,upper2))
def machin_bounds():
    def atan(x):
        partial=sum(((-1)**k*x**(2*k+1)/F(2*k+1)for k in range(32)),F(0));other=partial+x**65/F(65)
        return min(partial,other),max(partial,other)
    a,b=atan(F(1,5));c,d=atan(F(1,239));return 16*a-4*d,16*b-4*c
def rows(s,w,harmonic):
    g=[[I()for _ in range(6)]for _ in range(3)];g[0][0]=I(1.);g[0][1]=s;g[1][1]=I(1.)
    if not harmonic:return g
    sn,cs=sincos(I(w)*s);ww=I(w);w2=ww.square()
    g[0][2:]=[sn,cs-I(1.),s*cs,-s*sn]
    g[1][2:]=[ww*cs,-ww*sn,cs-ww*s*sn,-sn-ww*s*cs]
    g[2][2:]=[-w2*sn,-w2*cs,-I(2.)*ww*sn-w2*s*cs,-I(2.)*ww*cs+w2*s*sn]
    return g
def remainder(s,r,a,d):
    x=I(s.magnitude());x2=x.square();f=[x2,I(2.)*x+I(3.)*x2,I(2.)+I(12.)*x+I(9.)*x2][d]
    return (I(a)*I(r).square()*f/I(2.)).hi
def query(axis,origin,taus):
    active=[x for x in axis if x['active']];assert active
    c=np.array([x['center']for x in active]);q=np.array([x['shape']for x in active]);w=np.array([x['frequency']for x in active])[None,:];rad=np.array([x['radius']for x in active])[None,:]
    scale=active[0]['scale'];harmonic=active[0]['harmonic'];reference=active[0]['reference'];offset=active[0]['offset'];prior=active[0]['amplitude']
    if harmonic:cap=np.minimum(prior,(I(prior)*((I(c[:,2]).square()+I(c[:,3]).square()).root()+(I(q[:,2,2])+I(q[:,3,3])).root())).hi)[None,:]
    else:cap=0.
    s=I(origin)+I(np.asarray(taus)[:,None])-I(reference);g=rows(s,w,harmonic);bounds=[];leaf_bounds=[]
    for d in range(3):
        row=[g[d][j]*I(scale[j])for j in range(6)]
        if harmonic:
            for j in [4,5]:row[j]=row[j]*I(rad)
        middle=[v.midpoint()for v in row];pad=I();mean=I();variance=I()
        for i in range(6):
            pad=pad+I((row[i]-I(middle[i])).magnitude());mean=mean+I(middle[i])*I(c[None,:,i])
            for j in range(6):variance=variance+I(middle[i])*I(q[None,:,i,j])*I(middle[j])
        radius=np.nextafter(np.sqrt(variance.hi),np.inf);value=I(np.nextafter(mean.lo-radius,-np.inf),np.nextafter(mean.hi+radius,np.inf))
        error=(pad+I(remainder(s,rad,cap,d))).hi;value=value+I(offset if d==0 else 0.)+I(-error,error)
        bounds.append(np.column_stack((np.min(value.lo,axis=1),np.max(value.hi,axis=1))));leaf_bounds.append(value)
    return np.stack(bounds,axis=1),leaf_bounds,active
def gap(mean,bounds):
    n=len(mean);zero=I(np.zeros(n));one=I(np.ones(n));sy,cy=sincos(I(mean[:,3,0]));sr,cr=sincos(I(mean[:,4,0]));sp,cp=sincos(I(mean[:,5,0]))
    def multiply(a,b):return [[sum((a[i][k]*b[k][j]for k in range(3)),I())for j in range(3)]for i in range(3)]
    l=[[one,zero,zero],[zero,-one,zero],[zero,zero,-one]];rz=[[cy,-sy,zero],[sy,cy,zero],[zero,zero,one]];rx=[[one,zero,zero],[zero,cr,-sr],[zero,sr,cr]];ry=[[cp,zero,sp],[zero,one,zero],[-sp,zero,cp]]
    dz=[[-sy,-cy,zero],[cy,-sy,zero],[zero,zero,zero]];dx=[[zero,zero,zero],[zero,-sr,-cr],[zero,cr,-sr]];dy=[[-sp,zero,cp],[zero,zero,zero],[-cp,zero,-sp]]
    r=multiply(l,multiply(rz,multiply(rx,ry)));derivatives=[multiply(l,multiply(dz,multiply(rx,ry))),multiply(l,multiply(rz,multiply(dx,ry))),multiply(l,multiply(rz,multiply(rx,dy)))]
    delta=[I(bounds[:,i,0,0],bounds[:,i,0,1])-I(mean[:,i,0])for i in range(6)];p2=I();a1=I()
    for i in range(6):
        if i<3:p2=p2+I(delta[i].magnitude()).square()
        else:a1=a1+I(delta[i].magnitude())
    maximum=np.zeros(n)
    for x in [-.125,.125]:
        for y in [-.132,.132]:
            foot=[I(x),I(y),I(.005)];arm=[sum((r[i][j]*foot[j]for j in range(3)),I())for i in range(3)];linear=I()
            for i in range(3):
                linear=linear-r[i][2]*delta[i];derivative=[derivatives[i][j][2]for j in range(3)];weight=sum((derivative[j]*arm[j]for j in range(3)),I());linear=linear+weight*delta[i+3]
            radius=(I(x).square()+I(y).square()+I(.005).square()).root();error=I(linear.magnitude())+radius*a1.square()/I(2.)+a1*p2.root()+I(2e-10);maximum=np.maximum(maximum,error.hi)
    return maximum

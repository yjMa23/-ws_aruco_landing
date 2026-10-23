"""80-digit interval matrix derivation; no native producer imports."""
from fractions import Fraction as F
import mpmath as mp
mp.mp.dps=120;mp.iv.dps=80
iv=mp.iv

def f(x):
    q=F(x);return iv.mpf(q.numerator)/iv.mpf(q.denominator)
def endpoint(t):
    sign,man,exponent,_=t;return (-1 if sign else 1)*F(man)*(F(2)**exponent)
def bounds(x):return tuple(endpoint(t)for t in x._mpi_)
def interval(a,b):
    # IV endpoints have <=269 significant bits; the 120-digit context is exact for them.
    a,b=F(a),F(b);return iv.mpf([mp.mpf(a.numerator)/a.denominator,mp.mpf(b.numerator)/b.denominator])
def square(x):
    a,b=bounds(x);return interval(0 if a<=0<=b else min(a*a,b*b),max(a*a,b*b))
def norm(x):return iv.sqrt(sum((square(v)for v in x),f(0)))
def dot(x,y):return sum((a*b for a,b in zip(x,y)),f(0))
def mat(a,b):return[[sum((a[i][k]*b[k][j]for k in range(len(b))),f(0))for j in range(len(b[0]))]for i in range(len(a))]
def vec(a,x):return[dot(row,x)for row in a]
def transpose(a):return list(map(list,zip(*a)))
def rotations(theta):
    yaw,roll,pitch=theta;sy,cy=iv.sin(yaw),iv.cos(yaw);sr,cr=iv.sin(roll),iv.cos(roll);sp,cp=iv.sin(pitch),iv.cos(pitch);z=f(0);o=f(1)
    return [[cy,-sy,z],[sy,cy,z],[z,z,o]],[[o,z,z],[z,cr,-sr],[z,sr,cr]],[[cp,z,sp],[z,o,z],[-sp,z,cp]]
def chart(theta):
    rz,rx,ry=rotations(theta);return mat([[f(1),f(0),f(0)],[f(0),f(-1),f(0)],[f(0),f(0),f(-1)]],mat(rz,mat(rx,ry)))
def quaternion(q):
    length=norm(list(map(f,q)));w,x,y,z=[f(v)/length for v in q];one,two=f(1),f(2)
    return[[one-two*(y*y+z*z),two*(x*y-w*z),two*(x*z+w*y)],[two*(x*y+w*z),one-two*(x*x+z*z),two*(y*z-w*x)],[two*(x*z-w*y),two*(y*z+w*x),one-two*(x*x+y*y)]]
def chord(x):
    if bounds(x)[1]>=F('3.1415926535897932384626433832795028841971693993751'):return f(2)
    return f(2)*iv.sin(x/f(2))

def gap_reference(values):
    v=values;theta=list(map(f,v[51:54]));errors=[interval(v[54+2*j],v[55+2*j])for j in range(6)];magnitudes=[f(max(map(abs,bounds(x))))for x in errors];position=norm(magnitudes[:3]);angle=sum(magnitudes[3:],f(0));rd=chart(theta);rb=quaternion(v[6:10]);rdq=quaternion(v[24:28]);discrepancy=norm([rd[i][j]-rdq[i][j]for i in range(3)for j in range(3)]);orientation=angle+f(2)*discrepancy
    rz,rx,ry=rotations(theta);l=[[f(1),f(0),f(0)],[f(0),f(-1),f(0)],[f(0),f(0),f(-1)]];gx=[[f(0),f(0),f(0)],[f(0),f(0),f(-1)],[f(0),f(1),f(0)]];gy=[[f(0),f(0),f(1)],[f(0),f(0),f(0)],[f(-1),f(0),f(0)]];gz=[[f(0),f(-1),f(0)],[f(1),f(0),f(0)],[f(0),f(0),f(0)]];normal=[row[2]for row in rd];derivatives=[[row[2]for row in product]for product in [mat(l,mat(gz,mat(rz,mat(rx,ry)))),mat(l,mat(rz,mat(gx,mat(rx,ry)))),mat(l,mat(rz,mat(rx,mat(gy,ry))))]]
    dt=f(v[50]);up=f(v[31])+f(v[39])*dt;ur=f(v[33])+f(v[41])*dt;dp=f(v[43])*dt;dr=f(v[45])*dt;result=[]
    for x,y in [(-.125,-.132),(.125,-.132),(-.125,.132),(.125,.132)]:
        arm=[f(x)-f(.02),f(y)-f(-.01),f(.227)-f(.03)];rotation_arm=vec(rb,arm);w=[f(v[j])+rotation_arm[j]-f(v[18+j])for j in range(3)];length=norm(w);body=up+chord(ur)*norm(arm);time=dp+chord(dr)*(length+position+body+dp);radius=length*angle*angle/f(2)+angle*position+body+time;linear=dot(normal,w)-dot(normal,errors[:3])+sum((dot(d,w)*e for d,e in zip(derivatives,errors[3:])),f(0));result.append(linear+interval(-bounds(radius)[1],bounds(radius)[1]))
    return result,position,orientation

def contain(actual,expected):
    assert len(actual)==4
    for pair,e in zip(actual,expected):
        a,b=map(F,pair);lo,hi=bounds(e);assert a<=lo and b>=hi,(float(a-lo),float(b-hi))

"""Exact reference from the qualified independent endpoint linear systems."""
from fractions import Fraction as F
from functools import lru_cache
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_bounded_harmonic_offline'))
from verify_continuous_envelope import hermite,bernstein_range,evaluate

KIND='support_midpoint_hermite'
ANCHORS=tuple(map(F,[.05,.25,1.]))
def centers(curve):
    assert curve['kind']==KIND and curve['anchors']==[.05,.25,1.]
    values=tuple(tuple(map(F,row))for row in curve['centers'])
    assert len(values)==3 and all(len(row)==3 for row in values)
    return values
@lru_cache(maxsize=256)
def coefficients(values,piece,derivative):
    polynomial=[F(0)]*6
    for side,order,basis in hermite(ANCHORS[piece],ANCHORS[piece+1],0):
        for k,v in enumerate(basis):polynomial[k]+=values[order][piece+side]*v
    for _ in range(derivative):polynomial=[k*v for k,v in enumerate(polynomial)][1:]
    return tuple(polynomial or [F(0)])
def interval(curve,derivative,left,right):
    values=centers(curve);left,right=F(left),F(right)
    assert isinstance(derivative,int)and 0<=derivative<=6 and 0<=left<=right<=1
    if derivative==6:return F(0),F(0)
    if derivative<3 and left==right and left in ANCHORS:
        value=values[derivative][ANCHORS.index(left)];return value,value
    intervals=[]
    if left<ANCHORS[1]or left==right==ANCHORS[1]:
        intervals.append(bernstein_range(coefficients(values,0,derivative),left,min(right,ANCHORS[1])))
    if right>ANCHORS[1]or left==right==ANCHORS[1]:
        intervals.append(bernstein_range(coefficients(values,1,derivative),max(left,ANCHORS[1]),right))
    return min(v[0]for v in intervals),max(v[1]for v in intervals)
def scalar(curve,derivative,tau):
    values=centers(curve);tau=F(tau);assert derivative in [0,1,2]and 0<=tau<=1
    if tau in ANCHORS:return values[derivative][ANCHORS.index(tau)]
    return evaluate(coefficients(values,int(tau>ANCHORS[1]),derivative),tau)

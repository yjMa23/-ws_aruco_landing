"""Exact Bernstein/Hermite error enclosures; conditional canonical development."""
from fractions import Fraction as F
from functools import lru_cache
import math
from bounded_harmonic import BOUNDS,PAD,basis,outward,trajectory
from capture_center import square_root_up
from state_rotation_enclosure import gap_budget

TAUS=(F(.05),F(.25),F(1.))


def cell_grid():return [(F(float(i/200)),F(float((i+1)/200)))for i in range(200)]


def polynomial_range(coefficients,left,right):
    if not coefficients:raise ValueError('nonempty finite polynomial required')
    coefficients=list(map(F,coefficients));left,right=F(left),F(right)
    if left>right:raise ValueError('increasing finite interval required')
    n=len(coefficients)-1;step=right-left
    power=[sum((coefficients[k]*math.comb(k,j)*left**(k-j)*step**j for k in range(j,n+1)),F(0))for j in range(n+1)]
    bernstein=[sum((power[k]*F(math.comb(i,k),math.comb(n,k))for k in range(i+1)),F(0))for i in range(n+1)]
    return min(bernstein),max(bernstein)


def weights(derivative,h):
    if derivative==0:
        data=[(0,0,[1,0,0,-10,15,-6]),(0,1,[0,1,0,-6,8,-3]),(0,2,[0,0,F(1,2),-F(3,2),F(3,2),-F(1,2)]),
              (1,0,[0,0,0,10,-15,6]),(1,1,[0,0,0,-4,7,-3]),(1,2,[0,0,0,F(1,2),-1,F(1,2)])]
    elif derivative==1:data=[(0,1,[1,0,-3,2]),(0,2,[0,1,-2,1]),(1,1,[0,0,3,-2]),(1,2,[0,0,-1,1])]
    elif derivative==2:data=[(0,2,[1,-1]),(1,2,[0,1])]
    else:raise ValueError('derivative must be 0/1/2')
    return [(side,order,[F(v)*h**(order-derivative)for v in poly])for side,order,poly in data]


@lru_cache(maxsize=600)
def cell_weights(derivative,left,right):
    index=0 if right<=TAUS[1]else 1;a,b=TAUS[index:index+2];h=b-a
    intervals=[(index+side,order,polynomial_range(poly,(left-a)/h,(right-a)/h))for side,order,poly in weights(derivative,h)]
    power,denominator,order=[(3,720,6),(2,24,5),(1,2,4)][derivative]
    factor=(max(abs(left-a),abs(right-a))*max(abs(left-b),abs(right-b)))**power/denominator
    return intervals,order,factor


def error_cell(anchor,derivative,interval,derivative_bound):
    left,right=map(F,interval)
    if not 0<=left<=right<=1:raise ValueError('cell must lie in the frozen 0..1s horizon')
    if derivative not in range(3):raise ValueError('derivative must be 0/1/2')
    intervals,order,factor=cell_weights(derivative,left,right);lo=F(0);hi=F(0)
    for index,j,(wl,wu)in intervals:
        al,au=map(F,anchor[j][index])
        if al>au:raise ValueError('empty anchor interval')
        products=[a*w for a in [al,au]for w in [wl,wu]];lo+=min(products);hi+=max(products)
    bound=F(derivative_bound[order])
    if bound<0:raise ValueError('nonnegative derivative bound required')
    remainder=bound*factor
    return lo-remainder,hi+remainder


def derivative_caps(channel,base):
    nominal=channel['nominal'];frequency=nominal['frequency'];i=channel['channel']
    if frequency is None:return {k:F(0)for k in [4,5,6]},F(0)
    amplitude=F(square_root_up(sum((F(v)**2 for v in nominal['coefficient'][2:]),F(0))))
    true={k:F(0)for k in [4,5,6]};retained=0
    assert [r['parent_index']for r in channel['refinements']]==base['leaves']
    for record in channel['refinements']:
        if record['kind']in ['PARENT_CERTIFIED_PRUNED','EXACT_CONTRACTION_PRUNED','EXACT_TIGHTENED_PRUNED']:continue
        assert record['kind']in ['CONTRACTED_LEAF','PARENT_COVER_FALLBACK']
        retained+=1
        upper=F(base['nodes'][record['parent_index']]['interval'][1])
        cap=F(record['amplitude'])if record['kind']=='CONTRACTED_LEAF'else F(BOUNDS[i][-1])
        for k in true:true[k]=max(true[k],cap*upper**k)
    if not retained:raise ValueError('complete harmonic channel requires at least one retained leaf')
    return {k:v+amplitude*abs(F(frequency))**k for k,v in true.items()},amplitude


def predict(job,channels,bases):
    if len(channels)!=5 or len(bases)!=5 or not all(c['complete']for c in channels):raise ValueError('five complete certified channels required')
    grid=cell_grid();taus=[float(i/200)for i in range(201)];anchors=[];caps=[];amplitudes=[];nominal=[]
    for channel,base in zip(channels,bases):
        caps_i,amplitude=derivative_caps(channel,base);caps.append(caps_i);amplitudes.append(amplitude)
        anchors.append([[(F(channel['lower'][j][k])-F(channel['mean'][j][k])-F(PAD),F(channel['upper'][j][k])-F(channel['mean'][j][k])+F(PAD))for k in range(3)]for j in range(3)])
        params=channel['nominal'];mean=[[float(basis(job['origin']+tau-channel['reference'],params['frequency'],j)@params['coefficient'])for tau in taus]for j in range(3)]
        nominal.append(dict(channel=channel['channel'],complete=True,reference=channel['reference'],nominal=params,mean=mean,lower=mean,upper=mean))
    pitch=channels[4]['nominal'];pdmax=abs(F(pitch['coefficient'][1]))+amplitudes[4]*abs(F(pitch['frequency']))
    cells=[]
    for index,interval in enumerate(grid):
        error=[[error_cell(anchor,j,interval,cap)for j in range(3)]for anchor,cap in zip(anchors,caps)]
        radius=[[max(abs(lo),abs(hi))+F(PAD)for lo,hi in axis]for axis in error]
        balls=[square_root_up(sum((radius[i][j]**2 for i in range(3)),F(0)))for j in [0,1]]
        balls += [outward(radius[3][0]+radius[4][0]+F(PAD),1),outward(radius[3][1]+radius[4][1]+pdmax*radius[3][0]+F(PAD),1)]
        cells.append(dict(index=index,start=float(interval[0]),end=float(interval[1]),axis_error=[[[str(lo),str(hi)]for lo,hi in axis]for axis in error],bounds=balls))
    points=trajectory(nominal,taus)
    for k,point in enumerate(points):
        point['bounds']=cells[min(k,199)]['bounds'];point['ideal_deck_only_gap_budget_m']=gap_budget(point)
    # trajectory的临时数组只构造名义字段；实际支持在cell中，不能导出零宽支持。
    for channel in nominal:del channel['lower'],channel['upper']
    return dict(complete=True,channels=nominal,cells=cells,forecast=points,
                error_derivative_caps=[{str(k):str(v)for k,v in cap.items()}for cap in caps],nominal_amplitudes=list(map(str,amplitudes)),H_s=0)

"""Exact whole-span quadratic dominance with all model identities retained in witnesses."""
from fractions import Fraction as F
from coverage_math import need,physical
H=F(.16)


def maximum(poly,period=(F(0),H)):
    need(len(poly)==3,'QUADRATIC_SHAPE');a,b,c=map(F,poly);left,right=physical.pair(period);need(0<=left<=right<=H,'ORIGINAL_PHYSICAL_SPAN');value=lambda t:a+b*t+c*t*t;U=max(value(left),value(right))
    if c<0:
        stationary=-b/(2*c)
        if left<=stationary<=right:U=max(U,value(stationary))
    return U


def difference(a,b):return tuple(F(x)-F(y)for x,y in zip(a,b))


def functions(E0,EH,M):
    l0,u0=physical.pair(E0);lH,uH=physical.pair(EH);M=F(M);need(M>=0,'ORIGINAL_CURVATURE')
    return [(u0,(uH-u0)/H+M*H/2,-M/2),(-l0,(-lH+l0)/H+M*H/2,-M/2),((uH-l0)/H+M*H/2,-M,M/H),((u0-lH)/H+M*H/2,-M,M/H)]


def frontier(values):
    need(values and [i for i,p in values]==sorted(set(i for i,p in values)),'ORIGINAL_SORTED_UNIQUE_IDENTITIES');polys={i:tuple(map(F,p))for i,p in values};kept=[];witness={};comparisons=0
    for id_,p in values:
        dominated=None
        for j in kept:
            comparisons+=1
            if maximum(difference(p,polys[j]))<=0:dominated=j;break
        if dominated is not None:witness[id_]=dominated;continue
        survivors=[]
        for j in kept:
            comparisons+=1
            if maximum(difference(polys[j],p))<=0:witness[j]=id_
            else:survivors.append(j)
        kept=survivors+[id_]
    terminal={}
    for i in polys:
        seen=set();j=i
        while j not in kept:
            need(j in witness and j not in seen,'FINITE_DOMINANCE_CHAIN');seen.add(j);j=witness[j]
        if i!=j:comparisons+=1;need(maximum(difference(polys[i],polys[j]))<=0,'ALL_ORIGINAL_FUNCTIONS_STILL_COVERED')
        terminal[i]=j
    return dict(kept=kept,witness=witness,terminal=terminal,comparisons_including_chain_check=comparisons,original_ids=list(polys))


def intervals(models,endpoints,means):
    need(len({m['id']for m in models})==len(models)and len(means)==6,'ALL_UNIQUE_ORIGINAL_MODELS_AND_REFERENCES')
    curves=[{}for _ in range(6)];initial=[[]for _ in range(6)];caps=[F(0)]*6
    for m in sorted(models,key=lambda m:m['id']):
        axis=m['axis'];need(type(axis)is int and 0<=axis<6,'ORIGINAL_AXIS');need(m['id']not in curves[axis],'UNIQUE_ORIGINAL_MODELS');E0,EH=[physical.pair(p)for p in endpoints[m['id']]];M,a,J=physical.constants(m,means[axis]);polys=functions(E0,EH,M);curves[axis][m['id']]=polys;initial[axis].append((E0,physical.secant(E0,EH,M,(0,0)),a));caps[axis]=max(caps[axis],J)
    need(all(initial),'ALL_SIX_ORIGINAL_AXES');state=[[physical.hull([v[d]for v in axis])for d in range(3)]for axis in initial];frontiers=[[frontier([(id_,p[channel])for id_,p in sorted(axis.items())])for channel in range(4)]for axis in curves];out=[]
    for k in range(200):
        period=(F(k/200.),F((k+1)/200.));cell=[]
        for axis in range(6):
            if k<32:
                values=[max(maximum(curves[axis][id_][channel],period)for id_ in f['kept'])for channel,f in enumerate(frontiers[axis])];cell.append([(-values[1],values[0]),(-values[3],values[2]),state[axis][2]])
            else:cell.append([physical.taylor(state[axis],caps[axis],d,period)for d in range(3)])
        out.append(cell)
    work=[]
    for axis,parts in enumerate(frontiers):
        baseline=len(curves[axis])*32*4;construction=sum(f['comparisons_including_chain_check']for f in parts);evaluations=32*sum(len(f['kept'])for f in parts);work.append(dict(axis=axis,original_models=len(curves[axis]),baseline_function_extrema=baseline,dominance_checks=construction,retained_function_extrema=evaluations,total=construction+evaluations,quarter_gate=4*(construction+evaluations)<=baseline))
    return out,frontiers,work

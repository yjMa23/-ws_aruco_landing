"""Exact physical-function restrictions, secant derivatives and original full-cell geometry."""
from fractions import Fraction as F
import math
from pathlib import Path
import sys
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_demand_publication_offline'))
    import verify_publication as old
finally:
    sys.path[:]=_saved
need=old.need
H=F(.16)


def pair(value):
    need(len(value)==2,'INTERVAL_SHAPE');a,b=map(F,value);need(a<=b,'ORDERED_INTERVAL');return a,b


def hull(values):
    need(bool(values),'NONEMPTY_UNION');return min(a for a,b in values),max(b for a,b in values)


def restricted(a,b,M,period,H=H):
    a,b,M,H=map(F,(a,b,M,H));left,right=pair(period);need(M>=0 and H>0 and 0<=left<=right<=H,'PHYSICAL_CHORD_DOMAIN');lo,hi=left/H,right/H;c=M*H*H/2
    value=lambda x:a+(b-a)*x+c*x*(1-x)
    candidates=[value(lo),value(hi)]
    if c:
        middle=(b-a+c)/(2*c)
        if lo<=middle<=hi:candidates.append(value(middle))
    return max(candidates)


def secant(E0,EH,M,period,H=H):
    l0,u0=pair(E0);lH,uH=pair(EH);M,H=map(F,(M,H));a,b=pair(period);need(H>0 and M>=0 and 0<=a<=b<=H,'PHYSICAL_SECANT_DOMAIN')
    radius=M*max(t*t+(H-t)*(H-t) for t in (a,b))/(2*H)
    return (lH-u0)/H-radius,(uH-l0)/H+radius


def constants(model,mean):
    spec=model['spec'];A=F(spec['amplitude']);need(A>=0,'PHYSICAL_AMPLITUDE');w=max(map(abs,pair(model['interval']))) if spec['harmonic'] else F(0);a=F(mean[2]);acc=A*w*w if spec['harmonic'] else F(0)
    return acc+abs(a),(-acc-a,acc-a),A*w**3 if spec['harmonic'] else F(0)


def taylor(initial,J,d,period):
    h=pair(period);h2=(h[0]**2,h[1]**2);value=initial[d]
    if d==0:value=old.add(old.add(value,old.multiply(h,initial[1])),old.scale(old.multiply(h2,initial[2]),F(1,2)))
    elif d==1:value=old.add(value,old.multiply(h,initial[2]))
    r=F(J)*h[1]**(3-d)/math.factorial(3-d);return old.add(value,(-r,r))


def errors(models,endpoints,means):
    need(len(set(m['id']for m in models))==len(models),'UNIQUE_ORIGINAL_MODEL_IDS');need(len(means)==6,'SIX_ORIGINAL_REFERENCES')
    initial=[[] for _ in range(6)];caps=[F(0)]*6;prepared=[]
    for m in models:
        need(m['id'] in endpoints,'ALL_ORIGINAL_ENDPOINTS');E0,EH=[pair(v)for v in endpoints[m['id']]];axis=m['axis'];need(type(axis)is int and 0<=axis<6,'PHYSICAL_AXIS');M,acc,J=constants(m,means[axis]);state=(E0,secant(E0,EH,M,(0,0)),acc);initial[axis].append(state);caps[axis]=max(caps[axis],J);prepared.append((axis,E0,EH,M,acc))
    need(all(initial),'ALL_SIX_PHYSICAL_AXES');union=[[hull([state[d]for state in axis])for d in range(3)]for axis in initial];cells=[]
    for k in range(200):
        period=(F(k/200.),F((k+1)/200.));cell=[[taylor(union[axis],caps[axis],d,period)for d in range(3)]for axis in range(6)]
        if k<32:
            per_axis=[[]for _ in range(6)]
            for axis,E0,EH,M,acc in prepared:
                lower=-restricted(-E0[0],-EH[0],M,period);upper=restricted(E0[1],EH[1],M,period);per_axis[axis].append(((lower,upper),secant(E0,EH,M,period),acc))
            for axis in range(6):
                for d in range(3):
                    cell[axis][d]=hull([state[d]for state in per_axis[axis]])
        cells.append(cell)
    return cells


def outward(value,upper=True):
    value=F(value);rounded=float(value);need(math.isfinite(rounded),'FINITE_BINARY64_OUTER')
    if (F(rounded)<value if upper else F(rounded)>value):rounded=math.nextafter(rounded,math.inf if upper else -math.inf)
    return rounded


def snapshot(data,intervals):
    need(len(intervals)==200,'FULL200_PHYSICAL_OUTPUT');g=old.geometry;curves=[a['curve']for a in data['reference_axes']];means=[c['mean_pva']for c in curves];rates=[outward(max(abs(F(means[j][1])),abs(F(means[j][1])+F(means[j][2]))))for j in (4,5)];cells=[]
    for k,error in enumerate(intervals):
        represented=[[(F(outward(a,False)),F(outward(b)))for a,b in axis]for axis in error];radii=[[max(map(abs,e))+F(2e-10)for e in axis]for axis in represented];balls=[]
        for d in (0,1):balls.append(outward(g.bounds(g.mp.iv.sqrt(sum((g.iv(radii[j][d])**2 for j in range(3)),g.iv(0))))[1]))
        balls.append(outward(sum((radii[j][0]for j in range(3,6)),F(0))));balls.append(outward(sum((radii[j][1]for j in range(3,6)),F(0))+(F(rates[0])+F(rates[1]))*radii[3][0]+F(rates[1])*radii[4][0]+F(2e-10)))
        period=(F(k/200.),F((k+1)/200.));budget=outward(g.gap(curves,data['origin'],period,represented));task=F(data['origin'])+period[1]<=1030
        cells.append(dict(start=float(period[0]),end=float(period[1]),axis_error=[[[float(a),float(b)]for a,b in axis]for axis in represented],balls=balls,ideal_gap_budget_m=budget,inside_original_task=task,ideal_cell_sufficient=task and budget<.005))
    longest,runs=old.run(cells)
    return dict(cells=cells,rate=rates,longest_ideal_run_s=float(longest),longest_exact=str(longest),runs_exact=runs,H_s=0,not_reachable_window=True)

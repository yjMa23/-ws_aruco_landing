"""Original cap/product formula and operation order, using the existing outward reader."""
from fractions import Fraction as F
import math
from pathlib import Path
import sys
from coverage_math import physical,need,old
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_joint_strip_offline'))
    from independent_intervals import I
finally:
    sys.path[:]=_saved


def contract(spec,upper):
    need(spec['harmonic']is True and len(spec['scale'])==7 and len(upper)==2 and all(len(v)==2 for v in upper),'ORIGINAL_CONTRACTION_SHAPE');scale=list(map(float,spec['scale']));A=float(spec['amplitude']);radius=float(spec['radius']);need(all(math.isfinite(x)and x>0 for x in scale)and math.isfinite(A)and A>=0 and math.isfinite(radius)and radius>=0,'ORIGINAL_PHYSICAL_SPEC')
    values=[[physical.outward(F(v))for v in pair]for pair in upper];ranges=[[max(-1.,-v[0]),min(1.,v[1])]for v in values];need(all(a<=b for a,b in ranges),'NONEMPTY_CURRENT_COEFFICIENT_RANGE');maximum=[max(abs(a),abs(b))for a,b in ranges];root=(I(maximum[0]).square()+I(maximum[1]).square()).root();cap=min(A,float((I(scale[2])*root).hi));beta=[min(1.,float((I(radius)*I(scale[2+j])*I(maximum[j])/I(scale[4+j])).hi))for j in range(2)];need(all(math.isfinite(x)and x>=0 for x in [cap]+beta),'FINITE_ORIGINAL_CONTRACTION')
    g=old.geometry;exact=[F(v)for v in maximum];required=g.bounds(g.iv(F(scale[2]))*g.mp.iv.sqrt(g.iv(exact[0]**2+exact[1]**2)))[1];need(F(cap)>=min(F(A),required),'INDEPENDENT80_CAP_OUTER')
    for j in range(2):need(F(beta[j])>=min(F(1),F(radius)*F(scale[2+j])*exact[j]/F(scale[4+j])),'EXACT_PRODUCT_OUTER')
    return dict(ranges=ranges,amplitude=cap,beta=beta,upper_binary64=values,formula_is_current_P_next_contraction_only=True,not_original_causal_pre_cap_P=True)


def comparison(spec,baseline,candidate):
    before=contract(spec,baseline);after=contract(spec,candidate);amplitude=F(after['amplitude'])-F(before['amplitude']);beta=[F(a)-F(b)for a,b in zip(after['beta'],before['beta'])];return dict(baseline=before,candidate=after,amplitude_increase_exact=str(amplitude),beta_increase_exact=list(map(str,beta)),not_weaker=amplitude<=0 and all(v<=0 for v in beta),real_new_producer_encoding_cost=None,all_causal_P_RHS_updates_qualified=False)

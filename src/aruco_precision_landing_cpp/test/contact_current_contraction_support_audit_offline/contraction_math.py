"""Independent full-current-P contraction checks and conservative work obligations."""
from fractions import Fraction as F
import math
from pathlib import Path
import sys
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_certificate_coverage_preflight_offline'))
    from coverage_math import old,need
    import coverage_caps as caps
finally:
    sys.path[:]=_saved
I=caps.I
TIME_KEYS=set('append_s backend_whole_s basis_s build_s cache_s certify_s continuous_s envelope_construct_s initialize_s input_tree_refinement_support_nominal_json_flush_s parse_s pivot_s predict_s prepare_s refined_build_s scan_s solve_s through_frame_json_flush_s total_s whole_s'.split())


def canonical(value):
    if isinstance(value,dict):return {k:canonical(v)for k,v in value.items()if k not in TIME_KEYS}
    if isinstance(value,list):return list(map(canonical,value))
    return value


def budget(result):
    need(type(result['cached'])is bool and type(result['backend_attempted'])is bool,'ACTUAL_QUERY_FLAGS');native=result['backend_attempted'];cached=result['cached'];pivots=0;stop=None
    if cached:need(not native and result['backend']is None and 'fallback'not in result,'CACHED_WITHOUT_NUMERIC_OR_NATIVE')
    else:
        p=result['fallback'];pivots=p['pivots'];stop=p['stop'];need(type(pivots)is int and 0<=pivots<=100 and type(stop)is int and 0<=stop<=4,'ORIGINAL_NUMERIC_PROFILE')
    if native:need(result['backend']['valid']is True and result['backend']['status']==0,'ORIGINAL_RAW_FAILURE_NOT_SUCCESS')
    else:need(result['backend']is None,'NO_INVENTED_NATIVE')
    return dict(cached=int(cached),native=int(native),pivots=pivots,stop=stop,minimum_certificate_attempts=int(cached)+pivots+int(native),not_complete_work_or_runtime=True)


def context(model):
    p=model['problem'];need(p['columns']in(2,7),'ORIGINAL_DIMENSION');a,b=old.row.demand.original(model);return dict(n=p['columns'],rows=a,bounds=b)


def check_certificate(ctx,q,ids,weights,bound):
    need(len(q)==ctx['n']and len(ids)==len(weights)and len(ids)==len(set(ids))and all(type(i)is int and 0<=i<len(ctx['rows'])for i in ids),'COMPLETE_ORIGINAL_CERTIFICATE_SHAPE');q=list(map(F,q));w=list(map(F,weights));need(all(x>=0 for x in w),'NONNEGATIVE_ORIGINAL_MASS');residual=[x-sum((v*ctx['rows'][i][k]for i,v in zip(ids,w)),F(0))for k,x in enumerate(q)];rhs=sum((v*ctx['bounds'][i]for i,v in zip(ids,w)),F(0));upper=rhs+sum(map(abs,residual),F(0));need(F(bound)>=upper,'ORIGINAL_FULL_RHS_UNITBOX_RESIDUAL_BOUND')
    mp=old.geometry.mp;mp.mp.dps=80;f=lambda x:mp.mpf(F(x).numerator)/F(x).denominator;cross=sum(f(v)*f(ctx['bounds'][i])for i,v in zip(ids,w))+sum(abs(f(x)-sum(f(v)*f(ctx['rows'][i][k])for i,v in zip(ids,w)))for k,x in enumerate(q));need(abs(cross-f(upper))<=mp.mpf('1e-40')*max(1,abs(f(upper))),'INDEPENDENT80_CERTIFICATE')
    return dict(rows=ids,weights_exact=list(map(str,w)),residual_exact=list(map(str,residual)),rhs_exact=str(rhs),upper_exact=str(upper),original_published_upper=bound,not_LP_optimality_or_health=True)


def rhs_update(source,initial,times,amplitude,proposal_products):
    p=source['problem'];n=p['columns'];m0=initial['initial_rows'];k0=initial['initial_samples'];N=source['samples'];spec=source['spec'];A=spec['amplitude'];radius=spec['radius'];need(n==7 and type(m0)is int and type(k0)is int and 0<k0<=N==len(times)and m0>=12+2*k0+4 and len(p['a'])==n*len(p['b'])and len(p['b'])==m0+2*n+2*(N-k0),'ORIGINAL_STABLE_BOX_AND_OBSERVATION_SHAPE');need(all(math.isfinite(x)for x in p['a']+p['b']+list(times)+[A,radius,amplitude,spec['reference']]+list(proposal_products))and 0<=amplitude<=A and radius>=0 and len(proposal_products)==2 and all(0<=x<=1 for x in proposal_products)and all(a<b for a,b in zip(times,times[1:])),'FINITE_MONOTONE_CONTRACTION')
    for j in range(n):
        for side,sign in enumerate((1.,-1.)):
            row=m0+2*j+side;need(old.same(p['a'][row*n:(row+1)*n],[sign if k==j else 0. for k in range(n)])and p['b'][row]==1.,'STABLE_MIDDLE_UNITBOX_NOT_REORDERED')
    result=p['b'].copy();difference=(I(A)-I(amplitude))*I(radius).square()*(I(times)-I(spec['reference'])).square()/I(2.)
    # Original harmonic observations follow twelve prior faces; initial box stays in the middle.
    for k in range(N):
        first=12+2*k if k<k0 else m0+2*n+2*(k-k0);delta=I(float(difference.lo[k]),float(difference.hi[k]))
        for side in range(2):
            row=first+side;upper=float((I(p['b'][row])-delta).hi);need(math.isfinite(upper),'FINITE_ORIGINAL_RHS_UPDATE');result[row]=upper if upper<p['b'][row]else p['b'][row]
    for j in range(2):
        row=m0-4+2*j;need(old.same(p['b'][row:row+2],[p['b'][row]]*2)and 0<=p['b'][row]<=1,'ORIGINAL_PARENT_PRODUCT_BOUND')
        for side,sign in enumerate((1.,-1.)):
            i=row+side;need(old.same(p['a'][i*n:(i+1)*n],[sign if k==4+j else 0. for k in range(n)]),'ORIGINAL_PRODUCT_FACES');result[i]=min(p['b'][i],proposal_products[j])
    return result

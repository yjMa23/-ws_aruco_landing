"""Only real past dual weights; no basis search, primal feasibility or producer qualification."""
from fractions import Fraction as F
import math
from pathlib import Path
import sys
_saved=sys.path.copy()
try:
    sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_certificate_coverage_preflight_offline'))
    from coverage_math import old,need,physical
    import coverage_caps as caps
finally:
    sys.path[:]=_saved


def signature(spec):
    names=('first','reference','offset','frequency','radius','harmonic','product_factor')
    return tuple(spec[k]for k in names)+tuple(spec['scale'])


def selected(r,initial):
    need(type(initial)is int and initial>=0 and all(math.isfinite(x)for x in r['q']),'FINITE_ORIGINAL_SUPPORT');n=len(r['q']);need(n in (2,7),'ORIGINAL_DIMENSION');source='sparse';rows=r['rows'];weights=r['weights'];bound=r['sparse_bound'];negative=0
    if r['backend_attempted']:
        b=r['backend'];need(b['valid']is True and b['status']==0 and b['bound']is not None,'NO_FAILED_BACKEND_SUCCESS');need(r['bound']==min(bound,b['bound']),'ORIGINAL_SELECTED_BOUND')
        if r['used_backend']:
            need(all(math.isfinite(v)for v in b['dual']),'FINITE_ORIGINAL_BACKEND_DUAL');pairs=[(i if i<initial else i+2*n,v)for i,v in enumerate(b['dual'])if v>0];rows=[i for i,v in pairs];weights=[v for i,v in pairs];bound=b['bound'];source='adopted_backend';negative=sum(v<0 for v in b['dual'])
    else:need(r['backend']is None and r['used_backend']is False,'NO_INVENTED_BACKEND')
    need(bound==r['bound']and math.isfinite(bound),'ORIGINAL_RETURNED_PROOF');need(len(rows)==len(weights)and len(set(rows))==len(rows)and all(type(i)is int and i>=0 for i in rows)and all(math.isfinite(v)and v>=0 for v in weights),'ORIGINAL_NONNEGATIVE_WEIGHTS')
    return dict(q=r['q'],rows=rows,weights=weights,original_bound=bound,source=source,original_backend_negative_entries=negative)


def upper(q,a,b,weights):
    need(len(a)==len(b)==len(weights)and all(len(row)==len(q)for row in a),'COMPLETE_CERTIFICATE_SHAPE');q=list(map(F,q));w=list(map(F,weights));need(all(v>=0 for v in w),'NONNEGATIVE_PAST_MASS');residual=[v-sum((x*F(row[j])for row,x in zip(a,w)),F(0))for j,v in enumerate(q)];value=sum((x*F(y)for x,y in zip(w,b)),F(0))+sum(map(abs,residual),F(0));return value,residual


def reuse(model,saved,target_frame):
    p=model['problem'];n=p['columns'];m=len(p['b']);need(type(target_frame)is int and type(saved['frame'])is int and 0<=saved['frame']<target_frame,'STRICTLY_PAST_FRAME');need(saved['key']==model['key']and tuple(saved['signature'])==signature(model['spec']),'SAME_COORDINATE_GENERATION_AND_SPEC');need(type(saved['revision'])is int and 0<=saved['revision']<=model['revision']and 0<saved['samples']<=model['samples'],'SAME_PAST_REVISION_AND_SAMPLES');need(len(saved['q'])==n and len(p['a'])==m*n and all(math.isfinite(x)for x in p['a']+p['b']),'COMPLETE_FINITE_CURRENT_P');ids=saved['rows'];need(len(ids)==len(set(ids))and len(ids)==len(saved['a'])==len(saved['b'])==len(saved['weights'])and all(type(i)is int and 0<=i<m for i in ids),'STABLE_RETAINED_ROW_IDS')
    before,_=upper(saved['q'],saved['a'],saved['b'],saved['weights']);need(before<=F(saved['original_bound']),'ORIGINAL_FULL_RESIDUAL_BOUND');a=[p['a'][i*n:(i+1)*n]for i in ids];b=[p['b'][i]for i in ids];need(all(old.same(x,y)for x,y in zip(a,saved['a'])),'UNCHANGED_A_BITS_IN_RETAINED_ORDER');need(all(F(x)<=F(y)for x,y in zip(b,saved['b'])),'SELECTED_RHS_ONLY_TIGHTENS');value,residual=upper(saved['q'],a,b,saved['weights']);need(value<=before,'VALID_SAME_QUERY_MONOTONE_UPPER')
    mp=old.geometry.mp;mp.mp.dps=80;v=lambda x:mp.mpf(F(x).numerator)/F(x).denominator;cross=sum(v(w)*v(y)for w,y in zip(saved['weights'],b))+sum(abs(v(q)-sum(v(w)*v(row[j])for w,row in zip(saved['weights'],a)))for j,q in enumerate(saved['q']));need(abs(cross-v(value))<mp.mpf('1e-40')*max(1,abs(v(value))),'INDEPENDENT80_CURRENT_RESIDUAL')
    return dict(rows=ids,weights_exact=[str(F(w))for w in saved['weights']],residual_exact=list(map(str,residual)),upper_exact=str(value),old_exact_upper=str(before),old_frame=saved['frame'],old_revision=saved['revision'],current_revision=model['revision'],stable_middle_box_not_reordered=True,whole_previous_P_monotonicity='UNKNOWN',current_P_certificate_valid=True,model_health=False,LP_tight=False)


def apply_pool(states,event):
    key=tuple(event[k]for k in ('episode','axis','axis_generation','leaf'));need(all(type(v)is int and v>=0 for v in key)and key[1]<6,'EXACT_LIFECYCLE_KEY')
    if event['record']=='rhs_event':
        need(key in states,'RHS_WITHOUT_ORIGINAL_CONTEXT');s=states[key];need(event['previous_revision']==s['revision']and event['rhs_revision']==s['revision']+1,'RHS_REVISION_ORDER');s['revision']+=1;return s
    need(event['row_pool_incremental']is True and type(event['rhs_revision'])is int and event['rhs_revision']>=0,'REAL_VERSIONED_ROW_POOL');s=states.setdefault(key,dict(signature=signature(event['spec']),revision=0,rows={}));need(s['signature']==signature(event['spec'])and s['revision']==event['rhs_revision'],'UNCHANGED_COORDINATES_AND_CURRENT_RHS');seen=set();n=len(event['spec']['scale'])
    for row in event['row_pool']:
        i=row['id'];need(type(i)is int and i>=0 and i not in seen and math.isfinite(row['b']),'FINITE_UNIQUE_ROW');seen.add(i)
        if 'a'in row:need(i not in s['rows']and len(row['a'])==n and all(math.isfinite(v)for v in row['a']),'FIRST_ORIGINAL_A');a=row['a']
        else:
            need(i in s['rows']and s['rows'][i]['revision']<s['revision']and row['b']<=s['rows'][i]['b'],'MONOTONE_RHS_REFRESH');a=s['rows'][i]['a']
        s['rows'][i]=dict(a=a,b=row['b'],revision=s['revision'])
    return s


def snapshot(event,state):
    need(event['record']in ('cap_event','product_support_event')and len(event['supports'])==4,'FOUR_ACTUAL_CHANGED_CONTRACTION_SUPPORTS');out=[];n=len(event['spec']['scale']);need(n==7,'ORIGINAL_HARMONIC_COEFFICIENTS')
    for j,r in enumerate(event['supports']):
        q=[0.]*n;q[2+j//2]=(-1.,1.)[j%2];need(old.same(r['q'],q),'FIXED_SAME_COEFFICIENT_QUERY');p=selected(r,event['initial_rows']);need(all(i in state['rows']and state['rows'][i]['revision']==event['rhs_revision']for i in p['rows']),'NO_MISSING_OR_STALE_CONSUMED_ROW');rows=[state['rows'][i]for i in p['rows']];p.update(key=[event[k]for k in ('episode','axis','axis_generation','leaf')],signature=list(signature(event['spec'])),frame=event['frame_id'],revision=event['rhs_revision'],samples=event['samples'],initial_rows=event['initial_rows'],a=[r['a'].copy()for r in rows],b=[r['b']for r in rows]);out.append(p)
    return out

"""One recorded family only: exact projection, complete negative expansion and full-P check."""
from fractions import Fraction as F
from coverage_math import need,old,solve


def prepare(model,family):
    n=model['problem']['columns'];need(n in (2,7),'ORIGINAL_DIMENSION');rows,bounds=old.row.demand.original(model);ctx=dict(id=model['id'],revision=model['revision'],rows=rows,bounds=bounds,n=n,ids=[],reason='no_recorded_position_family',reverse={})
    if family is None:return ctx
    need(family['axis']==model['axis']and family['columns']==n and family['original_rows']==len(model['problem']['b']),'SAME_ORIGINAL_FAMILY_P');ids=family['rows'];need(0<len(ids)<=n and len(set(ids))==len(ids)and all(type(i)is int and 0<=i<len(rows)for i in ids),'RECORDED_FAMILY_ROWS');B=[rows[i]for i in ids];G=[[sum((a*b for a,b in zip(x,y)),F(0))for y in B]for x in B]
    if solve(G,[F(0)]*len(ids))is None:ctx['reason']='exact_row_rank_deficient';return ctx
    ctx.update(ids=ids,B=B,G=G,reason='exact_full_row_rank');return ctx


def opposites(ctx,row):
    if row in ctx['reverse']:return ctx['reverse'][row]
    rows=ctx['rows'];m=len(ctx['bounds'])-2*ctx['n'];need(type(row)is int and 0<=row<len(rows),'ORIGINAL_REVERSE_ROW');target=rows[row];result=[]
    for j in range(max(0,row-3),min(len(rows),row+4)):
        if j!=row and all(a==-b for a,b in zip(rows[j],target)):result=[j];break
    if not result:
        for first in range(max(0,row-3),min(row,m-4)+1):
            if all((lambda a:a[0]==-a[3]and a[1]==-a[2])(sorted(rows[i][k]for i in range(first,first+4)))for k in range(ctx['n'])):result=[j for j in range(first,first+4)if j!=row];break
    if result:need(all(sum((rows[i][k]for i in result),F(0))==-target[k]for k in range(ctx['n'])),'EXACT_ORIGINAL_REVERSE_IDENTITY')
    ctx['reverse'][row]=result;return result


def make(ctx,q,weights,selected):
    weights={i:w for i,w in weights.items()if w};ids=sorted(weights);w=[weights[i]for i in ids];r=[x-sum((v*ctx['rows'][i][k]for i,v in zip(ids,w)),F(0))for k,x in enumerate(q)];U=sum((v*ctx['bounds'][i]for i,v in zip(ids,w)),F(0))+sum(map(abs,r),F(0))
    return dict(id=ctx['id'],revision=ctx['revision'],rows=ids,weights_exact=list(map(str,w)),residual_exact=list(map(str,r)),upper_exact=str(U),selected=selected,basis_eligible=bool(ctx['ids']),basis_reason=ctx['reason'],LP_tight_or_health=False,same_Eigen_float_bits=False)


def certificate(ctx,query):
    need(query['id']==ctx['id']and query['revision']==ctx['revision']and len(query['q'])==ctx['n']and F(query['constant_exact'])==0,'SAME_CURRENT_ZERO_CONSTANT_QUERY');q=list(map(F,query['q']));box=make(ctx,q,{},'unit_box')
    if not ctx['ids']:return box
    rhs=[sum((a*x for a,x in zip(row,q)),F(0))for row in ctx['B']];lam=solve(ctx['G'],rhs);need(lam is not None,'FIXED_CURRENT_FULL_RANK')
    mp=old.geometry.mp;mp.mp.dps=80;v=lambda x:mp.mpf(x.numerator)/x.denominator
    try:independent=mp.lu_solve(mp.matrix([[v(x)for x in row]for row in ctx['G']]),mp.matrix([v(x)for x in rhs]))
    except(ZeroDivisionError,ValueError):box['basis_reason']='eighty_digit_unresolved';box['basis_eligible']=False;return box
    need(all(abs(a-v(b))<=mp.mpf('1e-40')*max(1,abs(v(b)))for a,b in zip(independent,lam)),'INDEPENDENT80_PROJECTION')
    weights={}
    for i,w in zip(ctx['ids'],lam):
        rows=[i]if w>=0 else opposites(ctx,i)
        if w<0 and not rows:box['basis_reason']='recorded_reverse_not_eligible';box['basis_eligible']=False;return box
        for row in rows:weights[row]=weights.get(row,F(0))+abs(w)
    candidate=make(ctx,q,weights,'single_recorded_position_family');need(all(F(w)>=0 for w in candidate['weights_exact']),'COMPLETE_NONNEGATIVE_EXPANSION');return candidate if F(candidate['upper_exact'])<F(box['upper_exact'])else box


def check(model,query,proof):
    need(proof['id']==model['id']==query['id']and proof['revision']==model['revision']==query['revision']and proof['LP_tight_or_health']is False and proof['same_Eigen_float_bits']is False,'NO_VERSION_OR_HEALTH_SUBSTITUTION');rows,bounds=old.row.demand.original(model);q=list(map(F,query['q']));ids=proof['rows'];weights=list(map(F,proof['weights_exact']));need(len(q)==model['problem']['columns']and len(ids)==len(weights)and ids==sorted(set(ids))and all(type(i)is int and 0<=i<len(rows)for i in ids)and all(w>=0 for w in weights),'FULL_NONNEGATIVE_ORIGINAL_ROWS');r=[a-sum((w*rows[i][k]for i,w in zip(ids,weights)),F(0))for k,a in enumerate(q)];need(list(map(F,proof['residual_exact']))==r,'FULL_EXACT_UNITBOX_RESIDUAL');U=F(query['constant_exact'])+sum((w*bounds[i]for i,w in zip(ids,weights)),F(0))+sum(map(abs,r),F(0));need(F(proof['upper_exact'])==U,'EXACT_FULL_RHS_AND_RESIDUAL_UPPER');return U

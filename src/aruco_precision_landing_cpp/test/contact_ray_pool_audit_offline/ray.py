"""Exact ideal scalar-ray necessary screen; never a live prediction source."""
from fractions import Fraction as F
import math


def need(ok,why):
    if not ok:raise ValueError(why)


def exact(x):
    need(type(x)in (int,float,str,F),'exact real type')
    if type(x)is float:need(math.isfinite(x),'finite real')
    return F(x)


def original(model):
    p=model['problem'];n=p['columns'];need(type(n)is int and n in (2,7)and len(p['b'])<=2048 and len(p['a'])==len(p['b'])*n,'original shape')
    need(type(model['id'])is int and model['id']>=0 and type(model['revision'])is int and model['revision']>=0,'model identity')
    a=list(map(exact,p['a']));b=list(map(exact,p['b']));rows=[a[k:k+n]for k in range(0,len(a),n)]
    for k in range(n):
        for sign in (1,-1):rows.append([F(sign if j==k else 0)for j in range(n)]);b.append(F(1))
    return rows,b


def coefficients(model,rows,weights):
    a,b=original(model);need(len(rows)==len(weights)<=model['problem']['columns'] and len(set(rows))==len(rows)and all(type(i)is int and 0<=i<len(a)for i in rows),'original sparse row ids');w=list(map(exact,weights));need(all(x>0 for x in w),'strictly positive recorded nonzeros')
    return [sum((value*a[i][k]for i,value in zip(rows,w)),F(0))for k in range(model['problem']['columns'])],sum((value*b[i]for i,value in zip(rows,w)),F(0))


def minimum(q,constant,v,beta):
    q=list(map(exact,q));v=list(map(exact,v));constant=exact(constant);beta=exact(beta);need(len(q)==len(v)and len(q)in (2,7),'query shape')
    if beta+sum(map(abs,v))<0:return None
    candidates={F(0),F(1)};candidates.update(x/y for x,y in zip(q,v)if y and x/y>=0)
    def value(alpha):return constant+alpha*beta+sum((abs(x-alpha*y)for x,y in zip(q,v)),F(0))
    upper,alpha=min((value(alpha),alpha)for alpha in candidates)
    return dict(alpha=str(alpha),upper=str(upper),fixed_one_upper=str(value(F(1))))


def check(model,q,constant,rows,weights,result):
    """Independently verify optimality by subgradients, not breakpoint enumeration."""
    v,beta=coefficients(model,rows,weights);q=list(map(exact,q));need(len(q)==len(v),'current q dimension');alpha=exact(result['alpha']);need(alpha>=0 and beta+sum(map(abs,v))>=0,'nonnegative bounded ray');left=right=beta;value=exact(constant)+alpha*beta
    for x,y in zip(q,v):
        residual=x-alpha*y;value+=abs(residual)
        if residual:left-=y*(1 if residual>0 else-1);right-=y*(1 if residual>0 else-1)
        else:left-=abs(y);right+=abs(y)
    need(value==exact(result['upper']),'original full row box residual value');need(right>=0 and (alpha==0 or left<=0),'convex optimum subgradient');need(exact(result['fixed_one_upper'])==exact(constant)+beta+sum((abs(x-y)for x,y in zip(q,v)),F(0)),'fixed original weights comparison')
    return value


def scan(models,constants,records,final_lowers):
    """Before each historical query use only earlier actually paid same-owner rays."""
    pool=[];result=[];seen=set();last_group=-1;model_rows=[original(m)for m in models]
    for record in records:
        if record['record']!='upper':continue
        group,leaf=record['group'],record['leaf'];need(type(group)is int and group in (0,1)and last_group<=group<=last_group+1 and type(leaf)is int and 0<=leaf<len(models),'ordered query identity');need((group,leaf)not in seen,'no duplicate current query');seen.add((group,leaf));last_group=group;model=models[leaf];q=list(map(exact,record['q']));need(record['admitted']is True and type(record['revision'])is int and record['revision']==model['revision'] and len(q)==model['problem']['columns'],'current query version');constant=exact(constants[group,leaf]);unit=constant+sum(map(abs,q));best=unit;direct=unit;chosen=None;unsupported=0
        a,b=model_rows[leaf]
        for source in pool:
            ids=source['rows'];w=list(map(exact,source['weights']));need(all(i<len(a)for i in ids),'same original row structure');v=[sum((value*a[i][k]for i,value in zip(ids,w)),F(0))for k in range(len(q))];beta=sum((value*b[i]for i,value in zip(ids,w)),F(0));answer=minimum(q,constant,v,beta)
            if answer is None:unsupported+=1;continue
            direct=min(direct,exact(answer['fixed_one_upper']))
            if exact(answer['upper'])<best:best=exact(answer['upper']);chosen=dict(source=source,**answer)
        need(type(record['total_s'])in (int,float)and math.isfinite(record['total_s'])and record['total_s']>=0 and type(record['raw']['backend_attempted'])is bool,'actual finite original costs');lower=exact(final_lowers[group]);threshold=lower+F(1e-9)*max(F(1),abs(lower));result.append(dict(group=group,leaf=leaf,revision=record['revision'],q=record['q'],constant=str(constant),pool_before=len(pool),upper=str(best),direct_upper=str(direct),optimistic_final_L=str(lower),covered=best<=threshold,direct_covered=direct<=threshold,selected=chosen,unsupported_rays=unsupported,paid_upper_ms=record['total_s']*1000,native_was_attempted=record['raw']['backend_attempted']))
        # 先完成当前查询诊断，再登记原本次upper；被乐观覆盖也仍保留原实际池，不能叫新在线收益。
        w=record['weights'];need(len(w)==len(a)and all(exact(x)>=0 for x in w),'complete original nonnegative oracle');ids=[i for i,x in enumerate(w)if exact(x)>0];need(len(ids)<=len(q),'original sparse at most n');pool.append(dict(event=len(result)-1,group=group,leaf=leaf,revision=record['revision'],rows=ids,weights=[w[i]for i in ids]))
    return result

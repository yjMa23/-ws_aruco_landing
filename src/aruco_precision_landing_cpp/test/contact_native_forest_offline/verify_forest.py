"""Independent physical-row intervals and exact consumed certificates/forest coverage."""
import argparse,csv,hashlib,json,lzma,math,os
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
mp.iv.dps=80
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def iv(x):
    x=F(x);return mp.iv.mpf(x.numerator)/mp.iv.mpf(x.denominator)
def bounds(x):
    def f(v):
        sign,mantissa,exponent,_=v;return F(-mantissa if sign else mantissa)*F(2)**exponent
    return tuple(map(f,x._mpi_))
def mag(x):return max(map(abs,bounds(x)))
def save(p,x):
    with p.open('x')as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def faces(ranges,gamma):
    g=F(gamma);out=[]
    for j,k,(l,u)in zip([2,3],[4,5],ranges):
        l,u=F(l),F(u)
        for sign,rhs in [(1,u),(-1,-l)]:
            q=[F(0)]*7;q[j]=F(sign);out.append((q,rhs))
        for c,e,v,rhs in [(-g,-1,g*l,-g*l),(g,-1,g*u,g*u),(g,1,-g*u,g*u),(-g,1,-g*l,-g*l)]:
            q=[F(0)]*7;q[j],q[k],q[6]=c,F(e),v;out.append((q,rhs))
    return out
def verify_extra(a,b,ranges,gamma):
    expected=faces(ranges,gamma);assert len(a)==84 and len(b)==12
    for i,(q,rhs)in enumerate(expected):
        actual=list(map(F,a[7*i:7*i+7]));required=rhs+sum((abs(x-y)for x,y in zip(q,actual)),F(0));assert F(b[i])>=required and F(b[i])-required<F(1e-8)
def prior_rows(s):
    n=len(s['scale']);out=[]
    if n==2:return out
    g=F(s['product_factor'])
    for c,k in [(2,4),(3,5)]:
        for sign in [-1,1]:
            for side in [-1,1]:
                q=[F(0)]*7;q[k]=F(side);q[c]=sign*g;q[6]=-side*sign*g;out.append((q,g))
    for c in [-1,1]:
        for d in [-1,1]:
            q=[F(0)]*7;q[2],q[3]=F(c),F(d);out.append((q,None))
    return out
def basis(s,t,d,cache):
    key=(F(t),d)
    if key in cache:return cache[key]
    x=iv(F(t)-F(s['reference']));g=[iv(0)for _ in s['scale']]
    if d==0:g[0],g[1]=iv(1),x
    if d==1:g[1]=iv(1)
    if s['harmonic']:
        w=iv(s['frequency']);sn,cs=mp.iv.sin(w*x),mp.iv.cos(w*x)
        if d==0:g[2:6]=[sn,cs-iv(1),x*cs,-x*sn]
        if d==1:g[2:6]=[w*cs,-w*sn,cs-w*x*sn,-sn-w*x*cs]
        if d==2:g[2:6]=[-w*w*sn,-w*w*cs,-2*w*sn-w*w*x*cs,-2*w*cs+w*w*x*sn]
    result=[x*iv(scale)for x,scale in zip(g,s['scale'])];cache[key]=result;return result
def padding(s,t,d,q,cap,cache):
    x=abs(F(t)-F(s['reference']));factor=[x*x,2*x+3*x*x,2+12*x+9*x*x][d]
    return sum((mag(x-iv(y))for x,y in zip(basis(s,t,d,cache),q)),F(0))+F(cap)*F(s['radius'])**2*factor/2
def verify_pool(records,s,h,cap,extra_a,extra_b,cache):
    n=len(s['scale']);prior=prior_rows(s);m=len(prior)+2*len(h['times'])+len(extra_b);pool={}
    for row in records:
        index=row['id'];assert index not in pool and 0<=index<m+2*n;actual=list(map(F,row['a']));rhs=F(row['b']);assert len(actual)==n
        if index>=m:
            q=[F(0)]*n;q[(index-m)//2]=F(1 if(index-m)%2==0 else-1);assert actual==q and rhs==1
        elif index<len(prior):
            q,expected=prior[index];assert actual==q
            if expected is None:assert rhs*rhs>=2 and float(rhs)-math.sqrt(2)<1e-12
            else:assert rhs==expected
        elif index<len(prior)+2*len(h['times']):
            k=(index-len(prior))//2;sign=1 if(index-len(prior))%2==0 else-1;q=[x*sign for x in actual];t=h['times'][k];required=sign*(F(h['values'][k])-F(s['offset']))+F(h['errors'][k])+padding(s,t,0,q,cap,cache);assert rhs>=required and rhs-required<F(1e-8),(index,'row underbound',float(rhs-required))
        else:
            k=index-len(prior)-2*len(h['times']);assert actual==list(map(F,extra_a[k*n:k*n+n]))and rhs==F(extra_b[k])
        pool[index]=(actual,rhs)
    return pool,m
def cert(c,pool,q,phase=False):
    ids=c['rows'];weights=list(map(F,c['weights']));assert len(ids)==len(weights)and len(set(ids))==len(ids);n=len(q);columns=[F(0)]*n;rhs=F(0);total=F(0)
    for index,weight in zip(ids,weights):
        assert weight>=0 and index in pool;a,b=pool[index];total+=weight;rhs+=weight*b
        for j in range(n):columns[j]+=weight*a[j]
    if phase:
        assert total>0;exact=(-rhs-sum(map(abs,columns),F(0)))/total;assert F(c['bound'])<=exact
    else:
        exact=rhs+sum((abs(F(v)-x)for v,x in zip(q,columns)),F(0));assert F(c['bound'])>=exact
    return 1
def phase_check(p,pool,n):
    if p['pruned']:
        assert p['valid']and p['status']==0 and p['certificate']is not None;cert(p['certificate'],pool,[0.]*n,True);assert p['certificate']['bound']>1e-10;return 1
    return 0
def support_check(r,pool):
    assert r['bound']==r['certificate']['bound'];assert len(r['q'])in [2,7];assert r['pivots']<=100;return cert(r['certificate'],pool,r['q'])
def verify_spec(x,h,axis):
    s=x['spec'];harm=axis==2 or axis>=4;n=7 if harm else 2;assert s['harmonic']==harm and len(s['scale'])==n;assert s['first']==s['reference']==h['times'][0]and s['offset']==h['values'][0];assert s['scale'][0]==h['errors'][0]and s['scale'][1]==[8.,8.,8.,4.,3.,3.][axis]
    if harm:
        a=1. if axis==2 else .35;assert s['scale'][2]==s['scale'][3]==a;w,r,g=map(F,[s['frequency'],s['radius'],s['product_factor']]);l,u=map(F,x['interval']);assert w-r<=l<=u<=w+r and F(.1)<=l<=u<=3 and F(.1)<=w<=3;p=F(s['scale'][4])/F(a);assert p==F(s['scale'][5])/F(a)and p>r and F(s['scale'][6])==r and g==r/p
    else:assert x['interval']is None and s['frequency']==s['radius']==s['amplitude']==0.
    assert s['amplitude']==x['inherited_cap']
def verify_case(source,path):
    for h in source['axes']:
        assert len(h['times'])==len(h['values'])==len(h['errors'])and len(h['times'])>=4;assert all(math.isfinite(v)for key in ['times','values','errors']for v in h[key]);assert all(a<b for a,b in zip(h['times'],h['times'][1:]));assert min(h['errors'])>0 and h['times'][-1]<=source['origin']and source['origin']-h['times'][0]<=30.+1e-9
    origin=source['origin'];axis=0;nodes={};aggregate={};counts={'nodes':0,'phase_certificates':0,'support_certificates':0,'rows':0,'phase_failures':0};case_summary=None
    lower=[[None]*3 for _ in range(3)];upper=[[None]*3 for _ in range(3)];retained=[];axes=[]
    with lzma.open(path,'rt')as data:
        for line in data:
            x=json.loads(line)
            if x['record']=='node':
                assert x['axis']==axis and x['id']==len(nodes)and x['depth']<=15 and len(nodes)<8191;h=source['axes'][axis];verify_spec(x,h,axis);s=x['spec'];harm=s['harmonic'];n=len(s['scale']);cache={};counts['nodes']+=1
                if x['parent']==-1:
                    assert x['id']==0 and x['depth']==0 and x['inherited_cap']==([0.,0.,1.,0.,.35,.35][axis]);assert x['inherited_ranges']==[[-1.,1.],[-1.,1.]]
                    if harm:assert x['interval']==[.1,3.]
                else:
                    parent=nodes[x['parent']];assert parent['kind']=='SPLIT'and x['depth']==parent['depth']+1 and x['inherited_cap']==parent['cap']and x['inherited_ranges']==parent['child_ranges'];assert x['interval']in [[parent['interval'][0],parent['middle']],[parent['middle'],parent['interval'][1]]];parent['children'].append(x['id'])
                if harm:verify_extra(x['base_extra_a'],x['base_extra_b'],x['inherited_ranges'],s['product_factor'])
                else:assert x['base_extra_a']==x['base_extra_b']==[]
                base,m=verify_pool(x['base_pool'],s,h,x['inherited_cap'],x['base_extra_a'],x['base_extra_b'],cache);assert x['base_rows']==m;counts['rows']+=len(base);counts['phase_certificates']+=phase_check(x['phase'],base,n);counts['phase_failures']+=not x['phase']['valid']
                info={'kind':x['kind'],'interval':x['interval'],'middle':s['frequency'],'depth':x['depth'],'children':[],'cap':x['inherited_cap'],'child_ranges':x['inherited_ranges']}
                if x['kind']=='PRUNED':assert x['phase']['pruned'];nodes[x['id']]=info;continue
                assert not x['phase']['pruned'];ranges=x['ranges'];cap=F(x['cap']);assert cap>=0 and cap<=F(x['inherited_cap'])
                if harm:
                    assert len(x['coefficients'])==4
                    for j in range(2):
                        for sign,r in zip([-1,1],x['coefficients'][2*j:2*j+2]):
                            expected=[0.]*7;expected[j+2]=float(sign);assert r['q']==expected;counts['support_certificates']+=support_check(r,base)
                        assert ranges[j]==[max(-1.,-x['coefficients'][2*j]['bound']),min(1.,x['coefficients'][2*j+1]['bound'])]
                    fallback=any(a>b for a,b in ranges);assert x['coefficient_contradiction_fallback']==fallback
                    if fallback:assert cap==F(x['inherited_cap'])and x['extra_a']==x['extra_b']==[]
                    else:
                        c,d=[max(map(abs,map(F,pair)))for pair in ranges]
                        if cap<F(x['inherited_cap']):assert cap*cap>=F(s['scale'][2])**2*(c*c+d*d)
                        verify_extra(x['extra_a'],x['extra_b'],ranges,s['product_factor']);info['child_ranges']=ranges
                else:assert x['coefficients']==[]and cap==0 and x['extra_a']==x['extra_b']==[]
                info['cap']=float(cap);pool,m=verify_pool(x['refined_pool'],s,h,cap,x['extra_a'],x['extra_b'],cache);assert x['refined_rows']==m;counts['rows']+=len(pool);counts['phase_certificates']+=phase_check(x['refined_phase'],pool,n);counts['phase_failures']+=not x['refined_phase']['valid']
                if x['kind']=='REFINED_PRUNED':assert x['refined_phase']['pruned']
                else:
                    assert not x['refined_phase']['pruned']
                    if x['kind']=='RETAINED':
                        seen={}
                        for r in x['supports']:
                            d,k,sign=r['derivative'],[.05,.25,1.].index(r['tau']),r['sign'];key=(d,k,sign);assert key not in seen and sign in [-1,1];seen[key]=r;counts['support_certificates']+=support_check(r,pool);q=[v*sign for v in r['q']];required=padding(s,F(origin)+F(r['tau']),d,q,cap,cache)+F(2e-10);assert F(r['pad'])>=required and F(r['pad'])-required<F(1e-8)
                        assert len(seen)==18
                        for d in range(3):
                            for k in range(3):
                                minus,plus=seen[(d,k,-1)],seen[(d,k,1)];offset=F(s['offset'])if d==0 else F(0);lo=offset-F(minus['bound'])-F(minus['pad']);hi=offset+F(plus['bound'])+F(plus['pad']);lower[d][k]=lo if lower[d][k]is None else min(lower[d][k],lo);upper[d][k]=hi if upper[d][k]is None else max(upper[d][k],hi)
                        retained.append({'id':x['id'],'interval':x['interval'],'cap':x['cap']})
                    else:assert x['kind']=='SPLIT'
                nodes[x['id']]=info
            elif x['record']=='axis':
                assert x['axis']==axis and x['nodes']==len(nodes)and x['nodes']<=8191 and x['remaining_frontier']==0 and x['complete']and x['retained']==retained
                for node in nodes.values():
                    if node['kind']=='SPLIT':assert len(node['children'])==2
                    else:assert not node['children']
                for d in range(3):
                    for k in range(3):assert F(x['lower'][d][k])<=lower[d][k]<=upper[d][k]<=F(x['upper'][d][k]);assert lower[d][k]-F(x['lower'][d][k])<F(1e-8)and F(x['upper'][d][k])-upper[d][k]<F(1e-8)
                assert x['nominal']['valid']and x['nominal']['status']==0;axes.append(x);axis+=1;nodes={};lower=[[None]*3 for _ in range(3)];upper=[[None]*3 for _ in range(3)];retained=[]
            elif x['record']=='case':case_summary=x
            else:raise AssertionError('unknown record')
    assert axis==6 and case_summary['complete'];return counts,axes,case_summary
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);p.add_argument('--output',required=True,type=Path);args=p.parse_args();r=args.run.resolve();freeze=r/('original_output_freeze.json'if(r/'original_output_freeze.json').exists()else'output_freeze.json')
    for name,h in json.loads(freeze.read_text())['sha256'].items():assert sha(r/name)==h,name
    index=json.loads((r/'development_index.json').read_text());assert len(index['cases'])==20;totals={};reports=[]
    for item in index['cases']:
        source_path=r/'inputs'/(item['case']+'.json');assert sha(source_path)==item['source_input_sha256'];path=r/'cases'/(item['case']+'.jsonl.xz');assert sha(path)==item['raw_sha256'];counts,axes,summary=verify_case(json.loads(source_path.read_text()),path)
        for key,value in counts.items():totals[key]=totals.get(key,0)+value
        report={'case':item['case'],**counts};reports.append(report);print(json.dumps(report),flush=True)
    save(args.output,{'pass_math':True,'GT_read':False,'cases':reports,'totals':totals,'H_s':0,'source_development_gate_pass':False,'not_timing_or_reachable_window_qualification':True})
if __name__=='__main__':main()

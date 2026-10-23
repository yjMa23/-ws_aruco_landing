"""Independent 80-digit rows and exact sparse/full-dual supports on stable append IDs."""
import argparse,csv,json,lzma,math,os
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
from incremental_io import load,save,sha
mp.iv.dps=80
def iv(x):
    x=F(x);return mp.iv.mpf(x.numerator)/mp.iv.mpf(x.denominator)
def bounds(x):
    def exact(v):
        sign,mantissa,exponent,_=v;return F(-mantissa if sign else mantissa)*F(2)**exponent
    return tuple(map(exact,x._mpi_))
def magnitude(x):return max(map(abs,bounds(x)))
def prior(spec,channel,time,value,epsilon):
    amplitude=[0.,0.,1.,0.,.35,.35][channel];drift=[8.,8.,8.,4.,3.,3.][channel];assert spec['first']==time and spec['reference']==time+15. and spec['offset']==value and spec['amplitude']==amplitude;scale=list(map(F,spec['scale']));assert scale[1]==F(drift);required=F(epsilon)+F(drift)*abs(F(spec['reference'])-F(time))+2*F(amplitude);assert required<=scale[0]<=required+F(1e-9)
    n=7 if amplitude else 2;assert len(scale)==n;a=[];b=[]
    if amplitude:
        w,r,g=map(F,[spec['frequency'],spec['radius'],spec['product_factor']]);assert w-r<=F(.1)and w+r>=3;assert scale[2]==scale[3]==F(amplitude);p=scale[4]/F(amplitude);assert p==scale[5]/F(amplitude)and p>r and scale[6]==r and g==r/p
        for c,d in [(2,4),(3,5)]:
            for sign in [-1,1]:
                for side in [-1,1]:
                    row=[F(0)]*7;row[d]=F(side);row[c]=sign*g;row[6]=-side*sign*g;a.append(row);b.append(g)
        for c in [-1,1]:
            for d in [-1,1]:
                row=[F(0)]*7;row[2]=F(c);row[3]=F(d);a.append(row);b.append(F(spec['prior_b'][len(b)]));assert b[-1]**2>=2 and float(b[-1])-math.sqrt(2)<1e-12
    else:assert spec['frequency']==spec['radius']==spec['product_factor']==0.
    assert list(map(F,spec['prior_a']))==[v for row in a for v in row];assert list(map(F,spec['prior_b']))==b
    aug=list(a);rhs=list(b)
    for j in range(n):
        for sign in [1,-1]:
            row=[F(0)]*n;row[j]=F(sign);aug.append(row);rhs.append(F(1))
    return {'spec':spec,'original_a':list(a),'original_b':list(b),'a':aug,'b':rhs,'samples':0,'last':time,'initial':len(a)}
def direction(state,time,tau,d,q,query):
    s=iv(F(time)+F(tau)-F(state['spec']['reference']));spec=state['spec'];n=len(q);g=[iv(0)for _ in range(n)]
    if d==0:g[0],g[1]=iv(1),s
    if d==1:g[1]=iv(1)
    if spec['amplitude']:
        w=iv(spec['frequency']);sn,cs=mp.iv.sin(w*s),mp.iv.cos(w*s)
        if d==0:g[2:6]=[sn,cs-iv(1),s*cs,-s*sn]
        if d==1:g[2:6]=[w*cs,-w*sn,cs-w*s*sn,-sn-w*s*cs]
        if d==2:g[2:6]=[-w*w*sn,-w*w*cs,-iv(2)*w*sn-w*w*s*cs,-iv(2)*w*cs+w*w*s*sn]
    pad=sum((magnitude(x*iv(scale)-iv(stored))for x,scale,stored in zip(g,spec['scale'],q)),F(0));x=abs(F(time)+F(tau)-F(spec['reference']));factor=[x*x,2*x+3*x*x,2+12*x+9*x*x][d];pad+=F(spec['amplitude'])*F(spec['radius'])**2*factor/2
    return pad+(F(2e-10)if query else F(0))
def certify(a,b,q,rows,weights):
    assert len(rows)==len(weights)<=7 and len(set(rows))==len(rows);n=len(q);column=[F(0)]*n;rhs=F(0)
    if not rows:return sum(map(abs,map(F,q)),F(0))
    for index,weight in zip(rows,weights):
        weight=F(weight);assert weight>=0 and 0<=index<len(a);rhs+=weight*b[index]
        for j in range(n):column[j]+=weight*a[index][j]
    return rhs+sum((abs(F(x)-v)for x,v in zip(q,column)),F(0))
def check_query(state,row):
    q=row['q'];assert len(q)==len(state['spec']['scale']);positive=[x*row['sign']for x in q];required=direction(state,row['time'],row['tau'],row['derivative'],positive,True);assert F(row['pad'])>=required and F(row['pad'])-required<F(1e-8)
    exact=certify(state['a'],state['b'],q,row['rows'],row['weights']);assert F(row['sparse_bound'])>=exact;values=[row['sparse_bound']];backend=row['backend']
    if backend is not None:
        assert len(backend['dual'])==len(state['original_b'])
        if backend['valid']:
            assert backend['status']==0;weights=[max(0.,x)for x in backend['dual']];columns=[sum((F(w)*a[j]for w,a in zip(weights,state['original_a'])),F(0))for j in range(len(q))];bound=sum((F(w)*b for w,b in zip(weights,state['original_b'])),F(0))+sum((abs(F(x)-v)for x,v in zip(q,columns)),F(0));assert F(backend['bound'])>=bound;values.append(backend['bound'])
        else:assert not row['used_backend']
    assert row['bound']==min(values);assert row['pivots']<=100
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1]
    for name,h in load(r/'implementation_freeze.json')['sha256'].items():assert sha(root/name)==h,name
    for name,h in load(r/'output_freeze.json')['sha256'].items():assert sha(r/name)==h,name
    inputs=load(r/'inputs/frames.json');assert len(inputs)==3005
    text=[[float(v)for v in line.split()]for line in(r/'inputs/frames.txt').read_text().splitlines()];assert text==[[float(x[k])for k in ['episode','tick','time','available','recapture']]+x['values']+x['errors']for x in inputs]
    states=[None]*6;last_episode=-1;last_visible=None;frame_count=query_count=rows_count=resets=backends=0;timing=[];max_rhs_extra=F(0);seen=set();clock_ids=[]
    with lzma.open(r/'native_raw.jsonl.xz','rt')as raw:
        for line in raw:
            row=json.loads(line);kind=row['kind']
            if kind=='frame':
                item=inputs[row['id']];assert row['id']==frame_count;frame_count+=1
                if item['episode']!=last_episode:states=[None]*6;last_episode=item['episode'];last_visible=None
                assert row['available']==item['available']and row['recapture']==item['recapture']
                timing.append(['source_append',item['id'],row['source_s']])
                if not item['available']:assert row['axes']==[];continue
                expected=last_visible is not None and 4*(F(item['time'])-F(last_visible))+F(.020)>=F(math.pi);assert item['recapture']==expected;resets+=expected;last_visible=item['time'];assert len(row['axes'])==6
                for axis,record in enumerate(row['axes']):
                    assert record['axis']==axis
                    if states[axis]is None or(axis==3 and expected):
                        assert record['spec']is not None;states[axis]=prior(record['spec'],axis,item['time'],item['values'][axis],item['errors'][axis])
                    else:assert record['spec']is None
                    state=states[axis];assert record['initial_rows']==state['initial'];q=list(map(F,record['q']));required=direction(state,item['time'],0.,0,q,False)+F(item['errors'][axis]);value=F(item['values'][axis])-F(state['spec']['offset'])
                    for stored,minimum in [(record['positive'],value+required),(record['negative'],-value+required)]:
                        extra=F(stored)-minimum;assert extra>=0 and extra<F(1e-8);max_rhs_extra=max(max_rhs_extra,extra)
                    for a,b in [(q,F(record['positive'])),([-x for x in q],F(record['negative']))]:state['a'].append(a);state['b'].append(b);state['original_a'].append(a);state['original_b'].append(b);rows_count+=1
                    state['samples']+=1;state['last']=item['time'];assert record['samples']==state['samples']
            elif kind=='query':
                key=tuple(row[k]for k in ['frame','axis','derivative','tau','sign']);assert key not in seen;seen.add(key)
                item=inputs[row['frame']];assert item['tick']in [100,300,400,600]and item['time']-states[row['axis']]['last']<=1.;row['time']=item['time'];check_query(states[row['axis']],row);query_count+=1;backends+=row['backend']is not None;timing.append(['support',query_count-1,row['whole_call_s']])
                for key in ['cache_s','basis_s','scan_s','pivot_s','certify_s','backend_whole_s','total_s']:timing.append([key,query_count-1,row[key]])
            elif kind=='frame_clock':
                clock_ids.append(row['frame']);timing.append(['parse_append_queries_serialize_flush',row['frame'],row['parse_append_queries_serialize_flush_s']])
            else:raise AssertionError(kind)
    assert frame_count==3005 and query_count==2160;assert rows_count==sum(x['available']for x in inputs)*12
    assert clock_ids==list(range(3005));assert seen=={(episode*601+tick,axis,d,tau,sign)for episode in range(5)for tick in [100,300,400,600]for axis in range(6)for d in range(3)for tau in [.05,.25,1.]for sign in [-1,1]}
    with(r/'timing_samples.csv').open('x')as out:
        w=csv.writer(out);w.writerow(['field','id','seconds']);w.writerows(timing);out.flush();os.fsync(out.fileno())
    summary={}
    for field in dict.fromkeys(x[0]for x in timing):
        values=sorted(x[2]for x in timing if x[0]==field);assert all(math.isfinite(x)and x>=0 for x in values)
        def q(p):
            x=p*(len(values)-1);a=int(x);return values[a]+(values[min(a+1,len(values)-1)]-values[a])*(x-a)
        summary[field]={'samples':len(values),'mean_s':sum(values)/len(values),'p95_s':q(.95),'p99_s':q(.99),'max_s':max(values),'miss_50ms':sum(x>.05 for x in values)}
    save(r/'timing_summary.json',summary);save(r/'independent_report.json',{'pass_':True,'GT_read':False,'frames':frame_count,'observation_rows':rows_count,'queries':query_count,'yaw_recaptures':resets,'backend_calls':backends,'maximum_extra_rhs':float(max_rhs_extra),'fixed_coordinate_identity_and_stable_box_ids':True,'H_s':0,'root_leaf_not_tightness_or_window_qualification':True});print('ALL3005_ROWS_AND2160_EXACT_SUPPORTS_PASS',flush=True)
if __name__=='__main__':main()

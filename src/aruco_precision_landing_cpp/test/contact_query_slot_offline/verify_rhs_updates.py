"""Exact two-dimensional vertices and current-row certificates, without native bases."""
import argparse,hashlib,itertools,json,lzma,os
from fractions import Fraction as F
from pathlib import Path

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def pairs(a):return [list(map(F,a[k:k+2]))for k in range(0,len(a),2)]
def certificate(a,b,q,ids,weights,bound):
    assert len(ids)==len(weights)and len(set(ids))==len(ids)and all(type(i)is int and 0<=i<len(b)for i in ids)
    assert all(F(w)>=0 for w in weights);columns=[sum((F(w)*a[i][j]for i,w in zip(ids,weights)),F(0))for j in range(2)]
    required=sum((F(w)*b[i]for i,w in zip(ids,weights)),F(0))+sum((abs(v-w)for v,w in zip(q,columns)),F(0));assert F(bound)>=required

def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);r=p.parse_args().run.resolve();root=r.parents[1];protocol=json.loads((r/'rhs_protocol_before_execution.json').read_text())
    for name,h in protocol['sha256'].items():assert sha(root/name)==h,name
    assert sha(r/'rhs_updates_raw.jsonl.xz')==json.loads((r/'rhs_native_wrapper.json').read_text())['raw_sha256'];previous_a=previous_b=None;count=vertices=updates=appends=0;maximum=F(0);cached=0
    with lzma.open(r/'rhs_updates_raw.jsonl.xz','rt')as source:
        for line in source:
            x=json.loads(line);assert x['id']==count and x['revision']==count//3 and x['local']==count%3;count+=1;a=pairs(x['a']);b=list(map(F,x['b']));aa=pairs(x['augmented_a']);bb=list(map(F,x['augmented_b']));q=list(map(F,x['q']));n0=x['initial_rows'];assert n0==12
            assert aa==a[:n0]+[[F(1),F(0)],[F(-1),F(0)],[F(0),F(1)],[F(0),F(-1)]]+a[n0:]and bb==b[:n0]+[F(1)]*4+b[n0:]
            if previous_a is not None:
                expected_a=previous_a[:];expected_b=previous_b[:]
                if x['append']is not None:expected_a+=pairs(x['append']['a']);expected_b+=list(map(F,x['append']['b']));appends+=1
                for item in x['updates']:
                    i=item['row'];v=F(item['upper']);assert v<=expected_b[i];expected_b[i]=v;updates+=1
                assert a==expected_a and b==expected_b
            else:assert all(v==F(.8)for v in b)and len(b)==12
            previous_a=a;previous_b=b;certificate(aa,bb,q,x['rows'],x['weights'],x['sparse_bound']);expected=x['sparse_bound']
            if x['backend_attempted']:
                backend=x['backend'];assert backend is not None
                if backend['valid']:
                    assert backend['status']==0;certificate(a,b,q,list(range(len(b))),[max(0.,w)for w in backend['dual']],backend['bound']);expected=min(expected,backend['bound'])
                else:assert backend['bound']is None
            else:assert x['backend']is None
            assert x['bound']==expected and x['used_backend']==(expected<x['sparse_bound'])and 0<=x['pivots']<=100
            values=[]
            for i,j in itertools.combinations(range(len(bb)),2):
                det=aa[i][0]*aa[j][1]-aa[i][1]*aa[j][0]
                if not det:continue
                v=[(bb[i]*aa[j][1]-aa[i][1]*bb[j])/det,(aa[i][0]*bb[j]-bb[i]*aa[j][0])/det]
                if all(sum((u*w for u,w in zip(row,v)),F(0))<=bound for row,bound in zip(aa,bb)):values.append(sum((u*w for u,w in zip(q,v)),F(0)));vertices+=1
            assert values;exact=max(values);error=F(x['bound'])-exact;assert 0<=error<F(1e-8);maximum=max(maximum,error);cached+=x['cached']
    assert count==243 and updates==80 and appends==2
    report={'pass_':True,'queries':count,'monotone_updates':updates,'append_events':appends,'exact_feasible_vertices':vertices,'cached_queries':cached,'maximum_excess_over_exact_optimum':float(maximum),'GT_read':False,'not_full_source_window_or_deadline_gate':True}
    with(r/'rhs_independent_report.json').open('x')as f:json.dump(report,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps(report),flush=True)
if __name__=='__main__':main()

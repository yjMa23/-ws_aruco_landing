"""Independent dyadic-integer/Fraction certificates; no producer/LP/Interval import."""
import argparse,csv,hashlib,json,lzma,math,os,time
from fractions import Fraction as F
from pathlib import Path
import numpy as np

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def save(p,v):
    with p.open('x')as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def dyadic(x):
    assert isinstance(x,(int,float))and math.isfinite(x)
    a,b=float(x).as_integer_ratio();return a,b.bit_length()-1
def dot(a,b):
    assert len(a)==len(b)
    if not a:return F(0)
    exponent=max(x[1]+y[1]for x,y in zip(a,b));numerator=sum((x[0]*y[0])<<(exponent-x[1]-y[1])for x,y in zip(a,b));return F(numerator,1<<exponent)
def prepare(matrix):
    n=len(matrix['A'][0]);m=len(matrix['b']);assert 1<=n<=7 and m<=2048 and len(matrix['A'])==m
    assert all(len(row)==n for row in matrix['A']);rows=[[dyadic(x)for x in row]for row in matrix['A']];rhs=list(map(dyadic,matrix['b']));point=list(map(F,matrix['strict_fraction_witness']));assert len(point)==n and all(abs(x)<=1 for x in point)
    assert all(sum((F(x)*v for x,v in zip(row,point)),F(0))<F(b)for row,b in zip(matrix['A'],matrix['b']))
    return {'n':n,'m':m,'rows':rows,'columns':list(map(list,zip(*rows))),'b':rhs,'point':point}
def sparse(matrix,q,result):
    n,m=matrix['n'],matrix['m'];ids=result['rows'];weights=result['weights'];assert len(q)==n and len(ids)==len(weights)<=n and len(set(ids))==len(ids)
    assert all(type(i)is int and 0<=i<m for i in ids);assert all(math.isfinite(v)and v>=0 for v in weights);assert math.isfinite(result['bound']);w=list(map(dyadic,weights));rhs=dot([matrix['b'][i]for i in ids],w);exact=rhs+sum((abs(F(q[j])-dot([matrix['rows'][i][j]for i in ids],w))for j in range(n)),F(0));assert F(result['bound'])>=exact;return exact

def reference(matrix,q,result):
    assert result['valid']and result['status']==0 and math.isfinite(result['bound']);assert len(result['dual'])==matrix['m']and all(math.isfinite(v)for v in result['dual']);w=[dyadic(max(0.,v))for v in result['dual']];exact=dot(matrix['b'],w)+sum((abs(F(q[j])-dot(column,w))for j,column in enumerate(matrix['columns'])),F(0));assert F(result['bound'])>=exact;return exact

def stats(values):
    x=np.array(values);assert len(x)>0 and np.isfinite(x).all()
    return {'samples':len(x),'mean_s':float(x.mean()),'P95_s':float(np.percentile(x,95)),'P99_s':float(np.percentile(x,99)),'max_s':float(x.max()),'over50ms':int(np.count_nonzero(x>.05))}
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for filename in ['protocol_before_code.json','sparse_implementation_freeze.json','sparse_benchmark_protocol_before_execution.json','sparse_independent_protocol_before_execution.json']:
        for name,h in load(r/filename)['sha256'].items():assert sha(root/name)==h,name
    data=load(r/'fixtures.json.xz');matrices=[prepare(m)for m in data['matrices']];assert len(matrices)==40 and len(data['queries'])==16080
    timings=[];prepares=[];differences=[];statuses={};invalid=[];max_padding=0.;processed=0;begin=time.monotonic();basis_counts=[]
    with lzma.open(r/'native_sparse_201_reference_21.jsonl.xz','rt')as stream:
        for line in stream:
            row=json.loads(line)
            if row['kind']=='prepare':
                assert row['matrix']==len(prepares);assert 0<=row['bases']<=6 and math.isfinite(row['prepare_s'])and row['prepare_s']>=0;prepares.append(row['prepare_s']);basis_counts.append(row['bases']);continue
            q=data['queries'][processed];assert row['kind']=='query'and row['id']==q['id']==processed and row['matrix']==q['matrix']and row['local']==q['local'];matrix=matrices[q['matrix']];objective=q['objective'];exact=sparse(matrix,objective,row);max_padding=max(max_padding,float(F(row['bound'])-exact));witness=sum((F(x)*v for x,v in zip(objective,matrix['point'])),F(0));assert exact>=witness
            ref=row['reference'];compare=(q['local']//2)%10==0
            assert (ref is not None)==compare
            if compare:
                statuses[str(ref['status'])]=statuses.get(str(ref['status']),0)+1
                if ref['valid']:
                    reference(matrix,objective,ref);assert F(ref['bound'])>=witness;differences.append({'id':processed,'matrix':q['matrix'],'tau':q['tau'],'sign':q['sign'],'cache_minus_reference_m':row['bound']-ref['bound']})
                else:assert ref['bound']is None;invalid.append(processed)
            for field in ['query_s','reference_s']:assert math.isfinite(row[field])and row[field]>=0
            timings.append({'id':processed,'matrix':q['matrix'],'tau':q['tau'],'sign':q['sign'],'cache_query_s':row['query_s'],'reference_whole_call_s':row['reference_s'],'reference_valid':ref['valid']if compare else None,'status':ref['status']if compare else None});processed+=1
            if processed%402==0:print(json.dumps({'matrix_complete':processed//402,'exact_cache_certificates':processed,'elapsed_s':time.monotonic()-begin}),flush=True)
    assert processed==16080 and len(prepares)==40 and len(differences)+len(invalid)==1680
    for name,rows in [('timing_samples.csv',timings),('support_differences.csv',differences)]:
        with(r/name).open('x')as f:
            writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows);f.flush();os.fsync(f.fileno())
    delta=[x['cache_minus_reference_m']for x in differences]
    result={'independent_exact_checks_pass':True,'GT_read':False,'matrices':40,'exact_sparse_certificates':processed,'all40_strict_witnesses_checked':True,'valid_reference_exact_certificates':len(differences),'reference_grid_count_fixed':1680,'invalid_reference_ids':invalid,'reference_statuses':statuses,'basis_counts':basis_counts,'max_sparse_interval_padding':max_padding,'support_difference_vs_reference_m':{'min':min(delta),'P95':float(np.percentile(delta,95)),'P99':float(np.percentile(delta,99)),'max':max(delta),'count_looser_than1um':sum(x>1e-6 for x in delta),'count_looser_than1mm':sum(x>.001 for x in delta)},'statistics':{'cache_prepare':stats(prepares),'cache_query':stats([x['cache_query_s']for x in timings]),'reference_whole_call':stats([x['reference_whole_call_s']for x in timings if x['reference_valid']is not None])},'reference_failures_not_empty_proofs':True,'timing_scope':'FIXED_MATRIX_CACHE_ONLY; SEPARATE_NATIVE_WHOLE_CALL_REFERENCE; INTERLEAVED; IO_AND_WHOLE_PROCESS_IN_WRAPPER','not_full_source_or_window_or_50ms_chain':True,'H_s':0,'full_source_gate_pass':False,'goal_status':'ACTIVE'};save(args.output,result);print(json.dumps(result),flush=True)
if __name__=='__main__':main()

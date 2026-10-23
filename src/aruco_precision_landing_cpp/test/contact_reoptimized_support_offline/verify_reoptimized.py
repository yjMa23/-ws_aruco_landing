"""Independent exact dyadic/Fraction support proof; append only equivalent box faces."""
import argparse,csv,hashlib,json,lzma,math,os,sys
from collections import Counter
from fractions import Fraction as F
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_cached_basis_offline'))
from verify_cached import prepare,sparse,reference

def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def stats(v):
    a=np.array(v);assert len(a)>0 and np.isfinite(a).all()and(a>=0).all();return {'samples':len(v),'mean_s':float(a.mean()),'P95_s':float(np.percentile(a,95)),'P99_s':float(np.percentile(a,99)),'max_s':float(a.max()),'over50ms':int(np.count_nonzero(a>.05))}
def augmented(matrix):
    m={'A':[list(row)for row in matrix['A']],'b':list(matrix['b']),'strict_fraction_witness':matrix['strict_fraction_witness']};n=len(m['A'][0])
    for j in range(n):
        for sign in [1.,-1.]:row=[0.]*n;row[j]=sign;m['A'].append(row);m['b'].append(1.)
    # prepare enforces the primitive's 2048 original-row resource limit; only validate the
    # unchanged original before appending the 2n equivalent box faces independently.
    base=prepare(matrix);extra=m['A'][len(matrix['A']):]
    from verify_cached import dyadic
    base['rows'].extend([[dyadic(x)for x in row]for row in extra]);base['b'].extend([dyadic(1.)for _ in extra]);base['m']+=2*n;return base

def final_certificate(matrix,q,row):
    sparse_row={**row,'bound':row['sparse_bound']};exact=sparse(matrix,q,sparse_row)
    assert math.isfinite(row['bound']);backend=row['backend'];expected=row['sparse_bound'];used=False
    if row['backend_attempted']:
        assert backend is not None
        if backend['valid']:
            original={**matrix,'m':matrix['m']-2*matrix['n'],'b':matrix['b'][:-2*matrix['n']]}
            reference(original,q,backend);used=backend['bound']<expected;expected=min(expected,backend['bound'])
        else:assert backend['bound']is None
    else:assert backend is None
    assert row['bound']==expected and row['used_backend']==used
    return exact

def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);p.add_argument('--output',required=True,type=Path);args=p.parse_args();r=args.run.resolve();root=r.parents[1]
    for name in ['implementation_freeze.json','benchmark_protocol_before_execution.json','independent_protocol_before_execution.json']:
        for path,h in load(r/name)['sha256'].items():assert sha(root/path)==h,path
    assert load(r/'verified_input_receipt.json')['pass_'];data=load(r/'fixtures.json.xz');matrices=[augmented(m)for m in data['matrices']];references={v['id']:v for v in load(r/'reference_values.json.xz')['references']};assert len(matrices)==40 and len(data['queries'])==16080 and len(references)==1680
    count=0;prepares=[];statuses=Counter();initials=Counter();pivots=Counter();clipped=0;backend_valid=0;backend_invalid=[];backend_statuses=Counter();backend_calls=0;max_padding=0.;quality=[];time_rows=[];stage_groups={};stopped=[]
    with lzma.open(r/'native_raw.jsonl.xz','rt')as f:
        for line in f:
            row=json.loads(line)
            if row['kind']=='prepare':
                assert row['matrix']==len(prepares);assert math.isfinite(row['two_sessions_prepare_s'])and row['two_sessions_prepare_s']>=0;prepares.append(row['two_sessions_prepare_s']);continue
            q=data['queries'][count];assert row['kind']=='query'and row['id']==q['id']==count and row['matrix']==q['matrix']and row['local']==q['local']and row['valid'];m=matrices[q['matrix']];exact=final_certificate(m,q['objective'],row);max_padding=max(max_padding,float(F(row['sparse_bound'])-exact));witness=sum((F(x)*v for x,v in zip(q['objective'],m['point'])),F(0));assert exact>=witness;assert row['stop']in range(5)and 0<=row['pivots']<=100 and row['clipped']>=0
            if row['stop']==2:assert row['pivots']==100
            assert row['backend_attempted']==(row['stop']not in [0,1])
            if row['backend_attempted']:
                backend_calls+=1;backend_statuses[str(row['backend']['status'])]+=1
                if row['backend']['valid']:backend_valid+=1
                else:backend_invalid.append(count)
            assert F(row['bound'])>=witness
            if row['stop']not in [0,1]:stopped.append(count)
            statuses[str(row['stop'])]+=1;initials[str(row['initial'])]+=1;pivots[str(row['pivots'])]+=1;clipped+=row['clipped']
            fields={k:row[k]for k in ['cache_s','basis_s','scan_s','pivot_s','certify_s','backend_whole_s','total_s','whole_call_s']}
            for name,value in fields.items():assert math.isfinite(value)and value>=0;stage_groups.setdefault(name,[]).append(value)
            assert fields['whole_call_s']>=fields['total_s'];assert sum(fields[k]for k in ['cache_s','basis_s','scan_s','pivot_s','certify_s','backend_whole_s'])<=fields['total_s']+1e-9
            time_rows.append({'id':count,'matrix':q['matrix'],'tau':q['tau'],'sign':q['sign'],'stop':row['stop'],'pivots':row['pivots'],**fields})
            if count in references:
                ref=references[count];assert ref['matrix']==q['matrix']and ref['local']==q['local'];delta=F(row['bound'])-F(ref['reference_bound']);quality.append({'id':count,'matrix':q['matrix'],'tau':q['tau'],'sign':q['sign'],'new_bound':row['bound'],'reference_bound':ref['reference_bound'],'difference_m':float(delta),'old_cache_widening_m':ref['old_cache_bound']-ref['reference_bound'],'within1um':delta<=F(1e-6)})
            count+=1
    assert count==16080 and len(prepares)==40 and len(quality)==1680
    for filename,rows in [('timing_samples.csv',time_rows),('quality_samples.csv',quality)]:
        with(r/filename).open('x')as f:writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows);f.flush();os.fsync(f.fileno())
    delta=[x['difference_m']for x in quality];result={'independent_exact_checks_pass':True,'GT_read':False,'matrices':40,'exact_sparse_certificates':16080,'all40_strict_rational_witnesses_checked':True,'original_constraints_and_equivalent_box_only':True,'qualified_reference_values_reused':1680,'reference_full_dual_proofs_reused_not_reproved':True,'max_interval_padding':max_padding,'stop_counts':dict(statuses),'initial_counts':dict(initials),'pivot_counts':dict(pivots),'max_pivots':max(int(x)for x in pivots),'clipped_multiplier_events':clipped,'backend_calls':backend_calls,'valid_backend_exact_certificates':backend_valid,'invalid_backend_ids':backend_invalid,'backend_statuses':dict(backend_statuses),'nonoptimal_numeric_ids':stopped,'quality':{'min_difference_m':min(delta),'P95_difference_m':float(np.percentile(delta,95)),'P99_difference_m':float(np.percentile(delta,99)),'max_difference_m':max(delta),'above1um':sum(not x['within1um']for x in quality),'finite_quality_gate_pass':all(x['within1um']for x in quality)},'statistics':{'two_sessions_prepare':stats(prepares),**{k:stats(v)for k,v in stage_groups.items()}},'scope':'FIXED_MATRIX_REOPTIMIZATION_PLUS_ALL_ACTUAL_BACKEND_FALLBACKS; WRAPPER_IO_AND_CHILD_WALL_SEPARATE; NOT_FULL_SOURCE_OR_CONTROL_CHAIN','H_s':0,'full_source_gate_pass':False,'landing_success':None,'goal_status':'ACTIVE'}
    with args.output.open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps(result),flush=True)
if __name__=='__main__':main()

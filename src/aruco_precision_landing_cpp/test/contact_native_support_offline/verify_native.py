"""Exact Fraction proof of stored native dual certificates; no LP/Interval imports."""
import argparse,csv,hashlib,json,lzma,os
from fractions import Fraction as F
from pathlib import Path
import numpy as np


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def load(path):
    with(lzma.open(path,'rt')if path.suffix=='.xz'else path.open())as f:return json.load(f)
def save(path,value):
    with path.open('x')as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def certificate(matrix,query,result):
    assert result['id']==query['id']and result['phase']==query['phase'];assert len(result['dual'])==len(matrix['b']);assert result['status']==0 and result['valid'];weights=[max(F(0),F(x))for x in result['dual']];n=len(matrix['A'][0]);rhs=sum((F(b)*w for b,w in zip(matrix['b'],weights)),F(0));columns=[sum((F(row[j])*w for row,w in zip(matrix['A'],weights)),F(0))for j in range(n)]
    if query['phase']:
        total=sum(weights,F(0));assert total>0;exact=(-rhs-sum(map(abs,columns),F(0)))/total;assert F(result['bound'])<=exact;assert result['bound']<=0.;return exact,float(exact-F(result['bound']))
    exact=rhs+sum((abs(F(q)-x)for q,x in zip(query['objective'],columns)),F(0));assert F(result['bound'])>=exact;return exact,float(F(result['bound'])-exact)
def validate_witness(matrix):
    point=list(map(F,matrix['strict_fraction_witness']));assert len(point)==len(matrix['A'][0])and all(abs(x)<=1 for x in point)
    assert all(sum((F(a)*p for a,p in zip(row,point)),F(0))<F(b)for row,b in zip(matrix['A'],matrix['b']));return point
def summarize(values):
    v=np.array(values);return {'samples':len(v),'mean_s':float(v.mean()),'P95_s':float(np.percentile(v,95)),'P99_s':float(np.percentile(v,99)),'max_s':float(v.max()),'over50ms':int(np.count_nonzero(v>.05))}
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for filename in ['protocol_before_code.json','implementation_freeze.json','input_protocol_before_execution.json','benchmark_protocol_before_execution.json','independent_protocol_before_execution.json']:
        for name,digest in load(r/filename)['sha256'].items():assert sha(root/name)==digest,name
    data=load(r/'fixtures.json.xz');rows=[json.loads(line)for line in(r/'fixed280_actual.log').read_text().splitlines()];assert len(rows)==len(data['queries'])==280;points=[validate_witness(x)for x in data['matrices']];proofs=invalid=phase_positive=0;max_padding=0.;looseness=[];statuses={};timings={};sample_rows=[];invalid_ids=[];max_primal_violation=0.
    for query,result in zip(data['queries'],rows):
        matrix=data['matrices'][query['matrix']];assert result['id']==query['id']and result['phase']==query['phase'];statuses[str(result['status'])]=statuses.get(str(result['status']),0)+1
        if result['valid']:
            _,padding=certificate(matrix,query,result);proofs+=1;max_padding=max(max_padding,padding)
            if query['phase']:phase_positive+=result['bound']>1e-10
            else:
                witness=sum((F(q)*p for q,p in zip(query['objective'],points[query['matrix']])),F(0));assert F(result['bound'])>=witness;limit=F(query['offset'])+F(query['sign'])*(F(result['bound'])+F(query['future_pad']));looseness.append(float(F(query['sign'])*(limit-F(query['old_value_limit']))))
        else:invalid+=1;invalid_ids.append(result['id']);assert result['bound']is None
        if all(x is not None for x in result['primal']):
            n=len(matrix['A'][0]);x=np.array(result['primal'][:n]);delta=result['primal'][-1]if query['phase']else 0.;max_primal_violation=max(max_primal_violation,float(np.max(np.array(matrix['A'])@x-np.array(matrix['b'])-delta)),float(np.max(abs(x)-1)))
        for field in ['prepare_s','solve_s','certify_s','total_s']:
            value=result[field];assert np.isfinite(value)and value>=0
            timings.setdefault(('phase'if query['phase']else'support')+'/'+field,[]).append(value)
        sample_rows.append({'id':query['id'],'matrix':query['matrix'],'case':matrix['case'],'phase':query['phase'],'valid':result['valid'],'status':result['status'],'iterations':result['iterations'],'rows':len(matrix['b']),**{k:result[k]for k in ['prepare_s','solve_s','certify_s','total_s']}})
    with(r/'native_timing_samples.csv').open('x')as f:
        writer=csv.DictWriter(f,fieldnames=list(sample_rows[0]));writer.writeheader();writer.writerows(sample_rows);f.flush();os.fsync(f.fileno())
    summary={'independent_exact_checks_pass':True,'GT_read':False,'fixed_delivered_matrices':len(data['matrices']),'queries':len(rows),'valid_exact_certificates':proofs,'invalid_backend_or_certificate_calls':invalid,'invalid_ids':invalid_ids,'backend_statuses':statuses,'false_phase_exclusions':phase_positive,'all40_exact_strict_witnesses_checked':True,'maximum_interval_vs_fraction_padding':max_padding,'maximum_primal_constraint_violation_diagnostic_only':max_primal_violation,'support_limit_difference_vs_parent_m':{'samples':len(looseness),'min':min(looseness)if looseness else None,'max':max(looseness)if looseness else None},'statistics':{k:summarize(v)for k,v in timings.items()},'native_operator_numerical_gate_pass':invalid==0 and phase_positive==0,'not_full_source_or_50ms_chain':True,'timing_scope':'COLD_PER_LP_PREPARE_SOLVE_DUAL_INTERVAL_CERTIFICATION; EXCLUDES_INPUT_PARSE_AND_OUTPUT_PRINT; WRAPPER_WALL_SEPARATE; CONCURRENT_WITH_EXISTING_MATH_READER','H_s':0,'landing_success':None};save(args.output,summary);print(json.dumps(summary),flush=True)


if __name__=='__main__':main()

"""Exact original-coordinate certificates and LP witness for the29 extracted failures."""
import argparse,hashlib,json,lzma,math,struct
from fractions import Fraction as F
from pathlib import Path
def load(p):return json.loads(p.read_text())
def bound(a,b,q,weights,phase):
    weights=[max(F(0),F(v))for v in weights];n=len(a[0]);column=[sum((w*row[j]for w,row in zip(weights,a)),F(0))for j in range(n)];rhs=sum((w*bb for w,bb in zip(weights,b)),F(0))
    return (-rhs-sum(map(abs,column),F(0)))/sum(weights,F(0))if phase else rhs+sum((abs(F(v)-x)for v,x in zip(q,column)),F(0))
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();jobs=load(r.parent/'contact_native_forest_20261019/numerical_failure_repro_inputs.json');rows=[json.loads(x)for x in lzma.decompress((r/'classified_precise_reproduction.jsonl.xz').read_bytes()).splitlines()];assert len(rows)==30;counts={'equivalent_retry':0,'proved_empty_support':0,'precise_support':0};proofs=[]
    for job,row in zip(jobs,rows):
        assert row['id']==job['id']and row['original_failure_reproduced'];n=row['columns'];a=[list(map(F,row['original_a'][i*n:(i+1)*n]))for i in range(row['rows'])];b=list(map(F,row['original_b']));digest=hashlib.sha256(b''.join(struct.pack('<d',v)for v in row['original_a']+row['original_b'])).hexdigest();assert digest==row['matrix_sha256']==job['expected_matrix_sha256']
        for i,alpha in enumerate(row['row_scales']):
            assert alpha>0 and math.frexp(alpha)[0]==.5
            for v in row['original_a'][i*n:(i+1)*n]+[row['original_b'][i]]:assert v*alpha/alpha==v and math.isfinite(v*alpha)
        beta=row['objective_scale'];assert beta>0 and math.frexp(beta)[0]==.5
        if row['retry_valid']:
            assert row['retry_status']==0;expected=[max(0.,w*s/beta)for w,s in zip(row['retry_raw_dual'],row['row_scales'])];assert expected==row['mapped_dual'];exact=bound(a,b,row['q'],row['mapped_dual'],row['phase']);actual=F(row['mapped_bound']);assert actual<=exact if row['phase']else actual>=exact;counts['equivalent_retry']+=1
        else:
            extra=row['resolution'];assert extra is not None
            if extra['classification']=='CERTIFIED_EMPTY_BRANCH_NO_SUPPORT_OPTIMUM':
                exact=bound(a,b,[],extra['phase_mapped_dual'],True);assert F(extra['phase_lower'])<=exact and extra['phase_lower']>1e-10;counts['proved_empty_support']+=1
            else:
                assert extra['classification']=='PRECISE_BASIS'and extra['resolved']and extra['stop']==1 and extra['pivots']<=100
                aa=list(a);bb=list(b)
                for j in range(n):
                    for sign in [1,-1]:
                        v=[F(0)]*n;v[j]=F(sign);aa.append(v);bb.append(F(1))
                weights=[F(0)]*len(aa)
                for index,weight in zip(extra['rows'],extra['weights']):weights[index]=F(weight)
                exact=bound(aa,bb,row['q'],weights,False);assert F(extra['bound'])>=exact
                z=list(map(F,row['original_primal']));x=list(map(F,extra['primal']));slack=[rhs-sum((u*v for u,v in zip(coeff,z)),F(0))for coeff,rhs in zip(aa,bb)];assert min(slack)>0
                violations=[sum((u*v for u,v in zip(coeff,x)),F(0))-rhs for coeff,rhs in zip(aa,bb)];theta=max([F(0)]+[v/(v+s)for v,s in zip(violations,slack)if v>0]);witness=[(1-theta)*u+theta*v for u,v in zip(x,z)]
                assert all(sum((u*v for u,v in zip(coeff,witness)),F(0))<=rhs for coeff,rhs in zip(aa,bb));lower=sum((F(q)*v for q,v in zip(row['q'],witness)),F(0));gap=F(extra['bound'])-lower;assert 0<=gap<F(1e-9)
                proofs.append({'job_id':row['id'],'exact_feasible_coefficient_witness':list(map(str,witness)),'theta':str(theta),'lower':str(lower),'upper':extra['bound'],'exact_gap':str(gap),'gap':float(gap),'LP_relaxation_only_not_UAV_or_true_parameter_state':True});counts['precise_support']+=1
    out={'pass_':True,'matrices29_SHA_and_original_status_reproduced':True,'exact_original_coordinate_certificates':counts,'precision_feasible_witness_gap_proofs':proofs,'no_raw_status_failure_value_accepted':True,'not_full_forest_or_realtime_qualification':True}
    with(r/'reproduction_independent_report.json').open('x')as f:json.dump(out,f,indent=2);f.write('\n')
    print({'pass_':True,**counts,'precision_gaps':[p['gap']for p in proofs]})
if __name__=='__main__':main()

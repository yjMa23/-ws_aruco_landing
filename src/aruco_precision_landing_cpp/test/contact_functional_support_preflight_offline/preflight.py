"""No-LP functional representation and complete-source opportunity preflight."""
import time
START=time.perf_counter_ns()
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
import os
from pathlib import Path
import sys
HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE/'contact_completed_family_offline'))
import verify_completed as old
need=old.need
INPUT_SHA='407112a9d2a429ed17179c45ce7a34754bb25b77540d235d90e5ab58657ff0ca'
RAW_SHA='9526e49d91e5b48951f85c5c5f9d5429838a62c38efbbfdab03aabab5a0c6c3c'
REPORT_SHA='8c2f6001d6cc6b73dd45abe51f0f9f18bd4989a49cbb8667c692c10e68b49702'
COST_SHA='c0ee58da83fd1e4d23d422fe98a3f80d777d729e29235122469cce79f08de83f'


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def finite(values):
    need(type(values)is list and all(type(x)in(int,float)and math.isfinite(x)for x in values),'finite original binary64 list')
    return list(map(F,values))


def matrix(model):
    p=model['problem'];n=p['columns'];need(type(n)is int and n in(2,7),'original n2/7');a=finite(p['a']);b=finite(p['b']);need(len(a)==len(b)*n and len(b)<=2048,'complete original rows')
    rows=[a[k:k+n]for k in range(0,len(a),n)]+[[F(sign)if j==k else F(0)for k in range(n)]for j in range(n)for sign in(1,-1)]
    return rows,b+[F(1)]*(2*n)


def dot(x,y):return sum((a*b for a,b in zip(x,y)),F(0))


def functional(model,q,ids,mu,opposites):
    a,b=matrix(model);q=finite(q);mu=finite(mu);n=model['problem']['columns']
    need(len(q)==n and 0<len(ids)<=n and len(ids)==len(mu)==len(opposites)and len(set(ids))==len(ids),'original functional shape')
    need(all(type(i)is int and 0<=i<len(b)for i in ids),'actual original family rows')
    complete={};rectified={};linear=absolute=F(0)
    for row,value,opposite in zip(ids,mu,opposites):
        need(len(opposite)in(1,3)and len(set(opposite))==len(opposite)and all(type(i)is int and 0<=i<len(b)and i!=row for i in opposite),'existing original opposite rows')
        need(all(a[row][j]+sum((a[i][j]for i in opposite),F(0))==0 for j in range(n)),'exact original opposite identity')
        minus=sum((b[i]for i in opposite),F(0));linear+=(b[row]-minus)*value/2;absolute+=(b[row]+minus)*abs(value)/2
        if value>0:rectified[row]=rectified.get(row,F(0))+value
        for target in([row]if value>=0 else opposite):complete[target]=complete.get(target,F(0))+abs(value)
    complete={i:w for i,w in complete.items()if w};rectified={i:w for i,w in rectified.items()if w}
    residual=[q[j]-sum((a[i][j]*w for i,w in zip(ids,mu)),F(0))for j in range(n)]
    rhs=sum((b[i]*w for i,w in complete.items()),F(0));need(rhs==linear+absolute,'functional linear/absolute rhs identity')
    mapped=[q[j]-sum((a[i][j]*w for i,w in complete.items()),F(0))for j in range(n)];need(residual==mapped,'all negative mass retained in original rows')
    rect_residual=[q[j]-sum((a[i][j]*w for i,w in rectified.items()),F(0))for j in range(n)]
    negative=[-value if value<0 else F(0)for value in mu]
    need(rect_residual==[residual[j]-sum((a[i][j]*w for i,w in zip(ids,negative)),F(0))for j in range(n)],'rectification pays full negative residual')
    rect_rhs=sum((b[i]*w for i,w in rectified.items()),F(0))
    return dict(complete_weights={str(i):str(w)for i,w in sorted(complete.items())},functional_rhs=str(rhs),functional_residual_l1=str(sum(map(abs,residual),F(0))),functional_upper=str(rhs+sum(map(abs,residual),F(0))),rectified_rhs=str(rect_rhs),rectified_residual_l1=str(sum(map(abs,rect_residual),F(0))),rectified_upper=str(rect_rhs+sum(map(abs,rect_residual),F(0))),pointwise_identity=True,C_not_recorded_and_not_inferred=True)


def integers(values):need(all(type(x)is int and 0<=x<1<<64 for x in values),'uint64 original diagnostic')


def opportunity(frame):
    d=frame['supports'];current=d['predict_current'];coefficient=d['predict_coefficient'];groups=(current,coefficient)
    for x in groups:
        integers(list(x.values()));need(x['cached']<=x['calls']and x['native']<=x['calls'],'actual query subsets')
        need(x['total_error_bound_ns']==x['calls']and x['native_field_error_bound_ns']==x['native'],'original floor error bounds')
        need(x['native_prepare_ns']+x['native_solve_ns']+x['native_certify_ns']<=x['native_total_ns']+3*x['native'],'nested native fields, never double counted')
    whole=frame['observation_to_parent_decode_ns'];integers([whole]);support=sum(x['total_ns']for x in groups);native=sum(x['native_total_ns']for x in groups);error=sum(x['total_error_bound_ns']for x in groups)
    need(0<=native<=support<=whole,'inclusive original support/chain clocks')
    floor=whole-(support-native);optimistic=whole-(support+error-native)
    return dict(observation_to_parent_decode_ns=whole,support_total_ns=support,support_floor_error_bound_ns=error,native_total_ns=native,native_floor_error_bound_ns=sum(x['native_field_error_bound_ns']for x in groups),native_calls=sum(x['native']for x in groups),all_non_native_support_free_nominal_ns=floor,all_non_native_support_free_optimistic_ns=optimistic,current_free_nominal_ns=whole-current['total_ns'],all_support_free_nominal_ns=whole-support,remaining_new_support_budget_nominal_ns=50000000-(whole-support),preparation_only_has_identified_enough_source_space=optimistic<=50000000,counterfactual_same_trace_only_not_new_run_or_runtime_lower_bound=True)


def source_cache(root,workspace_test,cost_source):
    names=[workspace_test/'contact_row_cone_offline/kernel.cpp',cost_source/'src/aruco_precision_landing_cpp/test/contact_query_slot_offline/query_slot.cpp']
    row=names[0].read_text();slot=names[1].read_text()
    need('auto & cache=factors_[id];auto it=cache.find(q.leaf);'in row and'if(it==cache.end())'in row and'cache.emplace(q.leaf,std::move(factor))'in row,'actual per family/leaf preparation already cached')
    need('factor.r.triangularView<Eigen::Upper>().solve(factor.q.transpose()*direction)'in row,'actual subsequent q uses retained QR')
    need('b.inverse.transpose()*direction'in slot and'next.inverse=lu.inverse()'in slot,'actual slot already stores linear map')
    return dict(row_family_prepare_already_cached=True,slot_inverse_already_cached=True,new_C_has_no_new_pointwise_information=True,source_files={str(p.relative_to(root))if p.is_relative_to(root)else str(p):sha(p)for p in names})


def per_axis(details):
    out=[]
    for axis in range(6):
        rows=[d for d in details if d['axis']==axis];values=[F(d['rectified_minus_stored'])for d in rows]
        out.append(dict(axis=axis,unit='m'if axis<3 else'rad',signed_proofs=len(rows),widened_over_own_original_unit_gate=sum(d['rectified_wider_than_original_gate']for d in rows),maximum_widening=float(max(values))if values else None,minimum_difference=float(min(values))if values else None))
    return out


def audit(root):
    workspace=root/'build/contact_support_workspace_20261025';command=json.loads((workspace/'actual_command.json').read_bytes())['command'];input_path=Path(command[3]);need(sha(input_path)==INPUT_SHA,'original all275 input')
    data=json.loads(input_path.read_bytes());report_path=workspace/'independent_report.json';need(sha(report_path)==REPORT_SHA,'original complete-family independent report')
    report=json.loads(report_path.read_bytes());need(report['original_row_completion']['signed_proofs']==617 and report['original_row_completion']['completion_rejections']==0 and report['execution_equivalence']['records']==726,'complete original evidence, not a subset')
    # Use the original committed completed-family reference, not another newly run source.
    reference=root/'build/contact_completed_family_20261025/actual_command.json';ref=json.loads(reference.read_bytes())['command'];raw=Path(ref[ref.index('--output')+1])/'raw.cpj';need(sha(raw)==RAW_SHA,'original actual complete-family raw')
    records=old.records(raw);need(len(records)==726,'all original raw records');details=[];groups=0
    for part,clock in old.physical.streams(records):
        axis=part[0]['axis'];families=[];queries=None
        for r in part:
            if r['record']=='directions':queries=r['queries']
            if r['record']!='group':continue
            groups+=1
            for f in r['families_added']:need(f['id']==len(families),'sequential existing families');families.append(f)
            for p in r['proofs']:
                if not p['signed_weights']:continue
                q=queries[p['leaf']];m=data['axes'][axis]['models'][p['leaf']];f=families[p['family']]
                need(q['id']==m['id']and q['revision']==m['revision']and q['leaf']==p['leaf'],'same actual P/q/version')
                old.family(m,dict(q=q['q'],constant_exact=str(F(q['constant_interval'][1]))),f,p)
                result=functional(m,q['q'],f['rows'],p['signed_weights'],[old.opposite(m,i)for i in f['rows']]);constant=F(q['constant_interval'][1]);stored=F(p['upper']);rectified=constant+F(result['rectified_upper']);ideal=constant+F(result['functional_upper'])
                details.append(dict(axis=axis,sign=part[0]['sign'],group=r['id'],leaf=p['leaf'],model=m['id'],revision=m['revision'],family=f['id'],functional=result,stored_upper=str(stored),ideal_functional_upper=str(ideal),rectified_upper=str(rectified),rectified_minus_stored=str(rectified-stored),ideal_minus_stored=str(ideal-stored),rectified_wider_than_original_gate=rectified-stored>F(1e-9)*max(F(1),abs(stored))))
    need(groups==24 and len(details)==617,'all24 groups/all617 signed proofs')
    costdir=root/'build/contact_causal_cost_diagnostic_20261025';cp=costdir/'independent_report.json';need(sha(cp)==COST_SHA,'same completed causal diagnostic')
    costs=json.loads(cp.read_bytes());need((costs['records'],costs['current_calls193'],costs['coefficient_calls193'],costs['native_calls193'])==(47657,1650,1088,290),'all original work retained')
    owner=next(x for x in costs['owners']if x['axis']==4 and x['owner']==1 and x['count']==3);frame=owner['frames'][193];ledger=opportunity(frame)
    cs=json.loads((costdir/'actual_command_runtime_ready.json').read_bytes())['command'];cost_source=Path(cs[cs.index('--source')+1]);cache=source_cache(root,Path(command[1]).parents[1],cost_source)
    need(not ledger['preparation_only_has_identified_enough_source_space'],'fixed preparation-only opportunity gate fails')
    return dict(pass_exact_preflight=True,groups=groups,signed_proofs=len(details),details=details,cache=cache,opportunity=ledger,per_axis_widening=per_axis(details),mixed_unit_numeric_max_is_not_a_metre_statistic=True,rectified_widened=sum(d['rectified_wider_than_original_gate']for d in details),rectified_max_widening=float(max(F(d['rectified_minus_stored'])for d in details)),rectified_max_improvement=float(min(F(d['rectified_minus_stored'])for d in details)),decision='STOP_PREPARATION_ONLY_NO_IDENTIFIED_SOURCE_GAIN',no_new_LP_or_source=True,new_runtime_C_not_constructed=True,original_physical_rows=105486,models=275,new_complete_window_executed=False,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


def dump(path,value):
    with path.open('x')as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in('root','output','timing'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();read=time.perf_counter_ns();r=audit(a.root.resolve());end=time.perf_counter_ns();dump(a.output,r);done=time.perf_counter_ns();dump(a.timing,dict(import_ns=read-START,read_bind_math_ns=end-read,encode_output_fsync_ns=done-end,total_through_report_ns=done-START,not_source_qualification=True));print(json.dumps({k:v for k,v in r.items()if k!='details'}),flush=True)

"""Read-only exact decomposition of all36 retained widening events; no LP or producer."""
import time
START=time.perf_counter_ns()
import argparse
from collections import Counter
from fractions import Fraction as F
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import mpmath as mp
HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE/'contact_feasible_basis_primal_offline'))
import read_pair as previous
# Only reuse the generic Fraction linear-system helper; no Bernstein model/LP executes.
sys.path.insert(0,str(HERE/'contact_bernstein_support_offline'))
from independent_kernel import solve as fraction_solve
mp.mp.dps=80
need=previous.need
REPORT_SHA='c50c80d57574888d6a91d6ea22e3f9ea14d7fa5998a698a490b52449f958ba6b'
BAD_IDS=(45,389,390,525,633,635,639,641,651,655,656,658,659,668,691,708,716,717,721,824,827,829,840,844,845,849,853,856,858,859,860,861,864,931,934,941)


def hashed(path,expected):
    raw=path.read_bytes();need(hashlib.sha256(raw).hexdigest()==expected,'retained identity '+str(path));return raw


def vector(values):
    need(type(values)is list and all(previous.finite(x)for x in values),'finite binary64 vector');return list(map(F,values))


def problem(model):
    p=model['problem'];n=p['columns'];need(type(n)is int and n in(2,7),'original n=2/7')
    a=vector(p['a']);b=vector(p['b']);need(len(a)==len(b)*n and len(b)<=2048,'complete original row shape')
    rows=[a[k:k+n]for k in range(0,len(a),n)]
    rows += [[F(sign)if j==k else F(0)for k in range(n)]for j in range(n)for sign in(1,-1)]
    return rows,b+[F(1)]*(2*n)


def dot(a,b):return sum((x*y for x,y in zip(a,b)),F(0))


def crosscheck(matrix,rhs,exact):
    numeric=mp.lu_solve(mp.matrix([[previous.mm(x)for x in row]for row in matrix]),mp.matrix([previous.mm(x)for x in rhs]))
    for x,y in zip(numeric,exact):need(abs(x-previous.mm(y))<=mp.mpf('1e-50')*max(1,abs(previous.mm(y))),'80digit independent basis solution')


def basis(model,row):
    a,b=problem(model);n=len(row['q']);ids=row['rows'];weights=vector(row['weights']);need(n==model['problem']['columns']and len(ids)==len(weights),'basis shape')
    need(len(set(ids))==len(ids)and all(type(i)is int and 0<=i<len(b)for i in ids),'current stable basis rows')
    if len(ids)!=n:return dict(available=False,reason='not_n_recorded_rows',strict_kkt=None)
    matrix=[a[i]for i in ids];rhs=[b[i]for i in ids];q=vector(row['q']);point=fraction_solve(matrix,rhs)
    if point is None:return dict(available=False,reason='exact_rank_deficient',strict_kkt=None)
    transpose=list(map(list,zip(*matrix)));multipliers=fraction_solve(transpose,q);need(multipliers is not None,'same exact transpose rank')
    crosscheck(matrix,rhs,point);crosscheck(transpose,q,multipliers)
    violations=[dot(face,point)-bound for face,bound in zip(a,b)];maximum=max([F(0)]+violations);primal=maximum==0;dual=min(multipliers)>=0
    weight_error=[u-v for u,v in zip(weights,multipliers)];objective=dot(q,point)
    need(objective==dot(rhs,multipliers),'exact primal/dual basis identity')
    return dict(available=True,point=list(map(str,point)),exact_multipliers=list(map(str,multipliers)),exact_objective=str(objective),max_positive_violation=str(maximum),violating_rows=[i for i,x in enumerate(violations)if x>0],negative_multiplier_positions=[i for i,x in enumerate(multipliers)if x<0],weight_minus_exact_lambda=list(map(str,weight_error)),strict_primal_feasible=primal,exact_dual_nonnegative=dual,strict_kkt=primal and dual,mid_pivot_trace=None,rank_and_solutions_checked_fraction_and80digit=True)


def selected(model,row):
    proof=previous.certificate(model,row);chosen=proof['full']if row['used_backend']else proof['sparse'];need(chosen is not None,'actual selected certificate')
    rhs=F(chosen['rhs']);residual=F(chosen['residual_l1']);upper=F(row['bound']);padding=upper-rhs-residual
    need(padding>=0 and F(chosen['exact'])==rhs+residual,'full certificate decomposition')
    numeric=row['fallback'];need(numeric is not None and numeric['stop']in range(5)and 0<=numeric['pivots']<=100,'retained numeric metadata')
    out=dict(source='full_backend'if row['used_backend']else'sparse',upper=str(upper),rhs=str(rhs),box_residual_l1=str(residual),outward_padding=str(padding),raw_native_negative_duals=proof['raw_negative_duals'],numeric_stop=numeric['stop'],numeric_initial=numeric['initial'],numeric_pivots=numeric['pivots'],numeric_clipped=numeric['clipped'],transferred=row['transferred'])
    out['basis']=dict(available=False,reason='selected_full_dual_not_a_basis',strict_kkt=None)if row['used_backend']else basis(model,row)
    return out


def bind(model,pair,query_id):
    need(type(pair)is list and len(pair)==2,'same two retained modes')
    for row in pair:
        need(row['record']=='query'and row['id']==query_id and row['axis']==model['axis']and row['leaf']==model['id']and row['revision']==model['revision'],'current original identity/version')
        previous.direction(model,row)
    for k in('id','model','axis','leaf','revision','slot','q','kind'):need(pair[0][k]==pair[1][k],'same original paired request')


def difference(model,pair,query_id):
    bind(model,pair,query_id);old,new=[selected(model,row)for row in pair];delta=F(new['upper'])-F(old['upper']);parts={k:str(F(new[k])-F(old[k]))for k in('rhs','box_residual_l1','outward_padding')}
    need(sum(map(F,parts.values()),F(0))==delta,'all algebraic differences add exactly')
    threshold=F(1e-9)*max(F(1),abs(F(old['upper'])));need(delta>threshold,'actual frozen widening set only')
    return dict(id=query_id,model=pair[0]['model'],axis=model['axis'],leaf=model['id'],revision=model['revision'],slot=pair[0]['slot'],kind=pair[0]['kind'],old=old,new=new,delta=str(delta),delta_float=float(delta),threshold=str(threshold),difference_components=parts,closed_exactly=True,algebraic_decomposition_not_unrecorded_algorithm_trace=True)


def validate_previous(report):
    need(report['status']=='STOP_FIXED_FEASIBLE_BASIS_PRIMITIVE'and report['development_pass']is False and report['complete_pair']is False and report['pass_math']is False,'original complete failure retained')
    need(report['quality_fail_ids']==list(BAD_IDS)and len(report['comparisons'])==2472,'all fixed36 from complete paired prefix')
    old,new=report['counts'];need(old['complete_query_records']==2472 and old['exit']==-9 and old['decode_error']=='truncated payload'and old['native_total']is None and old['complete_core_ms']is None,'original baseline CPU-kill/truncation/null')
    need(new['complete']is True and new['complete_query_records']==2738 and new['native_total']==513 and new['complete_core_ms']==649.204558,'original complete candidate')
    need(report['native_half_gate']is None and report['quality_full_pair_gate']is None and report['complete_cost_gate']is False,'no inferred missing qualification')
    for k in('source_gate_pass','adoptable','full_offline_goal_pass','new_complete_window_executed'):need(report[k]is False,'no broader success')
    for k in('observation_to_publication_ms','handover_ms','command_adoption_ms'):need(report[k]is None,'unexecuted source/control clocks remain null')


def audit(root):
    old=root/'build/contact_feasible_basis_primal_20261025';spec=json.loads((old/'actual_command_runtime_ready.json').read_bytes());input_path=Path(spec['command'][3]);actual=Path(spec['command'][4]);data=json.loads(hashed(input_path,previous.INPUT_SHA));report=json.loads(hashed(old/'independent_report.json',REPORT_SHA));validate_previous(report)
    models=[m for a in data['axes']for m in a['models']];need(len(models)==275 and sum(len(m['problem']['b'])for m in models)==105486,'all physical current problems')
    modes=[]
    for mode in(0,1):
        path=actual/str(mode)/'raw.cpj';count=report['counts'][mode];hashed(path,count['raw_sha256']);rows,error,offset=previous.read_stream(path)
        queries=[x for x in rows if x['record']=='query'];need(len(queries)==count['complete_query_records']and error==count['decode_error']and offset==count['decode_end_byte'],'unchanged full prefix and truncated suffix')
        need([x['id']for x in queries]==list(range(len(queries))),'no missing/duplicate/reordered records');modes.append(queries)
    details=[]
    for query_id in BAD_IDS:
        pair=[rs[query_id]for rs in modes];model=models[pair[0]['model']];d=difference(model,pair,query_id);ref=report['comparisons'][query_id]
        need(ref['id']==query_id and ref['quality']is False and d['delta']==str(F(ref['new'])-F(ref['old'])),'same previously frozen quality difference')
        details.append(d)
    counts=Counter((d['old']['source'],d['new']['source'],d['new']['basis']['strict_kkt'])for d in details)
    return dict(pass_readonly_audit=True,all36_exact_decompositions=True,details=details,categories=[dict(old_source=k[0],new_source=k[1],new_strict_kkt=k[2],count=v)for k,v in counts.items()],old_report_sha256=REPORT_SHA,input_sha256=previous.INPUT_SHA,original_rows=105486,models=275,all_missing_baseline266_preserved=True,baseline_native_total=None,baseline_complete_core_ms=None,baseline_decode_error='truncated payload',actual_native_solver_invocations=0,producer_invocations=0,mid_pivot_trace=None,new_complete_window_executed=False,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,algorithm_candidate_still_stopped=True,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


def dump(path,value):
    with path.open('x')as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in('root','output','timing'):p.add_argument('--'+key,type=Path,required=True)
    a=p.parse_args();begin=time.perf_counter_ns();report=audit(a.root.resolve());math_end=time.perf_counter_ns();dump(a.output,report);output_end=time.perf_counter_ns();dump(a.timing,dict(imports_ns=begin-START,all_read_bind_math_ns=math_end-begin,necessary_encode_output_fsync_ns=output_end-math_end,total_through_report_fsync_ns=output_end-START,source_cost_qualification=False));print(json.dumps({k:v for k,v in report.items()if k!='details'}),flush=True)

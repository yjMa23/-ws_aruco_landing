"""Independent binary64/nextafter and Fraction replay; no producer or solver import."""
import argparse
from collections import Counter
from fractions import Fraction as F
import hashlib
import json
import math
import os
from pathlib import Path
import struct

BATTERY_SHA='6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12'
IDENTITY_SHA='d655a469377220d1be6176a26c4fa0d8ef57e1542197369386c01203da82f895'
PROTOCOL_SHA='9ddcd66722e74b7602d53a3e4bf0428d479916fe0633fa61f6c159aba9efe10a'
COUNTS=dict(bootstrap_base=544,bootstrap_refined=544,precontract_100=272,precontract_193=272,state_100=275,state_193=275)
SCHEMA='contact_equivalent_rows_v1'
ROOT=Path(__file__).resolve().parents[4]


def require(value,message):
    if not value:raise ValueError(message)


def integer(value,low=0,high=2**63-1):
    require(type(value)is int and low<=value<=high,'INTEGER_TYPE_OR_RANGE')
    return value


def finite(value):
    require(type(value)in(int,float),'NONNUMERIC_OR_BOOL')
    try:value=float(value)
    except OverflowError:raise ValueError('NONFINITE_NUMBER')from None
    require(math.isfinite(value),'NONFINITE_NUMBER')
    return value


def same(actual,expected,label):
    if isinstance(expected,dict):
        require(type(actual)is dict and actual.keys()==expected.keys(),label+':KEYS')
        for key,value in expected.items():same(actual[key],value,label+':'+key)
    elif isinstance(expected,list):
        require(type(actual)is list and len(actual)==len(expected),label+':SHAPE')
        for i,(a,b)in enumerate(zip(actual,expected)):same(a,b,label+':'+str(i))
    elif type(expected)is float:
        require(struct.pack('<d',finite(actual))==struct.pack('<d',expected),label+':BINARY64')
    else:require(type(actual)is type(expected)and actual==expected,label+':VALUE')


def interval(lo,hi=None):
    lo=finite(lo);hi=lo if hi is None else finite(hi)
    require(lo<=hi,'INVALID_INTERVAL')
    return [lo,hi]


def add(a,b):
    return interval(math.nextafter(a[0]+b[0],-math.inf),math.nextafter(a[1]+b[1],math.inf))


def subtract(a,b):
    return interval(math.nextafter(a[0]-b[1],-math.inf),math.nextafter(a[1]-b[0],math.inf))


def multiply(a,b):
    products=[a[0]*b[0],a[0]*b[1],a[1]*b[0],a[1]*b[1]]
    return interval(math.nextafter(min(products),-math.inf),math.nextafter(max(products),math.inf))


def matrix(problem):
    n=integer(problem['columns'],2,7);require(n in(2,7),'COLUMN_COUNT')
    require(type(problem['a'])is list and type(problem['b'])is list,'MATRIX_ARRAY')
    m=len(problem['b']);require(m<=2062 and len(problem['a'])==n*m,'MATRIX_SHAPE')
    a=list(map(finite,problem['a']));b=list(map(finite,problem['b']))
    return [a[i*n:(i+1)*n]for i in range(m)],b


def matrix_sha256(problem):
    matrix(problem)
    return hashlib.sha256(b''.join(struct.pack('<d',float(x))for x in problem['a']+problem['b'])).hexdigest()


def pairs(rows,scale0):
    scale0=finite(scale0);require(scale0>0,'NONPOSITIVE_SCALE0')
    selected=[];last=None
    for i in range(0,len(rows)-1,2):
        if rows[i][0]!=scale0 or any(b!=-a for a,b in zip(rows[i],rows[i+1])):continue
        key=rows[i][1]
        if last is not None and key<=last:continue
        selected.append(dict(positive=i,negative=i+1,key=key));last=key
    return selected


def weights(sj,si,sk):
    numerator=sk-si;denominator=sk-sj
    require(math.isfinite(numerator)and math.isfinite(denominator)and denominator>0,'WEIGHT_FAILURE')
    t=numerator/denominator
    require(math.isfinite(t)and 0<=t<=1,'WEIGHT_FAILURE')
    theta=math.ldexp(math.floor(math.ldexp(t,52)),-52);beta=1.-theta
    require(math.isfinite(theta)and math.isfinite(beta)and 0<=theta<=1 and 0<=beta<=1,'WEIGHT_FAILURE')
    require(F(theta)+F(beta)==1,'WEIGHT_SUM_NOT_EXACT_ONE')
    return theta,beta


def attempt(rows,bounds,keys,sign,j,i,k,pop_order):
    result=dict(sign=sign,j=j,i=i,k=k,theta=None,beta=None,weights_valid=False,residual=[],
                defect=[0.,0.],upper=None,has_bound=False,accepted=False,reason='WEIGHT_FAILURE',pop_order=-1)
    try:theta,beta=weights(keys[j],keys[i],keys[k])
    except (ValueError,OverflowError,ZeroDivisionError):return result
    result.update(theta=theta,beta=beta,weights_valid=True,reason='INTERVAL_FAILURE')
    try:
        for ai,aj,ak in zip(rows[i],rows[j],rows[k]):
            r=subtract(subtract(interval(ai),multiply(interval(theta),interval(aj))),multiply(interval(beta),interval(ak)))
            result['residual'].append(r)
            result['defect']=add(result['defect'],interval(max(abs(r[0]),abs(r[1]))))
        upper=add(add(multiply(interval(theta),interval(bounds[j])),multiply(interval(beta),interval(bounds[k]))),result['defect'])
    except (ValueError,OverflowError):return result
    accepted=upper[1]<=bounds[i]
    result.update(upper=upper,has_bound=True,accepted=accepted,reason='IMPLIED'if accepted else'NOT_IMPLIED',pop_order=pop_order if accepted else-1)
    return result


def replay(problem,scale0):
    rows,bounds=matrix(problem);selected=pairs(rows,scale0);attempts=[];retained=set(range(len(rows)))
    keys={p[name]:p['key']for p in selected for name in('positive','negative')}
    for sign,name in((1,'positive'),(-1,'negative')):
        stack=[]
        for p in selected:
            stack.append(p[name])
            while len(stack)>=3:
                j,i,k=stack[-3:];result=attempt(rows,bounds,keys,sign,j,i,k,len(rows)-len(retained)+1)
                attempts.append(result)
                if not result['accepted']:break
                retained.remove(i);stack.pop(-2)
    require(len(attempts)<=max(0,4*len(selected)-8),'LINEAR_ATTEMPT_BOUND')
    return dict(pairs=selected,attempts=attempts,retained=sorted(retained))


def exact_node(rows,bounds,node):
    theta,beta=F(node['theta']),F(node['beta'])
    require(theta>=0 and beta>=0 and theta+beta==1,'EXACT_NONNEGATIVE_UNIT_SUM')
    j,i,k=(node[name]for name in('j','i','k'))
    r=[F(ai)-theta*F(aj)-beta*F(ak)for ai,aj,ak in zip(rows[i],rows[j],rows[k])]
    require(len(node['residual'])==len(r),'EXACT_RESIDUAL_COVERAGE')
    for value,pair in zip(r,node['residual']):
        require(F(pair[0])<=value<=F(pair[1]),'INWARD_RESIDUAL_INTERVAL')
    defect=sum(map(abs,r),F(0))
    rho=sum((F(max(abs(lo),abs(hi)))for lo,hi in node['residual']),F(0))
    require(F(node['defect'][0])<=rho<=F(node['defect'][1]) and defect<=F(node['defect'][1]),'INWARD_DEFECT_INTERVAL')
    rounded=theta*F(bounds[j])+beta*F(bounds[k])+rho
    value=theta*F(bounds[j])+beta*F(bounds[k])+defect
    require(F(node['upper'][0])<=rounded<=F(node['upper'][1]) and value<=F(node['upper'][1]),'INWARD_BOUND_INTERVAL')
    require(value<=F(bounds[i]),'FALSE_EXACT_IMPLICATION')
    return F(bounds[i])-value


def check_graph(problem,scale0,result):
    expected=replay(problem,scale0)
    for name in('pairs','attempts','retained'):same(result[name],expected[name],'REPLAY:'+name)
    rows,bounds=matrix(problem);removed={node['i']:node for node in result['attempts']if node['accepted']}
    retained=set(result['retained']);require(len(removed)+len(retained)==len(rows),'ORIGINAL_ROW_COVERAGE')
    require(not(retained&removed.keys()),'ROW_RETAINED_AND_REMOVED')
    slacks=[]
    for node in removed.values():
        slacks.append(exact_node(rows,bounds,node))
        for name in('j','k'):
            dependency=node[name]
            require(dependency in retained or dependency in removed and removed[dependency]['pop_order']>node['pop_order'],'CYCLIC_OR_MISSING_DEPENDENCY')
    return dict(pass_math=True,row_count=len(rows),retained_count=len(retained),candidate_pairs=len(result['pairs']),
                attempts_checked=len(result['attempts']),removed_count=len(removed),exact_nodes_checked=len(slacks),
                minimum_exact_slack=str(min(slacks))if slacks else None,DAG_acyclic=True,phase_exact_unit_sum_pass=True)


def scope(record):
    require(record['proof_schema']==SCHEMA,'PROOF_SCHEMA')
    require(type(record['H_s'])is int and record['H_s']==0,'SCOPE_H0')
    for name in('source_gate_pass','adoptable','full_offline_goal_pass'):require(record[name]is False,'SCOPE:'+name)


def check_case(case,digest,result):
    require(result['record']=='equivalent_row_result'and integer(result['id'])==integer(case['id']),'CASE_ID')
    require(result['case_sha256']==digest,'CASE_LITERAL_SHA')
    for name in('matrix_sha256','key','kind','frame_id','rhs_revision','samples','origin','current_time','model_reference'):
        same(result[name],case[name],'MODEL_IDENTITY:'+name)
    require(matrix_sha256(case['problem'])==case['matrix_sha256'],'FULL_MATRIX_SHA')
    require(integer(case['row_count'])==len(case['problem']['b']),'ORIGINAL_ROW_COUNT')
    require(type(case['spec']['scale'])is list and len(case['spec']['scale'])==case['problem']['columns'],'SCALE_SHAPE')
    require(all(finite(v)>0 for v in case['spec']['scale']),'INVALID_SCALE')
    scope(result)
    same(result['original_rows'],case['row_count'],'ORIGINAL_ROW_COUNT')
    same(result['query_count'],len(case['queries']),'ORIGINAL_QUERY_COUNT')
    same(result['phase'],case['kind']in('bootstrap_base','bootstrap_refined'),'ORIGINAL_PHASE_FLAG')
    for name in('construction_s','parse_s','validation_s'):require(finite(result[name])>=0,'NEGATIVE_CASE_TIME')
    report=check_graph(case['problem'],case['spec']['scale'][0],result)
    report.update(case_id=case['id'],kind=case['kind'],matrix_sha256=case['matrix_sha256'],construction_s=result['construction_s'])
    return report


def engineering_gates(frame_work,kind_work):
    frame=[];kind=[]
    for f,budget in((100,.02),(193,.01)):
        item=frame_work[f];w=integer(item['W']);reduced=integer(item['W_prime']);elapsed=finite(item['construction_s'])
        require(0<=reduced<=w and elapsed>=0,'FRAME_WORK_OR_CLOCK')
        frame.append(dict(frame_id=f,W=w,W_prime=reduced,construction_s=elapsed,work_gate_pass=5*reduced<=w,cost_gate_pass=elapsed<=budget))
    for name in COUNTS:
        item=kind_work[name];rows=integer(item['rows']);retained=integer(item['retained_rows'])
        require(0<=retained<=rows,'KIND_WORK')
        kind.append(dict(kind=name,rows=rows,retained_rows=retained,half_row_gate_pass=2*retained<=rows))
    return dict(frame_gates=frame,kind_gates=kind,engineering_pass=all(x['work_gate_pass']and x['cost_gate_pass']for x in frame)and all(x['half_row_gate_pass']for x in kind))


def file_sha256(path):
    h=hashlib.sha256()
    with path.open('rb')as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return h.hexdigest()


def records(path):
    with path.open('rb')as f:
        for line_no,line in enumerate(f,1):
            require(line.endswith(b'\n'),'UNTERMINATED_RECORD')
            literal=line[:-1]
            yield line_no,hashlib.sha256(literal).hexdigest(),json.loads(literal)


def qualify_identity(identity,battery_sha):
    require(identity['pass_identity']is True and identity['query_direction_identity_pass']is True and identity['inputs_unchanged']is True,'UNQUALIFIED_ORIGINAL_IDENTITY')
    require(identity['battery_sha256']==battery_sha==BATTERY_SHA,'IDENTITY_BATTERY_SHA')
    for name,value in(('case_count',2182),('phase_cases',1088),('support_queries',15340),('frames',194),('final_models',275),('inferred_contracts',24)):
        require(integer(identity[name])==value,'IDENTITY_COUNT:'+name)
    require(identity['inputs_sha256_before']==identity['inputs_sha256_after'],'IDENTITY_DEPENDENCIES_CHANGED')
    require(type(identity['case_sha256'])is list and len(identity['case_sha256'])==2182 and all(type(x)is str and len(x)==64 for x in identity['case_sha256']),'IDENTITY_LITERAL_COVERAGE')


def empty_stats():
    return dict(cases=0,original_rows=0,retained_rows=0,queries=0,phases=0,work=0,retained_work=0,construction_s=0.)


def accumulate(stats,full,kept,queries,phase,duration):
    stats['cases']+=1;stats['original_rows']+=full;stats['retained_rows']+=kept
    stats['queries']+=queries;stats['phases']+=int(phase)
    stats['work']+=full*(queries+int(phase));stats['retained_work']+=kept*(queries+int(phase));stats['construction_s']+=duration


def verify(inputs_path,raw_path,identity):
    inputs=iter(records(inputs_path));raw=iter(records(raw_path));reports=[];counts=Counter()
    kinds={k:empty_stats()for k in COUNTS};frames={f:empty_stats()for f in(100,193)}
    families={};queries=0;phases=0;case_elapsed=0.
    for index in range(2182):
        _,digest,case=next(inputs)
        require(case['record']=='joint_case'and integer(case['id'])==index and digest==identity['case_sha256'][index],'INPUT_LITERAL_OR_CASE_ORDER')
        kind=case['kind'];require(kind in COUNTS,'INPUT_KIND');counts[kind]+=1
        frame=integer(case['frame_id']);require(frame in frames,'INPUT_FRAME')
        _,_,result=next(raw);_,_,timing=next(raw)
        try:report=check_case(case,digest,result)
        except (ValueError,KeyError,TypeError,AssertionError,OverflowError)as error:
            report=dict(case_id=index,kind=kind,pass_math=False,reason=str(error),error_type=type(error).__name__)
        reports.append(report);scope(timing)
        require(timing['record']=='equivalent_row_case_timing'and integer(timing['id'])==index,'TIMING_RECORD_OR_ID')
        elapsed=finite(timing['through_result_flush_s']);encoding=finite(timing['encoding_through_result_flush_s'])
        require(0<=encoding<=elapsed,'ENCODING_OR_CASE_CLOCK')
        duration=finite(result['construction_s'])
        total=duration+finite(result['parse_s'])+finite(result['validation_s'])+encoding
        require(0<=total<=elapsed,'DISJOINT_CASE_CLOCKS');case_elapsed+=elapsed
        full=integer(case['row_count']);require(full==len(case['problem']['b']),'FULL_ROW_COUNT')
        require(type(result['retained'])is list,'RETAINED_ARRAY');kept=len(result['retained'])
        require(kept<=full,'TOO_MANY_RETAINED_ROWS')
        nq=len(case['queries']);phase=kind in('bootstrap_base','bootstrap_refined');queries+=nq;phases+=phase
        accumulate(kinds[kind],full,kept,nq,phase,duration);accumulate(frames[frame],full,kept,nq,phase,duration)
        if phase:accumulate(families.setdefault('phase',empty_stats()),full,kept,0,True,0.)
        for q in case['queries']:
            family=q['context']['kind'];require(family in('coefficient','current','future'),'QUERY_FAMILY')
            accumulate(families.setdefault(family,empty_stats()),full,kept,1,False,0.)
    _,_,prepared=next(inputs)
    same(prepared,dict(record='battery_preparation_summary',cases=2182,queries=15340,phase_cases=1088,kinds=COUNTS,
        H_s=0,full_offline_goal_pass=False,no_LP_or_QR_executed=True,source_gate_pass=False),'ORIGINAL_INPUT_SUMMARY')
    require(next(inputs,None)is None,'TRAILING_INPUT')
    require(dict(counts)==COUNTS and queries==15340 and phases==1088,'ORIGINAL_BATTERY_COUNTS')
    _,_,summary=next(raw);require(next(raw,None)is None,'TRAILING_OUTPUT');scope(summary)
    require(summary['record']=='equivalent_row_summary','SUMMARY_RECORD')
    for key,value in dict(cases=2182,queries=15340,phase_cases=1088,input_sha256=BATTERY_SHA,identity_sha256=IDENTITY_SHA,
                          LP_calls=0,QR_calls=0,NNLS_calls=0,GT_read=False).items():same(summary[key],value,'SUMMARY:'+key)
    same(summary['kinds'],kinds,'SUMMARY_KINDS');same(summary['frames'],{str(k):v for k,v in frames.items()},'SUMMARY_FRAMES')
    same(summary['families'],families,'SUMMARY_FAMILIES')
    require(finite(summary['process_through_before_summary_s'])>=case_elapsed,'PROCESS_CLOCK')
    gate=engineering_gates({f:dict(W=s['work'],W_prime=s['retained_work'],construction_s=s['construction_s'])for f,s in frames.items()},
                           {k:dict(rows=s['original_rows'],retained_rows=s['retained_rows'])for k,s in kinds.items()})
    frame_pass=all(x['work_gate_pass']for x in gate['frame_gates']);kind_pass=all(x['half_row_gate_pass']for x in gate['kind_gates'])
    time_pass=all(x['cost_gate_pass']for x in gate['frame_gates'])
    for name,value in dict(per_frame_work_gate=frame_pass,per_kind_work_gate=kind_pass,construction_gate=time_pass,prefilter_pass=gate['engineering_pass']).items():
        same(summary[name],value,'SUMMARY_GATE:'+name)
    math_pass=all(c['pass_math']for c in reports)
    return dict(pass_math=math_pass,prefilter_pass=math_pass and gate['engineering_pass'],cases=reports,cases_checked=2182,
        phase_obligations_retained=1088,support_obligations_retained=15340,summary=summary,**gate,
        no_actual_LP_QR_NNLS_or_producer_execution_by_reader=True,original_full_numeric_gate_not_removed=True,
        H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    for name in('inputs','raw','identity-report','output'):parser.add_argument('--'+name,required=True,type=Path)
    args=parser.parse_args(argv)
    paths=dict(inputs=args.inputs,raw=args.raw,identity_report=args.identity_report,reader=Path(__file__).resolve(),
               protocol=ROOT/'build/contact_equivalent_rows_20261023/protocol_before_implementation.json')
    # Reserve exclusively before expensive work; a pre-existing artifact stays intact.
    with args.output.open('x')as output:
        before={};report=dict(pass_math=False,prefilter_pass=False,H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)
        try:
            before={name:file_sha256(path)for name,path in paths.items()}
            require(before['inputs']==BATTERY_SHA and before['identity_report']==IDENTITY_SHA and before['protocol']==PROTOCOL_SHA,'FROZEN_INPUT_IDENTITY_OR_PROTOCOL_SHA')
            protocol=json.loads(paths['protocol'].read_text())
            for name,digest in protocol['source_sha256'].items():
                path=ROOT/name;require(file_sha256(path)==digest,'PROTOCOL_DOCUMENT_CHANGED:'+name)
                before[str(path)]=digest
            identity=json.loads(args.identity_report.read_text());qualify_identity(identity,before['inputs'])
            for name,digest in identity['inputs_sha256_after'].items():
                path=Path(name)if Path(name).is_absolute()else ROOT/name
                require(file_sha256(path)==digest,'IDENTITY_DEPENDENCY_CHANGED:'+name);before[str(path)]=digest
            report=verify(args.inputs,args.raw,identity)
        except (ValueError,KeyError,TypeError,AssertionError,OverflowError,OSError,StopIteration)as error:
            report.update(pass_math=False,prefilter_pass=False,reason=str(error),error_type=type(error).__name__)
        after={name:file_sha256(paths[name]if name in paths else Path(name))for name in before if (paths[name]if name in paths else Path(name)).exists()}
        report.update(input_sha256_before=before,input_sha256_after=after,inputs_unchanged=before==after)
        report['pass_math']=report['pass_math']and report['inputs_unchanged']
        report['prefilter_pass']=report['prefilter_pass']and report['pass_math']
        json.dump(report,output,indent=2,allow_nan=False);output.write('\n');output.flush();os.fsync(output.fileno())
    return 0 if report['prefilter_pass']else 1


if __name__=='__main__':raise SystemExit(main())

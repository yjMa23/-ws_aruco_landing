"""Read-only workload census and certified-envelope owner intervals. No solver."""
from collections import Counter,defaultdict
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
from pathlib import Path
import re
import struct
import os
import time
import argparse

DECODER=json.JSONDecoder()
FIELDS=re.compile(r'"(weights|library_weights|library_to_canonical|basis|basis_rows|primal|q)":')


def need(ok,why):
    if not ok:raise ValueError(why)


def sha(path):
    h=hashlib.sha256()
    with path.open('rb')as stream:
        for block in iter(lambda:stream.read(1<<20),b''):h.update(block)
    return h.hexdigest()


def save(path,data):
    with path.open('x')as out:json.dump(data,out,indent=2,allow_nan=False);out.write('\n');out.flush();os.fsync(out.fileno())


def numeric(values):
    need(all(type(x)in(int,float)and math.isfinite(x)for x in values),'FINITE_VECTOR')
    return struct.pack('<'+'d'*len(values),*values)


def encoded_fields(line):
    out=Counter()
    for match in FIELDS.finditer(line):
        value,end=DECODER.raw_decode(line,match.end());need(type(value)is list,'ARRAY_FIELD')
        out[match[1]]+=len(line[match.end():end].encode())
    return out


def face_rows(result,n):
    rows=[]
    for value in result['basis'][1:n+1]:
        variable=abs(value)
        if variable>n:rows.append(result['library_to_canonical'][variable-n-1])
    return tuple(sorted(rows))


def census(inputs,raw):
    counts=Counter();frames=defaultdict(Counter);fields=Counter();per_P=defaultdict(lambda:dict(points=set(),bases=set(),native=0))
    per_A=defaultdict(set);bad=Counter()
    with inputs.open('rb')as src,raw.open('r')as stream:
        for index in range(2182):
            literal=next(src).rstrip(b'\n');case=json.loads(literal);line=next(stream);result=json.loads(line);timing=json.loads(next(stream))
            need(case['id']==result['id']==timing['id']==index and result['case_sha256']==hashlib.sha256(literal).hexdigest(),'CASE_LITERAL')
            need(all(result[k]==case[k]for k in ('key','matrix_sha256','frame_id','rhs_revision','kind','samples')),'MODEL_IDENTITY')
            need(len(result['supports'])==len(case['queries']),'QUERY_COVERAGE')
            fields.update(encoded_fields(line));p=case['problem'];n=p['columns'];key=tuple(case['key']);frame=case['frame_id'];counts['cases']+=1
            coordinates=json.dumps({k:v for k,v in case['spec'].items()if k!='amplitude'},sort_keys=True,separators=(',',':'))
            A=sha_bytes(numeric(p['a']));pid=(key,coordinates,case['matrix_sha256']);aid=(key,coordinates,A)
            item=per_P[pid]
            if result['phase']is not None:
                counts['phases']+=1;frames[frame]['phases']+=1
                for name in('weights','library_weights'):
                    values=result['phase'][name];numeric(values);counts['phase_'+name+'_entries']+=len(values)
                    counts['phase_'+name+'_zero']+=sum(x==0 for x in values);counts['phase_'+name+'_nonzero']+=sum(x!=0 for x in values)
            for query,support in zip(case['queries'],result['supports']):
                need(query['id']==support['query_id']and numeric(query['q'])==numeric(support['q']),'DIRECTION_IDENTITY')
                counts['support_obligations']+=1;frames[frame]['support_obligations']+=1
                counts['zero_directions']+=all(x==0 for x in query['q'])
                for name in('weights','library_weights'):
                    values=support[name];numeric(values);counts['support_'+name+'_entries']+=len(values)
                    counts['support_'+name+'_zero']+=sum(x==0 for x in values);counts['support_'+name+'_nonzero']+=sum(x!=0 for x in values)
                if not support['native_called']:
                    counts['no_native']+=1;continue
                counts['native_supports']+=1;frames[frame]['native_supports']+=1
                rows=face_rows(support,n);point=numeric(support['primal']);item['native']+=1;item['points'].add(point)
                counts['full_n_face_queries'if len(rows)==n else'slack_face_queries']+=1
                if len(rows)==n:item['bases'].add(rows);per_A[aid].add(rows)
                if not support['valid']:bad[support['reason']]+=1
            counts['state_cases']+=case['kind'].startswith('state_')
        prepared=json.loads(next(src));summary=json.loads(next(stream));need(next(src,None)is None and next(stream,None)is None,'COMPLETE_EOF')
        need(prepared['cases']==summary['cases']==counts['cases']==2182 and counts['support_obligations']==15340 and counts['phases']==1088,'FULL_COUNTS')
    counts['numeric_P_groups']=len(per_P);counts['numeric_A_groups_with_full_face_basis']=len(per_A)
    counts['distinct_numeric_points_per_P']=sum(len(x['points'])for x in per_P.values())
    counts['distinct_full_face_bases_per_P']=sum(len(x['bases'])for x in per_P.values())
    counts['distinct_full_face_bases_per_A']=sum(map(len,per_A.values()))
    return dict(counts=dict(counts),frames={k:dict(v)for k,v in frames.items()},array_value_bytes=dict(fields),
        raw_true_failure_reasons=dict(bad),numeric_points_not_strict_feasibility_proofs=True,
        shared_A_does_not_authorize_old_RHS_point_or_multiplier_reuse=True)


def sha_bytes(data):return hashlib.sha256(data).hexdigest()


def owners(groups,expected):
    reports=[];possible=Counter();maxima=Counter();total=0;eliminated=0
    for context,items in sorted(groups.items()):
        need({x['leaf']for x in items}==expected[context[0]]and len(items)==len(expected[context[0]]),'FULL_GROUP_COVERAGE')
        need(all(x['lo']<=x['hi']for x in items),'OWNER_INTERVAL_ORDER')
        lower=max(x['lo']for x in items);upper=max(x['hi']for x in items)
        candidates=[x['leaf']for x in items if x['hi']>=lower]
        actual=[x['leaf']for x in items if x['hi']==upper]
        possible.update(candidates);maxima.update(actual);total+=len(items);eliminated+=len(items)-len(candidates)
        reports.append(dict(context=context,group_members=len(items),candidate_owners=candidates,upper_owners=actual,
            max_lower_exact=str(lower),max_upper_exact=str(upper)))
    return dict(groups=len(reports),members=total,provably_below_other_expression_lower=eliminated,
        candidate_owner_memberships=total-eliminated,unique_candidate_owner_leaves=len(possible),
        unique_recorded_upper_owner_leaves=len(maxima),candidate_owner_occurrences=dict(possible),groups_detail=reports,
        source_speedup_or_leaf_omission_authorized=False)


def model_axes(path):
    byaxis=defaultdict(set);models={}
    with lzma.open(path,'rt')as stream:
        for line in stream:
            x=json.loads(line)
            if x.get('record')=='model':models[x['index']]=x;byaxis[x['key'][1]].add(x['index'])
    need(len(models)==275 and set(byaxis)==set(range(6)),'ALL_ORIGINAL_MODELS');return models,byaxis


def continuous_owners(raw_path,report_path,models,expected):
    report=json.loads(report_path.read_text());need(report['pass_math']is True and report['queries']==39600,'OLD_MATH_QUALIFIED')
    need(report['inputs_sha256']['raw']==sha(raw_path),'OLD_REPORT_RAW_LINK');groups=defaultdict(list);count=0
    with lzma.open(raw_path,'rt')as stream:
        for i,line in enumerate(stream):
            x=json.loads(line);proof=report['proofs'][i];c=x['context'];leaf=c['leaf'];model=models[leaf]
            need(x['id']==proof['id']==i and proof['pass']is True and x['matrix_sha256']==model['matrix_sha256'],'OLD_CONTROL_IDENTITY')
            need(c['axis']==model['key'][1],'CONTROL_AXIS')
            constant=F(x['objective_pad'])+F(x['additive'][1]);upper=F(x['upper']);lower=F(proof['lower_exact'])+constant
            need(upper>=F(proof['upper_exact'])+constant,'EXISTING_EXPRESSION_UPPER')
            key=(c['axis'],c['derivative'],c['branch'],c['sign'],c['control'])
            groups[key].append(dict(leaf=leaf,lo=lower,hi=upper));count+=1
    need(count==39600 and len(report['proofs'])==count,'OLD_CONTROL_COUNT');return owners(groups,expected)


def endpoint_owners(sources,models,expected):
    groups=defaultdict(list);count=0
    for raw_path,report_path,wanted in sources:
        report=json.loads(report_path.read_text());need(report['pass_math']is True and report['queries']==wanted,'OLD_ENDPOINT_MATH')
        need(all(sha(raw_path.parent/name)==digest for name,digest in report['inputs_sha256'].items()),'OLD_ENDPOINT_DEPENDENCIES')
        with lzma.open(raw_path,'rt')as stream:
            for i,line in enumerate(stream):
                x=json.loads(line);request=x['input'];proof=report['support_proofs'][i];model=request['model'];leaf=model['index']
                need(proof['id']==request['id']==i and proof['pass']is True and all(models[leaf][k]==v for k,v in model.items()),'ENDPOINT_MODEL_IDENTITY')
                need(proof['context']['leaf']==leaf and proof['context']['axis']==model['key'][1]and proof['context']['sign']==request['sign']and proof['context']['tau']==request['tau'],'ENDPOINT_CONTEXT')
                need(request['origin']==request['current_time']==1009.65,'ORIGINAL_CLOCK')
                constant=F(x['output']['additive'][1]);upper=F(proof['upper_error_exact'])
                need(upper>=F(proof['upper_exact'])+constant,'EXISTING_ENDPOINT_EXPRESSION_UPPER')
                lower=F(proof['lower_exact'])+constant;key=(model['key'][1],request['sign'],request['tau'])
                groups[key].append(dict(leaf=leaf,lo=lower,hi=upper));count+=1
        need(i+1==wanted and len(report['support_proofs'])==wanted,'ENDPOINT_COUNT')
    need(count==3850,'COMPLETE_ENDPOINTS');return owners(groups,expected)


def selftest():
    sample='{"q":[1.0],"text":"escaped \\\"q\\\": ","object":{"weights":[0.0,-0.0,1e-4]}}'
    fields=encoded_fields(sample);need(fields['q']==5 and fields['weights']==len('[0.0,-0.0,1e-4]'),'EXACT_FIELD_SPAN_SELFTEST')
    r=owners({(0,):[dict(leaf=0,lo=F(1),hi=F(2)),dict(leaf=1,lo=F(2),hi=F(3))]}, {0:{0,1}})
    need(r['candidate_owner_memberships']==2,'EQUALITY_NOT_DROPPED')
    r=owners({(0,):[dict(leaf=0,lo=F(0),hi=F(1)),dict(leaf=1,lo=F(2),hi=F(3))]}, {0:{0,1}})
    need(r['candidate_owner_memberships']==1 and r['unique_candidate_owner_leaves']==1,'STRICT_DOMINANCE_SELFTEST')
    for call in (lambda:numeric([float('nan')]),lambda:owners({(0,):[dict(leaf=0,lo=F(0),hi=F(1))]},{0:{0,1}})):
        try:call()
        except ValueError:pass
        else:raise AssertionError('rejection selftest failed')


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--root',type=Path,required=True);parser.add_argument('--run',type=Path,required=True)
    args=parser.parse_args();root=args.root.resolve();run=args.run.resolve()
    selftest();before=json.loads((run/'before_execution.json').read_text());need(all(sha(root/p)==h for p,h in before['files'].items()),'FROZEN_INPUTS')
    started=time.perf_counter();base=root/'build';models,expected=model_axes(base/'contact_direction_matched_support_20261023/models.jsonl.xz')
    work=census(base/'contact_primal_stream_20261023/inputs/battery.jsonl',base/'contact_persistent_lp_full_20261023/actual_battery/raw.jsonl')
    controls=continuous_owners(base/'contact_direction_matched_support_20261023/certified_complete_raw.jsonl.xz',base/'contact_direction_matched_support_20261023/certified_complete_independent_report.json',models,expected)
    endpoints=endpoint_owners([(base/name/'direction_native.jsonl.xz',base/name/'independent_report.json',count)for name,count in
        [('contact_direct_future_support_20261023',1100),('contact_endpoint_curvature_envelope_20261023',2750)]],models,expected)
    unchanged=all(sha(root/p)==h for p,h in before['files'].items());need(unchanged,'INPUTS_CHANGED')
    save(run/'audit_report.json',dict(pass_audit=True,workload=work,continuous_control_owners=controls,endpoint_owners=endpoints,
        all_inputs_unchanged=unchanged,wall_s=time.perf_counter()-started,no_new_LP_QR_source_or_GT=True,counts_not_timing_predictions=True,H_s=0,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False))
    print(json.dumps(dict(pass_audit=True,workload=work,continuous_groups=controls['groups'],continuous_candidates=controls['candidate_owner_memberships'],endpoint_groups=endpoints['groups'],endpoint_candidates=endpoints['candidate_owner_memberships'])))


if __name__=='__main__':main()

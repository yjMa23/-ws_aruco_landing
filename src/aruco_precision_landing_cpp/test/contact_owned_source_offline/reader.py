"""Read-only current-P/row identity, exact sparse proofs, and causal-clock audit."""
import argparse
from collections import Counter
import copy
from fractions import Fraction as F
import hashlib
import importlib.util
import json
import lzma
from pathlib import Path
import struct

HERE=Path(__file__).resolve().parent
s=importlib.util.spec_from_file_location('owner_original_readers', HERE.parent/'contact_persistent_direction_query_offline/reader.py')
p=importlib.util.module_from_spec(s);s.loader.exec_module(p)
need,number=p.need,p.number
OWNERS=tuple((a,i,n) for a,n in enumerate((1,1,3,1,3,3)) for i in range(n))


def fingerprint(problem):
    n=problem['columns'];a=problem['a'];b=problem['b']
    need(n in (2,7) and len(a)==n*len(b), 'HASH_FULL_SHAPE')
    list(map(number,a+b))
    return hashlib.sha256(struct.pack('<QQQ',n,len(a),len(b))+struct.pack('<'+'d'*(len(a)+len(b)),*(a+b))).hexdigest()


def records(path):
    with lzma.open(path,'rt') as f:
        for line in f:
            yield json.loads(line,parse_constant=lambda _: (_ for _ in ()).throw(ValueError('NONFINITE_JSON')))


def signature(e):
    return hashlib.sha256(p.paired.literal(e)).hexdigest()


def check_clock(setup,clock,receipts):
    epoch=setup['epoch_ns'];period=setup['period_ns']
    need(period==50_000_000 and setup['publication_reserve_ns']==1_000_000, 'FROZEN_CLOCK_BUDGET')
    need(set(map(tuple,setup['owners']))==set(OWNERS) and all(v==1 for v in setup['native_threads'].values()), 'ISOLATED_SINGLE_NATIVE_THREADS')
    need(setup['start_ns']<=setup['startup_done_ns']<epoch, 'STARTUP_PAID_BEFORE_OBSERVATIONS')
    need(len(clock['sends'])==len(clock['publications'])==251,'ALL_SAMPLES_NO_DELETION')
    for i,(send,pub) in enumerate(zip(clock['sends'],clock['publications'])):
        scheduled=epoch+i*period
        need(send['id']==pub['id']==i and send['scheduled_ns']==pub['scheduled_ns']==scheduled, 'CLOCK_FRAME_IDENTITY')
        need(scheduled<=send['started_ns']<=send['completed_ns']<=pub['prepared_ns']<=pub['flushed_ns'],'CAUSE_BEFORE_PUBLICATION')
        need(pub['H_s']==0 and pub['source_gate_pass'] is pub['command_adopted'] is False,'NO_COMMAND_ON_NECESSARY_SCREEN')
    for r in receipts:
        need(r['received_ns']<=r['decoded_ns']<=r['taken_ns'],'COMPLETE_PARENT_DECODE_CLOCK')
    q=clock['query_start_ns'];done=clock['query_complete_ns'];merged=clock['merge_complete_ns'];pub=clock['publications'][193]
    complete=clock['global_groups'] is not None
    frontier=bool(complete and done-q<=25_000_000)
    full=bool(pub['frontier_complete'] and pub['envelope_complete'] and complete and
              max(done,merged,pub['flushed_ns'])<=epoch+194*period)
    need(frontier==clock['frontier_gate'] and full==clock['full193_gate'],'COST_DECISION_FROM_ACTUAL_CLOCK')
    need(clock['source_gate_pass'] is clock['adoptable'] is clock['full_offline_goal_pass'] is False,'NO_MODULE_GOAL_SUCCESS')
    return dict(frontier_gate=frontier,full193_gate=full,query_latency_ms=None if done is None else (done-q)/1e6,
                full193_ms=None if done is None or merged is None else (max(done,merged,pub['flushed_ns'])-epoch-193*period)/1e6,
                publication_over_50ms=[r['id'] for r in clock['publications'] if r['flushed_ns']>r['scheduled_ns']+period],
                startup_ms=clock['startup_ns']/1e6, full_parent_ms=clock['full_parent_ns']/1e6)


def verify(root,actual):
    original_path=root/'build/contact_row_cone_support_20261024/incremental_actual/input.json'
    need(p.paired.old.sha(original_path)=='02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f','ORIGINAL_FULL_P')
    source=json.loads(original_path.read_bytes());models=source['models']
    need(p.paired.old.sha(actual/'frames.json')=='b983eb64065b9e9a3ac7a701de0b2e24e117f43204328fde16d8c244bbd5dbe4','ORIGINAL251')
    p.paired.same(json.loads((actual/'directions.json').read_bytes()),p.directions(source))
    setup=json.loads((actual/'setup.json').read_bytes());clock=json.loads((actual/'clock.json').read_bytes())
    receipts=[json.loads(l) for l in (actual/'receipts.jsonl').read_text().splitlines()]
    clocks=check_clock(setup,clock,receipts)
    prefix=root/'build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'
    need(p.paired.old.sha(prefix)=='7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971','ORIGINAL_PREFIX')
    expected_all={a:Counter() for a in range(6)};expected_leaf={};leaf_bounds={};baseline193=None
    for e in records(prefix):
        tag=e['record']
        if tag in ('bootstrap_node','bootstrap_axis'):
            expected_all[e['axis']][signature(e)]+=1
        elif tag in ('product_bounds_initialized','product_support_event','cap_event','rhs_event','current_query_proof'):
            if tag=='current_query_proof' and e['frame_id']==193:
                leaf_bounds[e['axis'],e['leaf']]=e
            else:
                expected_leaf.setdefault((e['axis'],e['leaf']),Counter())[signature(e)]+=1
        elif tag=='frame' and e['id']==193:
            baseline193=e
    all_models={};all_queries={};costs={};raw_hash={};summaries={};native_count=upper_count=lower_count=phase_count=0
    partial_groups=[];event_count=0;point_count=0;max_gap=F(0)
    for owner in OWNERS:
        a,i,n=owner;path=actual/f'axis{a}_owner{i}.jsonl.xz';raw_hash[str(owner)]=p.paired.old.sha(path)
        got_all=Counter();got_leaf=Counter();frames={};query=None;uppers=[];lowers=[];steps=[];summary=None
        for r in records(path):
            tag=r['record']
            if tag=='event':
                e=r['value'];need(e['axis']==a,'OWNER_EVENT_AXIS')
                if e['frame_id']>193:continue
                et=e['record']
                if et in ('bootstrap_node','bootstrap_axis'):got_all[signature(e)]+=1
                elif et in ('product_bounds_initialized','product_support_event','cap_event','rhs_event','current_query_proof'):
                    got_leaf[signature(e)]+=1
                event_count+=1
            elif tag=='owner_frame':
                j=r['id'];need(j not in frames and r['axis']==a and r['owner']==i and r['count']==n,'OWNER_FRAME_IDENTITY');frames[j]=r
                scheduled=setup['epoch_ns']+j*setup['period_ns'];need(r['scheduled_ns']==scheduled<=r['received_ns']<=r['computed_ns'],'WORKER_CAUSAL_CLOCK')
                need(r['source_gate_pass'] is False and r['value']['complete'] is False,'PARTIAL_NEVER_SOURCE')
                if j==193:
                    v=r['value'];assigned=v['assigned'];population=v['population'];need(assigned==population[i::n] and v['samples']==171 and v['generation']==r['generation']==0,'ACTUAL193_OWNER_VERSION')
                    need(v['owner_complete'] is True and not v['excluded'],'CURRENT193_COMPLETE_POPULATION')
                    bounds=[leaf_bounds[a,k] for k in assigned]
                    if bounds:
                        for d in range(3):
                            need(v['current_lower'][d]==min(e['lower'][d] for e in bounds) and v['current_upper'][d]==max(e['upper'][d] for e in bounds),'ORIGINAL_PER_LEAF_CURRENT_QUERY')
                    for m in r['models']:
                        k=m['id'];need(k not in all_models and models[k]['axis']==a and models[k]['key'][3] in assigned,'MODEL_OWNERSHIP')
                        need(m['hash']==fingerprint(models[k]['problem']) and m['revision']==models[k]['revision'],'BINARY_FULL_CURRENT_P_IDENTITY')
                        p.paired.same(m['spec'],models[k]['original_spec']);all_models[k]=m
            elif tag=='owner_query_done':need(query is None,'ONE_FIXED_QUERY');query=r
            elif tag=='upper_audit':uppers.append(r)
            elif tag=='lower_audit':lowers.append(r)
            elif tag=='initialization_step':need(r['start_ns']<=r['completed_ns'],'INIT_STEP_CLOCK');steps.append(r)
            elif tag=='worker_summary':summary=r
        need(sorted(frames)==list(range(251)) and summary is not None and summary['frames']==251,'ALL_OWNER251_RETAINED')
        if a==3:
            need(all(frames[k]['generation']==1 and frames[k]['value']['owner_complete'] is False for k in (247,248,249)),'REACQUIRE_PARTIAL_NOT_VALID')
            need(frames[250]['generation']==1,'REACQUIRE_NEW_GENERATION')
        assigned=frames[193]['value']['assigned'];expected=Counter()
        for k in assigned:expected.update(expected_leaf.get((a,k),Counter()))
        need(got_all==expected_all[a] and got_leaf==expected,'ORIGINAL_ALL_BOOTSTRAP_AND_OWNED_ROWS_SUPPORTS')
        costs[str(owner)]=dict(all_frames=251,over_50ms=[k for k,e in frames.items() if e['computed_ns']>e['scheduled_ns']+50_000_000],
             frame193_ms=(frames[193]['computed_ns']-frames[193]['scheduled_ns'])/1e6,
             initialization_steps=len(steps), initialization_step_ms=sum(s['completed_ns']-s['start_ns'] for s in steps)/1e6)
        summaries[str(owner)]=summary
        need(len(uppers)==len({(r['group'],r['leaf']) for r in uppers}),'NO_DUPLICATE_UPPER')
        events={(r['group'],r['leaf']):r for r in uppers};points={}
        for r in uppers:
            g,k=r['group'],r['leaf'];q=next(q for q in source['groups'][g]['queries'] if q['leaf']==k)
            need(r['q']==q['q'] and models[k]['key'][3] in assigned,'ACTUAL_NEW_DIRECTION')
            if r['admitted']:
                p.old.upper(models[k],q,p.normalize_upper(source,r));native_count+=r['raw']['backend_attempted']
            upper_count+=1
        for r in lowers:
            g,k=r['group'],r['leaf'];q=next(q for q in source['groups'][g]['queries'] if q['leaf']==k)
            need((g,k) in events and r['q']==q['q'],'LOWER_AFTER_UPPER')
            if r['admitted']:
                points[g,k]=p.old.lower(models[k],q,r)
                w=r['witness'];ip=p.integer.mix(w['point'],w['center'],w['tau']) if w['kind']=='MIX' else list(map(p.integer.dyadic,w['point']))
                p.integer.strict(models[k]['problem'],ip);point_count+=1
                if r['phase_called']:p.integer.strict(models[k]['problem'],list(map(p.integer.dyadic,r['phase']['primal'][:-1])))
            lower_count+=1;phase_count+=r['phase_called']
        if query is None:continue
        all_queries[owner]=query;families=query['families']
        for fid,family in enumerate(families):
            need(family['id']==fid and family['axis']==a,'LOCAL_FAMILY_NAMESPACE')
            if family['source_group']>=0:
                e=events[family['source_group'],family['source_leaf']]
                need(family['rows']==[j for j,w in enumerate(e['weights']) if w>0],'ACTUAL_DISCOVERED_NONNEGATIVE_ROWS')
        for g in query['groups']:
            gid=g['id'];qmap={q['leaf']:q for q in source['groups'][gid]['queries'] if models[q['leaf']]['key'][3] in assigned}
            proof={v['leaf']:v for v in g['proofs']};need(set(proof)==set(qmap) and len(proof)==len(g['proofs']),'COMPLETE_OWNED_COHORT')
            high=None
            for k,v in proof.items():
                fid=v['family']
                if fid>=0:need(v['rows']==families[fid]['rows'],'TARGET_FULL_ROW_FAMILY')
                elif fid==-2:need(list(zip(v['rows'],v['weights']))==[(j,w) for j,w in enumerate(events[gid,k]['weights']) if w>0],'DIRECT_CURRENT_CERTIFICATE')
                else:need(fid==-1 and v['rows']==v['weights']==[],'ZERO_DIRECTION_BOX')
                u=p.old.certificate(models[k],qmap[k],v);high=u if high is None else max(high,u)
            if g['lower_leaf']<0:
                need(g['tight'] is False,'MISSING_LOWER_NO_TIGHTNESS');continue
            lg,k=g['lower_group'],g['lower_leaf'];need((lg,k) in points and k in qmap,'CURRENT_STRICT_LOWER_SOURCE')
            q=qmap[k];exact=F(q['constant_exact'])+sum((number(x)*v for x,v in zip(q['q'],points[lg,k])),F(0))
            low=number(g['lower']);need(low<=exact and high==number(g['upper']) and low<=high,'LOCAL_EXACT_CERTIFICATE')
            tight=high-low<=F(1e-9)*max(F(1),abs(low));need(g['tight']==tight,'LOCAL_TIGHTNESS');max_gap=max(max_gap,high-low)
            partial_groups.append((gid,owner,g))
    need(len(all_models)==275,'ALL275_CURRENT_P_NO_DROPPED_MODELS')
    merged_records=list(records(actual/'merge.jsonl.xz'))
    if merged_records:
        need(len(merged_records)==1 and merged_records[0]['id']==193,'ONE_MERGE')
        actual_merged=copy.deepcopy(merged_records[0]['axes'])
        for v in actual_merged:v.pop('owner_merged',None)
        p.paired.same(actual_merged,baseline193['axes']);p.paired.same(merged_records[0]['continuous'],baseline193['continuous'])
    complete=len(all_queries)==12 and all(q['complete'] for q in all_queries.values())
    if complete:
        need(len(partial_groups)>0,'NONEMPTY_ALL_GROUPS')
        all_proofs=[(gid,v['leaf']) for gid,_,g in partial_groups for v in g['proofs']]
        need(sorted(all_proofs)==sorted((gid,q['leaf']) for gid,g in enumerate(source['groups']) for q in g['queries']),'ALL132_670_PROOFS')
        by_group={}
        for gid,_,g in partial_groups:by_group.setdefault(gid,[]).append(g)
        for gid,parts in by_group.items():
            high=max(number(g['upper']) for g in parts);low=max(number(g['lower']) for g in parts)
            fixed=[]
            for q in source['groups'][gid]['queries']:
                point=list(map(F,q['point_exact']));p.old.strict(models[q['leaf']],point)
                fixed.append(F(q['constant_exact'])+sum((number(a)*x for a,x in zip(q['q'],point)),F(0)))
            need(high-max(fixed)<=F(1e-7)*max(F(1),abs(max(fixed))),'SAME_FROZEN120_FIXED_LOWER')
            need(high-low<=F(1e-9)*max(F(1),abs(low)),'GLOBAL_TIGHTNESS')
    need(all(c==0 for c in clock['exit_codes'].values()) and not clock['errors'] and not clock['exceptions'],'NO_HIDDEN_SOURCE_FAILURE')
    return dict(pass_original_rows_and_models=True,original_events_checked=event_count,models=275,
        frontier_complete=complete,completed_local_groups=len(partial_groups),upper_calls=upper_count,lower_calls=lower_count,
        native_support_calls=native_count,phase_calls=phase_count,independent_integer_points=point_count,max_local_gap_exact=str(max_gap),
        owner_costs=costs,clock=clocks,raw_sha256=raw_hash,merged_current_and_200cells_identical=bool(merged_records),
        stop_fixed_configuration=not(complete and clocks['frontier_gate'] and clocks['full193_gate']),
        source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    parser=argparse.ArgumentParser()
    for k in ('root','actual','output'):parser.add_argument('--'+k,type=Path,required=True)
    a=parser.parse_args();result=verify(a.root.resolve(),a.actual.resolve())
    with a.output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('owner_costs','raw_sha256')}))

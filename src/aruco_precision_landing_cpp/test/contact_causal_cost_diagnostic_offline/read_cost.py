"""Exact old251 semantics plus diagnostic-only query/construction/output accounting."""
import argparse,hashlib,itertools,json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_owned_journal_offline'))
import reader as legacy
import compare_actual as paired
STAGES=('result_json','certificate_record','callback_body','event_emit','other_emit_before_snapshot')
KINDS=('predict_current','predict_coefficient','initialization_current','initialization_coefficient')
FIELDS=('calls','cached','native','total_ns','native_prepare_ns','native_solve_ns','native_certify_ns','native_total_ns','total_error_bound_ns','native_field_error_bound_ns')

def need(ok,why):
    if not ok:raise ValueError(why)

def integer(x):
    need(type(x)is int and 0<=x<1<<64,'uint64 diagnostic')
    return x

def validate(event):
    d=event['causal_cost_diagnostic'];need(d['valid']is True and d['source_gate_pass']is False,'diagnostic validity only')
    need(d['phase']=='after_original_computed_before_owner_frame_emit','original snapshot boundary')
    need(d['owner_frame_emit_after_snapshot_ns']is None and d['unclassified_builder_prime_support_ns']is None,'unmeasured is null')
    need(set(d['stages'])==set(STAGES)and set(d['supports'])==set(KINDS),'complete diagnostic categories')
    for stage in d['stages'].values():
        need(set(stage)=={'calls','wall_ns','thread_cpu_ns','exceptions'},'stage schema');list(map(integer,stage.values()));need(stage['exceptions']<=stage['calls'],'exceptions subset')
        need(stage['calls']>0 or stage['wall_ns']==stage['thread_cpu_ns']==stage['exceptions']==0,'no invented interval')
    for support in d['supports'].values():
        need(set(support)==set(FIELDS),'support schema');list(map(integer,support.values()))
        need(support['cached']<=support['calls']and support['native']<=support['calls'],'query subsets')
        need(support['total_error_bound_ns']==support['calls']and support['native_field_error_bound_ns']==support['native'],'floor quantization bound')
        if support['native']==0:need(all(support[k]==0 for k in ('native_prepare_ns','native_solve_ns','native_certify_ns','native_total_ns')),'unexecuted native component')
    value=event['value'];current=d['supports']['predict_current'];coefficient=d['supports']['predict_coefficient']
    if 'calls'in value:
        for original,key in (('calls','calls'),('cached','cached'),('backend_calls','native')):need(value[original]==current[key]+coefficient[key],'original predict counters '+original)
    measured=integer(event['computed_ns'])-integer(event['received_ns']);need(measured>=0,'worker causal interval')
    exclusive=sum(d['stages'][k]['wall_ns']for k in STAGES if k!='event_emit');support_total=sum(s['total_ns']for s in d['supports'].values());bound=sum(s['total_error_bound_ns']for s in d['supports'].values())
    need(exclusive+support_total<=measured+bound,'all disjoint measured work remains inside frame')
    need(d['stages']['event_emit']['calls']>=d['stages']['callback_body']['calls'],'every callback emits')
    return dict(id=event['id'],generation=event['generation'],received_ns=event['received_ns'],computed_ns=event['computed_ns'],scheduled_ns=event['scheduled_ns'],worker_elapsed_ns=measured,predict_whole_s=value.get('whole_s'),stages=d['stages'],supports=d['supports'],exclusive_measured_wall_ns=exclusive,recorded_support_total_ns=support_total,quantization_error_bound_ns=bound,unclassified_worker_ns=max(0,measured-exclusive-support_total),unclassified_is_not_a_single_hotspot=True,owner_frame_output_after_snapshot_ns=None)

def semantic(event,diagnostic):
    e=event.copy()
    if diagnostic:
        if e['record']=='owner_frame':need('causal_cost_diagnostic'in e,'every frame diagnostic');e.pop('causal_cost_diagnostic')
        else:need('causal_cost_diagnostic'not in e,'diagnostic namespace restricted')
    else:need('causal_cost_diagnostic'not in e,'unaltered original baseline')
    return paired.semantic(e)

def audit(root,actual):
    old=root/'build/contact_lossless_owner_journal_20261024';original=old/'actual'
    need(hashlib.sha256((old/'independent_report.json').read_bytes()).hexdigest()=='1248b0cceb3688652fd64c4e24d8c2412660224a3c6d6da6502b06fb64017997','frozen original math identity')
    legacy.old.records=legacy.restored_records;proof=legacy.old.verify(root,actual)
    owners=[];all_records=0;current_calls=coefficient_calls=native=0
    for axis,owner,count in legacy.old.OWNERS:
        name=f'axis{axis}_owner{owner}.jsonl.xz';frames=[];records=0
        for before,after in itertools.zip_longest(legacy.restored_records(original/name),legacy.restored_records(actual/name)):
            need(before is not None and after is not None,'all original records retained')
            need(semantic(before,False)==semantic(after,True),'exact original251 non-clock fields')
            records+=1
            if after['record']=='owner_frame':
                need(after['id']==len(frames),'ordered complete diagnostics');frames.append(validate(after))
        need(len(frames)==251,'all251 diagnostic frames');q=frames[193]['supports'];current_calls+=q['predict_current']['calls'];coefficient_calls+=q['predict_coefficient']['calls'];native+=q['predict_current']['native']+q['predict_coefficient']['native'];all_records+=records
        owners.append(dict(axis=axis,owner=owner,count=count,frames=frames,records=records,raw_sha256=hashlib.sha256((actual/name).read_bytes()).hexdigest()))
    need((all_records,current_calls,coefficient_calls,native)==(47657,1650,1088,290),'original full coverage and193 work counts')
    setup=json.loads((actual/'setup.json').read_text());clock=json.loads((actual/'clock.json').read_text());receipts=[json.loads(s)for s in(actual/'receipts.jsonl').read_text().splitlines()]
    receipt={(tuple(r['key']),r['id']):r for r in receipts if r['record']=='owner_frame'};need(len(receipt)==3012,'all parent payload clocks')
    for o in owners:
        for f in o['frames']:
            r=receipt[(o['axis'],o['owner'],o['count']),f['id']];need(f['computed_ns']<=r['received_ns']<=r['decoded_ns']<=r['taken_ns'],'complete output and parent clocks')
            f.update(payload_received_ns=r['received_ns'],decoded_ns=r['decoded_ns'],taken_ns=r['taken_ns'],computed_to_parent_decode_ns=r['decoded_ns']-f['computed_ns'],observation_to_parent_decode_ns=r['decoded_ns']-f['scheduled_ns'])
    for key in ('query_start_ns','query_complete_ns','merge_complete_ns','global_groups'):need(clock[key]is None,'no diagnostic frontier or merge')
    return dict(pass_diagnostic_coverage_and_original_math=True,legacy_full_math=proof,records=all_records,current_calls193=current_calls,coefficient_calls193=coefficient_calls,native_calls193=native,owners=owners,setup=setup,clock=clock,scope='instrumented seen251 only; actual timings belong to this diagnostic, not original95.515614ms or performance qualification',nested_intervals_must_not_be_added=True,all_initialization_and_slow_frames_retained=True,diagnostic_overhead_not_subtracted=True,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False,new_complete_window_executed=False,handover_ms=None,command_adoption_ms=None)

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('root','actual','output'):p.add_argument('--'+key,type=Path,required=True)
    a=p.parse_args();report=audit(a.root.resolve(),a.actual.resolve())
    with a.output.open('x')as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:report[k]for k in ('pass_diagnostic_coverage_and_original_math','records','current_calls193','coefficient_calls193','native_calls193')}))

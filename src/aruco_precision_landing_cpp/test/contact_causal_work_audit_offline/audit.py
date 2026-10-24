"""Read retained complete causal streams; never load a solver, worker or GT."""
import argparse,hashlib,json,math,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_owned_journal_offline'))
import reader as journal
OWNERS=journal.old.OWNERS
# These two ancillary files were absent from the historical inventory. First fixed
# here before audit execution; not represented as identities recorded in 20261024.
LEGACY_UNLISTED_SHA={'receipts.jsonl':'616b0e261544b15cfc758c82214cd78e494f4c466cc9a5331c2a391b65a475fe','publications.jsonl':'248d522529be05114ab351b6037339051e160ad40db7c4a0843afd2045b6d597'}

def require(ok,why):
    if not ok:raise ValueError(why)

def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def integer(value):
    require(type(value)is int and value>=0,'nonnegative integer')
    return value

def timeline(worker,receipt,send,pub,run_ids):
    require(len(run_ids)==4 and len(set(run_ids))==1 and type(run_ids[0])is str,'one actual run')
    for item in (worker,receipt,send,pub):integer(item['id'])
    integer(send['scheduled_ns']);integer(pub['scheduled_ns'])
    require(worker['id']==receipt['id']==send['id']==pub['id'],'same frame')
    scheduled=integer(worker['scheduled_ns']);require(scheduled==send['scheduled_ns']==pub['scheduled_ns'],'same schedule')
    chain=[scheduled,send['started_ns'],worker['received_ns'],worker['computed_ns'],receipt['received_ns'],receipt['decoded_ns'],receipt['taken_ns']]
    list(map(integer,chain));require(chain==sorted(chain),'causal stages')
    list(map(integer,[send['completed_ns'],pub['prepared_ns'],pub['flushed_ns']]))
    require(send['started_ns']<=send['completed_ns']<=pub['prepared_ns']<=pub['flushed_ns'],'send publication clock')
    # One aggregate send end is not the per-owner write time; H0 may precede late data.
    return dict(id=worker['id'],scheduled_ns=scheduled,send_started_ns=send['started_ns'],send_completed_ns=send['completed_ns'],received_ns=worker['received_ns'],computed_ns=worker['computed_ns'],payload_received_ns=receipt['received_ns'],decoded_ns=receipt['decoded_ns'],taken_ns=receipt['taken_ns'],publication_prepared_ns=pub['prepared_ns'],publication_flushed_ns=pub['flushed_ns'],stages_ns=[b-a for a,b in zip(chain,chain[1:])],decoded_by_49ms=receipt['decoded_ns']<=scheduled+49_000_000,decoded_by_50ms=receipt['decoded_ns']<=scheduled+50_000_000)

def counts(total,cap):
    for c in (total,cap):
        for k in ('calls','backend_calls','cached'):integer(c[k])
        require(c['backend_calls']<=c['calls'] and c['cached']<=c['calls'],'counts within total')
    require(all(cap[k]<=total[k]for k in cap),'cap subset')
    return dict(total=total,cap=cap,unlogged_calls=total['calls']-cap['calls'],unlogged_backend_calls=total['backend_calls']-cap['backend_calls'],unlogged_cached=total['cached']-cap['cached'],current_only_backend_calls=None,unlogged_scope='six current supports and coefficient supports without changed cap/product; no separate native timing')

def unexecuted(clock):
    for k in ('query_start_ns','query_complete_ns','merge_complete_ns','global_groups'):require(clock[k]is None,'unexecuted '+k)

def publications_match(written,clock):
    require(len(written)==len(clock),'all publications')
    for before,after in zip(written,clock):
        require('flushed_ns'not in before and set(after)==set(before)|{'flushed_ns'},'original pre/post flush schema')
        require(before=={k:v for k,v in after.items()if k!='flushed_ns'},'all written fields identical')
        require(integer(after['flushed_ns'])>=integer(before['prepared_ns']),'post flush clock')

def work_graph(frozen):
    prefix='src/aruco_precision_landing_cpp/test/'
    facts=[
        ('worker_input',prefix+'contact_owned_source_offline/worker.cpp','history.push_back(x);if(axis) {axis->append(x);}', 'original observation append, new RHS and all prior rows retained'),
        ('initialization',prefix+'contact_owned_source_offline/worker.cpp','while(!axis->initialized())','complete original Builder plus initialization contracts before owner current'),
        ('cap_queries',prefix+'contact_persistent_forest_offline/persistent_axis.cpp','l.support->support(18+2*j+k,q)','four coefficient supports per harmonic retained leaf; numeric proposals are separate copies'),
        ('cap_audit_before_rhs',prefix+'contact_persistent_forest_offline/persistent_axis.cpp','sink_(std::move(e));l.spec.amplitude=cap;','certificate_record and synchronous sink precede amplitude/RHS state change'),
        ('rhs_after_audit',prefix+'contact_persistent_forest_offline/persistent_axis.cpp','l.support->tighten_bounds(rows,bounds);','certified same-A tightening, version and row caps commit; all math mandatory'),
        ('current_queries',prefix+'contact_persistent_forest_offline/persistent_axis.cpp','l.support->support(2*(3*d+k)+(sign==1),q)','six current supports then original Taylor reference, all bounds and failures'),
        ('proposal_callback',prefix+'contact_owned_source_offline/worker.cpp','if(id!=193||v.coefficients) {return;}','coefficient numeric proposals ignored by worker callback; problem is const reference, not a full copy'),
        ('computed_then_control_encoding',prefix+'contact_owned_source_offline/worker.cpp','{"computed_ns",now()}','computed includes initialization/predict/current P capture+hash; final control encoding/output follows'),
        ('problem_reference',prefix+'contact_query_slot_offline/query_slot.hpp','const native_support_offline::Problem & augmented_problem() const','augmented_problem accessor returns const reference; no full-copy saving may be claimed'),
        ('actual_publication_flush',prefix+'contact_owned_source_offline/run.py',"status['flushed_ns'] = time.monotonic_ns()",'publication payload is written/flushed before final clock annotation; every payload field must match'),
    ]
    result=[]
    for name,rel,text,meaning in facts:
        p=frozen/rel;s=p.read_text();require(text in s,'frozen work graph '+name);line=s[:s.index(text)].count('\n')+1
        result.append(dict(stage=name,source=rel,sha256=sha(p),line=line,anchor=text,obligation=meaning,isolated_elapsed_ns=None))
    return result

def audit(root):
    old=root/'build/contact_lossless_owner_journal_20261024';actual=old/'actual'
    require(sha(old/'independent_report.json')=='1248b0cceb3688652fd64c4e24d8c2412660224a3c6d6da6502b06fb64017997','frozen complete P/math report')
    require((old/'independent_report.json').read_bytes()==(old/'independent_isolated_report.json').read_bytes(),'retained independent report pair')
    frames_path=actual/'frames.json';require(sha(frames_path)=='b983eb64065b9e9a3ac7a701de0b2e24e117f43204328fde16d8c244bbd5dbe4','original251')
    paths=[actual/n for n in ('frames.json','directions.json','setup.json','clock.json','receipts.jsonl','publications.jsonl')]+[actual/f'axis{a}_owner{i}.jsonl.xz'for a,i,_ in OWNERS]+[actual/'merge.jsonl.xz']
    identities={p.name:sha(p)for p in paths};run_id=hashlib.sha256(json.dumps(identities,sort_keys=True).encode()).hexdigest()
    inventory=json.loads((old/'evidence_inventory.json').read_text());retained={(root/Path(k)).resolve():v for k,v in inventory.items()}
    for p in paths:
        if p.resolve()in retained:require(retained[p.resolve()]['sha256']==sha(p),'original retained input '+p.name)
        else:require(p.name in LEGACY_UNLISTED_SHA and LEGACY_UNLISTED_SHA[p.name]==sha(p),'explicit ancillary identity gap '+p.name)
    setup=json.loads((actual/'setup.json').read_text());clock=json.loads((actual/'clock.json').read_text());unexecuted(clock)
    receipts=[json.loads(s)for s in(actual/'receipts.jsonl').read_text().splitlines()];source_clocks=journal.old.check_clock(setup,clock,receipts)
    publications_match([json.loads(s)for s in(actual/'publications.jsonl').read_text().splitlines()],clock['publications'])
    require(not clock['errors']and not clock['exceptions']and len(clock['exit_codes'])==13 and set(clock['exit_codes'].values())=={0},'all original exits')
    index={}
    for receipt in receipts:
        if receipt['record']!='owner_frame':continue
        k=(*receipt['key'],receipt['id']);require(k not in index,'duplicate receipt');index[k]=receipt
    require(len(index)==12*251,'all owner receipts')
    original=root/'build/contact_row_cone_support_20261024/incremental_actual/input.json';require(sha(original)=='02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f','original complete P')
    models=json.loads(original.read_text())['models'];seen_models=set();owners=[];record_count=0;total193=dict(calls=0,backend_calls=0,cached=0);cap193=dict(total193)
    for a,i,n in OWNERS:
        rows=[];steps=[];summary=None;cap=dict(calls=0,backend_calls=0,cached=0);events193={};cap_costs=[]
        for event in journal.restored_records(actual/f'axis{a}_owner{i}.jsonl.xz'):
            record_count+=1;tag=event['record']
            if tag=='owner_frame':
                j=event['id'];require(type(j)is int and j==len(rows)and (event['axis'],event['owner'],event['count'])==(a,i,n),'ordered owner frame')
                v=event['value'];require(event['source_gate_pass']is False and v['complete']is False and v['H_s']==0,'partial never source')
                row=timeline(event,index[a,i,n,j],clock['sends'][j],clock['publications'][j],[run_id]*4)
                row.update(generation=event['generation'],owner_complete=v['owner_complete'],reason=v['reason'],predict_whole_s=v.get('whole_s'),calls=v.get('calls'),backend_calls=v.get('backend_calls'),cached=v.get('cached'))
                if row['predict_whole_s']is not None:require(type(row['predict_whole_s'])in(int,float)and math.isfinite(row['predict_whole_s'])and row['predict_whole_s']>=0,'predict cost')
                rows.append(row)
                if j==193:
                    require(v['samples']==171 and v['generation']==event['generation']==0 and v['assigned']==v['population'][i::n] and v['owner_complete']is True,'original193 owner')
                    for m in event['models']:
                        k=m['id'];require(k not in seen_models and models[k]['axis']==a,'unique model');require(m['hash']==journal.old.fingerprint(models[k]['problem'])and m['revision']==models[k]['revision']and m['spec']==models[k]['original_spec'],'current P version spec');seen_models.add(k)
                    current={k:v[k]for k in total193}
            elif tag=='initialization_step':
                require(integer(event['start_ns'])<=integer(event['completed_ns']),'initialization cost');steps.append(event)
            elif tag=='worker_summary':require(summary is None,'unique summary');summary=event
            elif tag in ('owner_query_done','upper_audit','lower_audit'):raise ValueError('unrequested query is not null')
            elif tag=='event'and event['value']['frame_id']==193:
                e=event['value'];events193[e['record']]=events193.get(e['record'],0)+1
                if e['record']=='cap_event':
                    for support in e['supports']:
                        cap['calls']+=1;cap['backend_calls']+=support['backend_attempted'];cap['cached']+=support['cached']
                        cost=support['total_s'];require(type(cost)in(int,float)and math.isfinite(cost)and cost>=0,'recorded cap support cost');cap_costs.append(cost)
        require(len(rows)==251 and summary is not None and summary['frames']==251,'complete owner251')
        for step in steps:
            j=integer(step['id']);require(j<251 and step['generation']==rows[j]['generation'] and rows[j]['received_ns']<=step['start_ns']<=step['completed_ns']<=rows[j]['computed_ns'],'all init paid within frame')
        if a==3:require(all(rows[j]['generation']==1 and not rows[j]['owner_complete']for j in (247,248,249))and rows[250]['generation']==1,'long failure recapture')
        c=counts(current,cap)
        for k in total193:total193[k]+=current[k];cap193[k]+=cap[k]
        owners.append(dict(axis=a,owner=i,count=n,frames=rows,initialization_steps=steps,summary=summary,counts193=c,events193=events193,cap_support_total_s193=sum(cap_costs),cap_support_costs_s193=cap_costs))
    require(len(seen_models)==275,'all275 P');require(record_count==47657,'all47657 records')
    c=counts(total193,cap193);require((total193['calls'],total193['backend_calls'],cap193['calls'],cap193['backend_calls'])==(2738,290,992,124),'same run exact counts')
    critical=max(owners,key=lambda o:o['frames'][193]['decoded_ns']);last=critical['frames'][193]
    require(last['decoded_ns']-last['scheduled_ns']==95_515_614,'original latest193');require(len(source_clocks['publication_over_50ms'])==16,'all late H0')
    diagnosis=json.loads((old/'cost_diagnosis.json').read_text())
    for owner in owners:
        f=owner['frames'][193];d=diagnosis[str((owner['axis'],owner['owner'],owner['count']))]
        require(f['decoded_ns']-f['scheduled_ns']==round(d['full_parent_decode_ms']*1e6),'193 receipt agrees with retained diagnosis')
        require(f['computed_ns']-f['received_ns']==round(d['worker_to_computed_ms']*1e6),'193 service agrees with retained diagnosis')
    workspace=root/'build/contact_support_workspace_20261025/independent_report.json';support=json.loads(workspace.read_text());require(support['pass_math']and support['core_inclusive_ms']==25.346905 and not support['development_pass'],'separate support failure')
    return dict(audit_pass=True,source_run_id=run_id,input_sha256=identities,historical_ancillary_inventory_gap=dict(first_fixed_before_this_audit=LEGACY_UNLISTED_SHA,not_claimed_as_20261024_recorded_hashes=True,publications_compared_to_original_hashed_clock=True,receipts193_compared_to_retained_per_owner_diagnosis=True),retained_math_report_sha256=sha(old/'independent_report.json'),records=record_count,models=275,owners=owners,source_clocks=source_clocks,counts193=c,critical_owner193=[critical['axis'],critical['owner'],critical['count']],last193_decoded_latency_ns=95_515_614,work_graph=work_graph(old/'frozen_execution/source'),separate_support_execution=dict(report_sha256=sha(workspace),core_inclusive_ms=25.346905,not_composed_into_source_clock=True),unknown_costs=dict(certificate_construction_ns=None,synchronous_codec_write_ns=None,current_only_support_ns=None,unused_numeric_proposals_ns=None,native_allocation_ns=None),decision='Existing data do not isolate enough removable work: stop performance promotion; freeze a diagnostic for certificate construction and synchronous sink before changing the source.',new_queries_executed=False,new_complete_window_executed=False,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();result=audit(a.root.resolve())
    with a.output.open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:result[k]for k in ('audit_pass','records','models','counts193','critical_owner193','last193_decoded_latency_ns','decision')}))

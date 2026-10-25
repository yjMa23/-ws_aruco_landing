"""Read the complete causal journal once; never request new LPs or alter original P."""
import argparse
from collections import Counter
from fractions import Fraction as F
import hashlib
import importlib.util
import json
import lzma
from pathlib import Path
from lifecycle_math import old,need,caps,apply_pool,snapshot,reuse


def checked(path,expected):
    raw=path.read_bytes();need(hashlib.sha256(raw).hexdigest()==expected,'ORIGINAL_SHA '+str(path));return json.loads(raw)


def bind_actual(index,actual):
    need(len(index['actual_files'])==24,'COMPLETE_FROZEN_ACTUAL_INVENTORY');seen={}
    for item in index['actual_files']:
        parts=item['path'].split('/actual/');need(len(parts)==2,'ORIGINAL_ACTUAL_PATH');rel=Path(parts[1]);need(not rel.is_absolute()and '..'not in rel.parts and str(rel)not in seen,'UNIQUE_CONTAINED_ACTUAL_FILE');raw=(actual/rel).read_bytes();need(len(raw)==item['bytes']and hashlib.sha256(raw).hexdigest()==item['sha256'],'ORIGINAL_CURRENT_ACTUAL_FILE '+str(rel));seen[str(rel)]=item['sha256']
    need('raw.cpj'in seen and all('owners/axis'+str(a)+'.cpj'in seen for a in range(6)),'ALL_SIX_CURRENT_AXIS_STREAMS');return seen


def audit(root,current_input,current_actual):
    retained=root/'build/contact_lossless_owner_journal_20261024';actual=retained/'actual';inventory=json.loads((retained/'evidence_inventory.json').read_text());protected={str((root/k).resolve()):v['sha256']for k,v in inventory.items()};identities={}
    for name in ['frames.json','directions.json','setup.json','clock.json']+[f'axis{a}_owner{i}.jsonl.xz'for a,n in enumerate((1,1,3,1,3,3))for i in range(n)]:
        p=actual/name;digest=hashlib.sha256(p.read_bytes()).hexdigest();need(protected[str(p.resolve())]==digest,'ORIGINAL_FULL_JOURNAL_IDENTITY');identities[name]=digest
    actual_index=checked(root/'docs/results/CONTACT_GLOBAL_POSITION_PUBLICATION_EVIDENCE_INDEX.json','b1f6ab1a0352615ff30f93e0ab97f78836b9709c3eb16faa32f377728b8afa6a');current_identities=bind_actual(actual_index,current_actual)
    original=checked(retained/'independent_report.json','1248b0cceb3688652fd64c4e24d8c2412660224a3c6d6da6502b06fb64017997');need((retained/'independent_report.json').read_bytes()==(retained/'independent_isolated_report.json').read_bytes(),'ORIGINAL_REPORT_PAIR');frames=checked(actual/'frames.json','b983eb64065b9e9a3ac7a701de0b2e24e117f43204328fde16d8c244bbd5dbe4');need(len(frames)==251 and [f['id']for f in frames]==list(range(251))and all(F(b['time'])>F(a['time'])for a,b in zip(frames,frames[1:])),'ALL_ORDERED_ORIGINAL_FRAMES');clock=json.loads((actual/'clock.json').read_text());need(not clock['errors']and not clock['exceptions']and len(clock['exit_codes'])==13 and set(clock['exit_codes'].values())=={0},'ALL_ORIGINAL_PROCESS_RESULTS')
    source=checked(root/'build/contact_row_cone_support_20261024/incremental_actual/input.json','02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f');data=checked(current_input,old.INPUT_SHA);need(sum(len(a['models'])for a in data['axes'])==275,'ALL_ORIGINAL_MODELS');checked(root/'build/contact_certificate_coverage_preflight_20261025/development_repaired_report.json','7c1e485e44aa9e73bb8b70fe10fef7ab3f020bf15b2bc960473d9c9c689ab03a')
    s=importlib.util.spec_from_file_location('causal_lifecycle_original_wire',Path(__file__).resolve().parent.parent/'contact_owned_journal_offline/journal_wire.py');wire=importlib.util.module_from_spec(s);s.loader.exec_module(wire);generation=[];g=0
    for f in frames:
        if f['recapture']:g+=1
        generation.append(g)
    saved={};owners=[];kinds=Counter();record_count=0
    for axis,n in enumerate((1,1,3,1,3,3)):
        for owner in range(n):
            states={};seen=[];initial=[];summary=None;event_order=-1
            with lzma.open(actual/f'axis{axis}_owner{owner}.jsonl.xz','rb')as stream:
                for record in wire.records(stream):
                    record_count+=1;kind=record['record'];kinds[kind]+=1
                    if kind=='event':
                        e=record['value'];j=e['frame_id'];need(type(j)is int and event_order<=j<251 and e['axis']==axis and e['episode']==frames[j]['episode']and e['tick']==frames[j]['tick']and old.same(e['observed_clock'],frames[j]['time'])and e['axis_generation']==(generation[j]if axis==3 else 0),'CAUSAL_EVENT_COORDINATES_AND_CLOCK');event_order=j;kinds['event:'+e['record']]+=1
                        if e['record']=='rhs_event'or 'row_pool'in e:
                            state=apply_pool(states,e)
                            if e['record']in ('cap_event','product_support_event')and j<193:saved[tuple(e[k]for k in ('episode','axis','axis_generation','leaf'))]=snapshot(e,state)
                    elif kind=='owner_frame':
                        j=record['id'];need(j==len(seen)and record['axis']==axis and record['owner']==owner and record['count']==n and record['generation']==(generation[j]if axis==3 else 0),'ALL_ORDERED_OWNER_GENERATIONS');need(record['scheduled_ns']<=record['received_ns']<=record['computed_ns']and record['source_gate_pass']is False and record['value']['complete']is False,'ORIGINAL_OWNER_CLOCK_AND_NO_QUALIFICATION');seen.append(dict(id=j,generation=record['generation'],owner_complete=record['value']['owner_complete'],scheduled_ns=record['scheduled_ns'],received_ns=record['received_ns'],computed_ns=record['computed_ns'],over_50ms=record['computed_ns']-record['scheduled_ns']>50_000_000))
                    elif kind=='initialization_step':
                        need(type(record['id'])is int and record['start_ns']<=record['completed_ns'],'INITIALIZATION_COST');initial.append(record)
                    elif kind=='worker_summary':need(summary is None,'ONE_WORKER_SUMMARY');summary=record
                    else:need(kind=='owner_boot','NO_NEW_OR_UNEXPECTED_SUPPORT_REQUESTS')
            need(len(seen)==251 and summary is not None and summary['frames']==251,'ALL251_OWNER_FRAMES_AND_SUMMARY')
            for step in initial:
                f=seen[step['id']];need(f['received_ns']<=step['start_ns']<=step['completed_ns']<=f['computed_ns']and step['generation']==f['generation'],'ALL_INITIALIZATION_PAID_INSIDE_OWNER_FRAME')
            if axis==3:need(all(seen[j]['generation']==1 and not seen[j]['owner_complete']for j in (247,248,249))and seen[250]['generation']==1,'LONG_DROPOUT_NEW_GENERATION_NOT_OLD_CACHE')
            owners.append(dict(axis=axis,owner=owner,frames=seen,initialization_steps=initial,late_frame_ids=[f['id']for f in seen if f['over_50ms']]))
    need(record_count==47657,'ALL47657_ORIGINAL_RECORDS');results=[]
    for axis in (2,4,5):
        records,error=old.load(current_actual/'owners'/f'axis{axis}.cpj');need(error is None,'COMPLETE_CURRENT_PROPOSAL_STREAM');families=[f for r in records if r['record']=='group'for f in r['families_added']];baseline={(r['id'],r['coordinate'],r['sign']):r for r in records if r['record']=='coefficient_proposal'}
        for m in sorted(data['axes'][axis]['models'],key=lambda m:m['id']):
            previous=source['models'][m['id']];need(m['problem']==previous['problem']and m['revision']==previous['revision']and m['key']==previous['key']and m['spec']==previous['original_spec']and m['samples']==171,'TARGET_COMPLETE_P_AND_IMMUTABLE_COORDINATE_BINDING');past=saved.get(tuple(m['key']))
            if past is None:results.append(dict(id=m['id'],axis=axis,status='UNKNOWN',reason='no strictly past published changed-contraction certificate'));continue
            proof=[reuse(m,p,193)for p in past];before=[]
            for j,p in enumerate(past):
                r=baseline[m['id'],2+j//2,(-1,1)[j%2]];q=dict(q=r['q'],constant_exact='0');v=r['proofs'][0];need(old.same(r['q'],p['q'])and r['revision']==m['revision'],'SAME_CURRENT_P_COEFFICIENT_REQUEST')
                if v['family']>=0:old.completed.family(m,q,families[v['family']],v)
                need(old.row.demand.certificate(m,q,v)==F(r['upper']),'ORIGINAL_CURRENT_FULL_FAMILY_PROOF');before.append(r['upper'])
            after=[p['upper_exact']for p in proof];comparison=caps.comparison(m['spec'],[before[:2],before[2:]],[after[:2],after[2:]]);results.append(dict(id=m['id'],axis=axis,status='PASS_NECESSARY_ONLY'if comparison['not_weaker']else'STOP',comparison=comparison,proofs=proof,past_certificates=past))
    need(len(results)==272,'ALL272_LIFECYCLE_ATTEMPTS');counts=Counter(r['status']for r in results);return dict(kind='finite_readonly_same_direction_past_published_certificate_lifecycle',identities=identities,current_actual_identities=current_identities,records=record_count,record_kinds=dict(kinds),owners=owners,models=results,status_counts=dict(counts),first_weakened_id=next((r['id']for r in results if r['status']=='STOP'),None),all1088_current_P_certificates_checked=sum(len(r.get('proofs',[]))for r in results),fixed_strategy_status='STOP'if counts['STOP']else'UNKNOWN'if counts['UNKNOWN']else'PASS_NECESSARY_ONLY',whole_previous_P_monotonicity='UNKNOWN',old_unchanged_support_calls_not_invented=True,source_algorithm_not_implemented=True,all_endpoint_and_coefficient_85_percent_work_reduction=None,complete_causal_source_cost=None,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,allow_new_complete_candidate=False,audit_native_solver_calls=0,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False,original_source_clock_report=original['clock'])


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--current-input',type=Path,required=True);p.add_argument('--current-actual',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();value=audit(a.root.resolve(),a.current_input,a.current_actual)
    with a.output.open('x')as out:json.dump(value,out,indent=2,allow_nan=False);out.write('\n')

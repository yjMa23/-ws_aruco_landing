"""Bind every actual current coefficient return and complete pre/post contraction P."""
from collections import Counter
from fractions import Fraction as F
import hashlib
import importlib.util
import json
import lzma
from pathlib import Path
from contraction_math import old,need,caps,TIME_KEYS,canonical,budget,context,check_certificate,rhs_update


def checked(path,sha):
    raw=path.read_bytes();need(hashlib.sha256(raw).hexdigest()==sha,'FROZEN_SHA '+str(path));return json.loads(raw)


def current_proposals(path):
    need(hashlib.sha256(path.read_bytes()).hexdigest()=='cf68aa7ae07cb2c367f17a8bb1e25849a1f044d9256709b6ab0fb946ff95e459','ORIGINAL_COMPLETE_PROPOSALS');batches={};targets={};all_pre=set();all_target=set()
    with path.open()as stream:
        for literal in stream:
            e=json.loads(literal,parse_constant=lambda _:(_ for _ in ()).throw(ValueError('NONFINITE_JSON')));kind=e['record']
            if kind=='coefficient_proposals':
                key=(e['frame_id'],tuple(e['key']));need(key[0]in(100,193)and key not in all_pre,'UNIQUE_ORIGINAL_COEFFICIENT_BATCH');all_pre.add(key)
                if key[0]==193:batches[key[1]]={k:v for k,v in e.items()if k!='record'}
            else:
                need(kind=='witness_candidate','ORIGINAL_PROPOSAL_RECORD');target=e['target'];key=(target['frame_id'],tuple(target['key']));need(key[0]in(100,193)and key not in all_target,'UNIQUE_ORIGINAL_CURRENT_TARGET');all_target.add(key)
                if key[0]==193:
                    targets[key[1]]=target
                    if target['spec']['harmonic']:need(key[1]in batches and old.same(e['source'],batches[key[1]]),'ACTUAL_SAME_RUN_COEFFICIENT_SOURCE')
    need(len(all_pre)==544 and len(all_target)==550 and len(batches)==272 and len(targets)==275,'ALL_ORIGINAL544_550_AND_CURRENT272_275');return batches,targets


def owner_trace(root):
    base=root/'build/contact_lossless_owner_journal_20261024';inventory=json.loads((base/'evidence_inventory.json').read_text());identities={str((root/k).resolve()):v['sha256']for k,v in inventory.items()};s=importlib.util.spec_from_file_location('current_contract_original_wire',Path(__file__).resolve().parent.parent/'contact_owned_journal_offline/journal_wire.py');wire=importlib.util.module_from_spec(s);s.loader.exec_module(wire);anchors={};changed={};count=0
    for axis,n in enumerate((1,1,3,1,3,3)):
        for owner in range(n):
            path=base/'actual'/f'axis{axis}_owner{owner}.jsonl.xz';need(hashlib.sha256(path.read_bytes()).hexdigest()==identities[str(path.resolve())],'ORIGINAL_FULL_OWNER_STREAM');frames=[]
            with lzma.open(path,'rb')as stream:
                for record in wire.records(stream):
                    count+=1
                    if record['record']=='owner_frame':need(record['id']==len(frames),'ALL_ORDERED_OWNER_FRAMES');frames.append(record['id'])
                    if record['record']!='event':continue
                    e=record['value'];key=tuple(e[k]for k in ('episode','axis','axis_generation','leaf'))if 'leaf'in e else None
                    if e['record']=='product_bounds_initialized':need(key not in anchors,'UNIQUE_STABLE_PRODUCT_BOX_ANCHOR');anchors[key]=dict(initial_rows=e['initial_rows'],initial_samples=e['initial_samples'])
                    if e['frame_id']==193 and e['record']in ('cap_event','product_support_event'):need(key not in changed,'ONE_CURRENT_CHANGED_CONTRACTION');changed[key]=e
            need(frames==list(range(251)),'ALL251_OWNER_FRAMES')
    need(count==47657 and len(changed)==248,'ALL47657_AND248_ORIGINAL_OWNER_CONTRACTIONS');return anchors,changed


def transaction(model,source,target,initial,times):
    for c in (source,target):
        need(c['key']==model['key']and c['frame_id']==193 and c['samples']==model['samples']==171 and c['observed']==model['observed']and c['queries_accepted']is True,'CURRENT_CONTEXT_AND_ORIGINAL_QUERY_GATE');need(all(type(c[k])is int for k in ('frame_id','samples','rhs_revision')),'EXACT_CONTEXT_INTEGER_TYPES')
    need(old.same(target['problem'],model['problem'])and old.same(target['spec'],model['spec'])and target['rhs_revision']==model['revision'],'COMPLETE_ORIGINAL_TARGET_P_SPEC_VERSION');need(source['problem']['columns']==target['problem']['columns']==7 and old.same(source['problem']['a'],target['problem']['a'])and len(source['problem']['b'])==len(target['problem']['b'])and all(F(b)<=F(a)for a,b in zip(source['problem']['b'],target['problem']['b'])),'FULL_SAME_A_MONOTONE_RHS');need(old.same({k:v for k,v in source['spec'].items()if k!='amplitude'},{k:v for k,v in target['spec'].items()if k!='amplitude'}),'SAME_IMMUTABLE_NORMALIZED_COORDINATES');need(len(source['results'])==4,'ALL_FOUR_CURRENT_COEFFICIENT_DIRECTIONS');before=context({**model,'problem':source['problem']});after=context(model);items=[];bounds=[];costs=[]
    def pair(q,ids,weights,bound):
        a=check_certificate(before,q,ids,weights,bound);b=check_certificate(after,q,ids,weights,bound);need(F(b['upper_exact'])<=F(a['upper_exact']),'MONOTONE_CURRENT_CERTIFICATE');return {**a,'current_upper_exact':b['upper_exact'],'current_rhs_exact':b['rhs_exact'],'current_P_certificate_valid':True}
    for j,r in enumerate(source['results']):
        q=[0.]*7;q[2+j//2]=(-1.,1.)[j%2];need(old.same(r['q'],q),'ORIGINAL_FIXED_FOUR_DIRECTIONS');cost=budget(r);costs.append(cost);sparse=pair(q,r['rows'],r['weights'],r['sparse_bound']);native=None
        if r['backend_attempted']:
            b=r['backend'];need(len(b['dual'])==len(source['problem']['b'])-14 and all(type(w)in(int,float)and F(w)>=0 for w in b['dual']),'COMPLETE_NONNEGATIVE_ORIGINAL_NATIVE_DUAL');ids=[i if i<initial['initial_rows']else i+14 for i,w in enumerate(b['dual'])if w>0];weights=[w for w in b['dual']if w>0];native=pair(q,ids,weights,b['bound']);need(r['bound']==min(r['sparse_bound'],b['bound'])and r['used_backend']==(b['bound']<r['sparse_bound']),'ORIGINAL_SELECTED_NATIVE_OR_SPARSE')
        else:need(r['used_backend']is False and r['bound']==r['sparse_bound'],'ORIGINAL_SPARSE_SELECTION')
        items.append(dict(slot=18+j,q=q,sparse=sparse,native=native,selected='native'if r['used_backend']else'sparse',budget=cost));bounds.append(r['bound'])
    contracted=caps.contract(source['spec'],[bounds[:2],bounds[2:]]);need(old.same(contracted['amplitude'],target['spec']['amplitude']),'ORIGINAL_OUTWARD_AMPLITUDE_UPDATE');expected=rhs_update(source,initial,times,contracted['amplitude'],contracted['beta']);need(old.same(expected,target['problem']['b']),'ALL_ORIGINAL_OBSERVATION_PRODUCT_AND_UNCHANGED_RHS_BITS');changed=not old.same(source['problem']['b'],target['problem']['b'])or source['spec']['amplitude']!=target['spec']['amplitude'];need(target['rhs_revision']==source['rhs_revision']+int(changed),'EXACT_CAUSAL_RHS_REVISION');return dict(id=model['id'],axis=model['axis'],key=model['key'],source_revision=source['rhs_revision'],target_revision=target['rhs_revision'],source_amplitude=source['spec']['amplitude'],target_amplitude=target['spec']['amplitude'],rows=len(expected),changed_rows=sum(b<a for a,b in zip(source['problem']['b'],expected)),whole_current_pre_post_P_monotone=True,original_product_parents=source['problem']['b'][initial['initial_rows']-4:initial['initial_rows']],current_products=expected[initial['initial_rows']-4:initial['initial_rows']],certificates=items,actual_returned_sparse_rowsets=[r['rows']for r in source['results']],returned_rowsets_are_not_last_basis_or_strict_points=True,budget={k:sum(v[k]for v in costs)for k in ('cached','native','pivots','minimum_certificate_attempts')})


def audit(root):
    checked(root/'build/contact_joint_proposal_witness_20261024/independent_report.json','94ef12f1e2636bf6f7a99c16a71f69a1bb606b4d1e5144ebb3836ce8a8c8f687');checked(root/'build/contact_joint_proposal_witness_20261024/independent_integer.json','cba676af5be7c3bb3008ddaa06cab12ba3c553f5c324e5526eb612f4df3c4884');identity=checked(root/'build/contact_joint_proposal_witness_20261024/proposal_source_identity.json','79e7cddda2cf14fccbf5fa3d9a1af8d3e91590e2f08a5db786d0736760133360');need(set(identity['timing_keys'])==TIME_KEYS and identity['physical_seconds_and_H_s_not_masked']is True,'FROZEN_CLOSED_TIMING_MASK');checked(root/'build/contact_lossless_owner_journal_20261024/independent_report.json','1248b0cceb3688652fd64c4e24d8c2412660224a3c6d6da6502b06fb64017997');index=checked(root/'docs/results/CONTACT_GLOBAL_POSITION_PUBLICATION_EVIDENCE_INDEX.json','b1f6ab1a0352615ff30f93e0ab97f78836b9709c3eb16faa32f377728b8afa6a');input_path=Path(index['execution_manifest']['path']).parent/'input.json';data=checked(input_path,old.INPUT_SHA);frames=checked(root/'build/contact_lossless_owner_journal_20261024/actual/frames.json','b983eb64065b9e9a3ac7a701de0b2e24e117f43204328fde16d8c244bbd5dbe4');times=[f['time']for f in frames[:194]if f['available']];need(len(times)==171,'ALL_ORIGINAL_OBSERVATION_TIMES');batches,targets=current_proposals(root/'build/contact_joint_proposal_capture_20261024/proposals.jsonl');anchors,changed=owner_trace(root);results=[];common=0;missing=0
    for model in (m for a in data['axes']for m in a['models']):
        key=tuple(model['key']);target=targets[key];need(old.same(target['problem'],model['problem'])and old.same(target['spec'],model['spec'])and target['rhs_revision']==model['revision'],'ALL275_COMPLETE_TARGETS')
        if not model['spec']['harmonic']:continue
        source=batches[key]
        if key in changed:need(old.same(canonical(source['results']),canonical(changed[key]['supports'])),'ALL_COMMON_ACTUAL_NONCLOCK_RETURN_BITS');common+=4
        else:missing+=4
        results.append(transaction(model,source,target,anchors[key],times))
    need(len(results)==272 and common==992 and missing==96 and sum(r['budget']['native']for r in results)==125,'ALL1088_AND125_CURRENT_CONTRACTION_CALLS');tables=[];fixed={a:dict(trials=0,certifications=0)for a in (2,4,5)}
    actual=Path(index['execution_manifest']['path']).parents[1]/'actual'
    for axis in (2,4,5):
        path=actual/'owners'/f'axis{axis}.cpj';entry=next(v for v in index['actual_files']if v['path']==str(path));need(hashlib.sha256(path.read_bytes()).hexdigest()==entry['sha256'],'ORIGINAL_POST_P_WORK_COUNTS');records,error=old.load(path);need(error is None,'COMPLETE_ORIGINAL_POST_P_AXIS')
        for record in records:
            if record['record']in ('group','coefficient_proposal'):fixed[axis]['trials']+=record['counters']['trials'];fixed[axis]['certifications']+=record['counters']['proof_certifications']
        source_rows=[r for r in results if r['axis']==axis];sums={k:sum(r['budget'][k]for r in source_rows)for k in ('cached','native','pivots','minimum_certificate_attempts')};denominator=fixed[axis]['trials']+fixed[axis]['certifications'];insufficient=F(sums['minimum_certificate_attempts'])>F(15,100)*denominator;tables.append(dict(axis=axis,**sums,original_post_P_trials=fixed[axis]['trials'],original_post_P_certifications=fixed[axis]['certifications'],generous_combined_old_obligations=denominator,allowed15percent_exact=str(F(15,100)*denominator),retained_coefficient_certification_lower_bound_alone_exceeds_joint_budget=insufficient,new_source_runtime_or_future_lower_bound=False))
    return dict(kind='complete_current_contraction_P_certificates_and_numeric_obligations_readonly',original_proposals_sha256='cf68aa7ae07cb2c367f17a8bb1e25849a1f044d9256709b6ab0fb946ff95e459',original_input_sha256=old.INPUT_SHA,all275_targets_and105486_rows_bound=True,all272_complete_pre_post_P_updates_bound=True,all1088_source_and_current_certificates_checked=True,common_owner_returns=common,real_other_trace_unrecorded_owner_returns=missing,other_trace_clocks_never_composed=True,rows=results,work=tables,retained_trace_opportunity='STOP'if any(t['retained_coefficient_certification_lower_bound_alone_exceeds_joint_budget']for t in tables)else'UNKNOWN',source_coefficient_native_calls=125,post_P_native60_scope_unchanged=True,full_source_native60_scope_pending_user_clarification=True,future_changed_warm_trace_cost=None,new_endpoint_or_full_window_executed=False,all_old_window_and_cost_STOP_preserved=True,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,audit_native_solver_calls=0,producer_invocations=0,allow_new_complete_candidate=False,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    import argparse,os
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();value=audit(a.root.resolve())
    with a.output.open('x')as out:json.dump(value,out,indent=2,allow_nan=False);out.write('\n');out.flush();os.fsync(out.fileno())

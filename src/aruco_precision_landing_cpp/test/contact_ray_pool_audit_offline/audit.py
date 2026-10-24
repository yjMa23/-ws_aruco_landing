"""One frozen static ideal-prefix audit of original paid proofs, no new LP/source."""
import argparse
import hashlib
import json
from pathlib import Path
import sys
import time
from fractions import Fraction as F
from ray import scan,need
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_initial_strict_lower_offline'))
import verify_initial_lower as paid
physical=paid.live.physical


def audit(root):
    start=time.perf_counter_ns();parent=(root/'build/contact_initial_strict_lower_20261025').resolve();input_path=parent.parent/'frozen_execution/input.json';actual=parent.parent/'actual';data=json.loads(input_path.read_bytes());need(physical.same(data,physical.prepared(root)),'complete original275 P/spec/observations/noise/frequency/reference');bound=time.perf_counter_ns();original=paid.audit(root,input_path,actual);need(original['pass_math']and original['complete'],'original actual full certificates and strict points');verified=time.perf_counter_ns()
    with (actual/'raw.cpj').open('rb')as f:records=[paid.previous.expand(r)for _,_,r in paid.cpj.records(f)]
    owners=[];all_results=[];oldcost=json.loads((parent/'cost_attribution.json').read_text());setup=oldcost['partition']['before_first_owner_ms']
    for id,(part,clock)in enumerate(physical.streams(records)):
        axis=id//2;sign=id%2*2-1;models=data['axes'][axis]['models'];constants={};final_lowers={r['id']:r['lower']for r in part if r['record']=='group'}
        for r in part:
            if r['record']!='directions':continue
            ref=physical.cohort.continuous.current_math.reference(data['reference_axes'][axis]['curve'],data['origin'],0,(r['tau'],r['tau']));need(ref[0]==ref[1],'exact old reference')
            for q in r['queries']:constants[r['group'],q['leaf']]=F(q['pad'])+sign*(F(models[q['leaf']]['spec']['offset'])-ref[0])
        entries=scan(models,constants,part,final_lowers);old=oldcost['per_owner'][id];removed=sum(r['paid_upper_ms']for r in entries if r['covered']);floor=old['backend_elapsed_ms']-removed+old['owner_outside_frame_ms'];owners.append(dict(owner=id,axis=axis,requests=len(entries),covered=sum(r['covered']for r in entries),direct_covered=sum(r['direct_covered']for r in entries),native_requests=sum(r['native_was_attempted']for r in entries),native_covered=sum(r['native_was_attempted']and r['covered']for r in entries),optimistically_removed_backend_upper_ms=removed,retained_backend_and_owner_ms=floor));all_results.append(entries)
    coverage=[dict(axis=a,requests=sum(o['requests']for o in owners if o['axis']==a),covered=sum(o['covered']for o in owners if o['axis']==a),direct_covered=sum(o['direct_covered']for o in owners if o['axis']==a))for a in range(6)]
    for r in coverage:r['half_coverage_gate']=2*r['covered']>=r['requests']
    floor=setup+max(o['retained_backend_and_owner_ms']for o in owners);finish=time.perf_counter_ns();return dict(kind='STATIC_IDEAL_CAUSAL_RAY_NECESSARY_AUDIT',input_sha256=hashlib.sha256(input_path.read_bytes()).hexdigest(),parent_raw_sha256=hashlib.sha256((actual/'raw.cpj').read_bytes()).hexdigest(),parent_verified=True,requests=sum(r['requests']for r in coverage),owners=owners,coverage=coverage,entries=all_results,optimistic_remaining_core_ms=floor,all_frame_provider_and_postjoin_assumed_free=True,covered_upper_assumed_free_but_its_later_ray_retained=True,optimistic_final_L_never_runtime_input=True,necessary_gate=all(coverage[a]['half_coverage_gate']for a in (2,4,5))and floor<=25.,new_complete_window_executed=False,new_complete_window_s=None,old_complete_window_s=.11,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False,static_costs_ms=dict(original_binding=(bound-start)/1e6,parent_full_math=(verified-bound)/1e6,ideal_prefix_and_report=(finish-verified)/1e6,total=(finish-start)/1e6),static_audit_cost_is_not_source_runtime=True)


if __name__=='__main__':
    raise SystemExit('STOP: ideal original-ray causal-prefix pool failed coverage and optimistic complete cost; preserve evidence, do not tune or rerun')

"""Original-input geometry/coverage replay; dense guard scope is explicitly counted."""
from pathlib import Path
from decimal import localcontext
import argparse,importlib.util,json,hashlib,numpy as np
ROOT=Path(__file__).resolve().parents[4]
def module(name,path):
 s=importlib.util.spec_from_file_location(name,path);m=importlib.util.module_from_spec(s);s.loader.exec_module(m);return m
def main():
 p=argparse.ArgumentParser();p.add_argument('--frozen',type=Path,required=True);p.add_argument('--build',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();assert not a.output.exists()
 tests=ROOT/'src/aruco_precision_landing_cpp/test';variant=module('common_objective_variant',tests/'contact_variant_reservation_offline/test_variant_reservation_reference.py');guard=module('common_objective_guard',tests/'terminal_nmpc_offline/test_shrinking_curvature_reference.py');vertical=module('common_objective_vertical',tests/'contact_vertical_reachability_offline/test_coupled_reference.py')
 qualification=json.load(open(a.build/'objective_preflight.json'));assert qualification['pass'] and qualification['common_terminal_constraints']
 cases=a.build/'ordered_cases';originals=sorted(a.frozen.glob('*_request.json'));assert len(originals)==121
 failures=json.load(open(a.build/'original_failure_stems.json'))['rows'];selected={x['stem'] for x in failures};assert len(selected)==20
 for row in failures:
  assert hashlib.sha256((a.frozen/(row['stem']+'_request.json')).read_bytes()).hexdigest()==row['request_sha256']
  assert hashlib.sha256((a.frozen/(row['stem']+'_result.json')).read_bytes()).hexdigest()==row['original_result_sha256']
 excluded=[];states={};dense_events=0;scalar_only=0;maximum=0.;new_failures=[]
 view=a.build/('independent_view_'+a.output.stem);(view/'cases').mkdir(parents=True,exist_ok=False)
 for original in originals:
  stem=original.name.removesuffix('_request.json');actual=cases/original.name;assert actual.read_bytes()==original.read_bytes();e=json.load(open(cases/(stem+'_evaluation.json')));states[stem]=e['status']
  if e['status']==2:
   assert stem in ('method_7_scene_3_tick_278_attempt_0','method_7_scene_3_tick_277_attempt_1','method_7_scene_3_tick_276_attempt_1','method_7_scene_3_tick_277_attempt_0') and not (cases/(stem+'_result.json')).exists() and not e['witness']
   with localcontext() as ctx:
    ctx.prec=70;*_,sep=vertical.reference(json.loads(original.read_text())['request'],previous_thrust_error=.001,previous_rate_error=.0001);assert 0<vertical.D(e['vertical_separation_m'])<=sep
   excluded.append(stem);continue
  retained=json.load(open(cases/(stem+'_retention.json')));r=json.load(open(cases/(stem+'_result.json')))
  assert r['candidate'] is None and e['direct_plant_advances']==0
  if e['status']!=5:
   assert retained['dense_matrices'] and not e['witness'];new_failures.append(dict(stem=stem,raw=r['raw'],reason=e['reason']))
  for attempt in r['attempts']:
   for event in attempt['curvature_events']:
    if not retained['dense_matrices']:
     assert e['status']==5 and not event['hessian_before'] and not event['hessian_after'] and event['valid'] and event['post_minimum_eigenvalue']>event['rho'];scalar_only+=1;continue
    assert event['valid'] and not event['failure_reason'];n=event['active_steps']
    for suffix,key in [('before','minimum_eigenvalue'),('after','post_minimum_eigenvalue')]:
     _,_,ref,_,_,_,defect=guard.assemble(event['hessian_'+suffix],event['dynamics_a'],event['dynamics_b'],n);got=guard.matrix(event['reduced_'+suffix],4*n,4*n);comparison=guard.strict(got,ref);assert comparison['pass'] and defect<1e-12;maximum=max(maximum,comparison['maxabs_error']);spectrum=guard.classify(ref);assert guard.strict(event[key],spectrum['minimum_eigenvalue'])['pass']
     if suffix=='before':assert guard.strict(event['rho'],spectrum['rho'])['pass'] and event['projected']==spectrum['projected']
     else:assert spectrum['minimum_eigenvalue']>spectrum['rho']
    dense_events+=1
  for path in cases.glob(stem+'_*'):
   if path.is_file():(view/'cases'/path.name).symlink_to(path.resolve())
 assert 'method_7_scene_3_tick_278_attempt_0' in excluded and len(excluded)<=4
 prior_positive=set(states)-selected-set(excluded);assert len(prior_positive)==100 and all(states[s]==5 for s in prior_positive)
 outer=a.output.with_name(a.output.stem+'_outer.json');variant.replay(argparse.Namespace(frozen=a.frozen,build=view,output=outer),expected_records=(121-len(excluded),))
 result=dict(pass_=True,experiment='COST_ONLY_COMMON_GENERATED_CONSTRAINTS',original_requests_identical=121,all100_prior_bound_retained=True,original20_new_statuses={s:states[s] for s in sorted(selected)},old_legacy20_FAILs_not_overwritten_or_promoted=True,necessary_excluded=excluded,new_failures=new_failures,dense_full_tangent_events_replayed=dense_events,compact_success_scalar_events_only=scalar_only,max_matrix_error=maximum,solver_called=False,controller_unseen_test=False,full_offline_achieved=False)
 a.output.write_text(json.dumps(result,indent=2)+'\n');print({k:v for k,v in result.items() if k not in ['original20_new_statuses','new_failures']})
if __name__=='__main__':main()

"""Audit success-only diagnostic retention; full failures and all physical fields remain."""
from pathlib import Path
import argparse,copy,importlib.util,json

def read(p):return json.loads(p.read_text())
def main():
 p=argparse.ArgumentParser();p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True);p.add_argument('--unit',action='store_true');a=p.parse_args();assert not a.output.exists()
 if a.unit:
  original=read(a.cases/'export_original.json');compact=read(a.cases/'export_compact.json');rejected=read(a.cases/'export_outer_rejected.json');assert original==rejected==read(a.cases/'export_moved.json')
  expected=copy.deepcopy(original)
  for attempt in expected['attempts']:
   if attempt['raw']!=0:continue
   for name,value in attempt['cached_linearization'].items():
    if isinstance(value,list):attempt['cached_linearization'][name]=[[]for _ in value]
   for event in attempt['curvature_events']:
    for key in ['hessian_before','hessian_after','dynamics_a','dynamics_b','reduced_before','reduced_after']:event[key]=[]
  assert compact==expected and compact['attempts'][0]==original['attempts'][0]
  result=dict(pass_=True,outer_raw0_rejection_full=True,earlier_raw4_attempt_full=True,only_allowed_duplicate_matrices_removed=True,moved_diagnostic_all_fields_identical=True)
 else:
  path=Path(__file__).resolve().parents[1]/'terminal_nmpc_offline/test_shrinking_curvature_reference.py';spec=importlib.util.spec_from_file_location('retention_guard',path);guard=importlib.util.module_from_spec(spec);spec.loader.exec_module(guard)
  traces=dense=scalar=failed=0;maximum=0.
  for p in sorted(a.cases.glob('*_retention.json')):
   retention=read(p);r=read(p.with_name(p.name.replace('_retention','_result')));compact=retention['compact_success'];assert isinstance(compact,bool) and (not compact or (retention['outer_bound'] and not retention['execution_failed']))
   assert retention['all_failed_attempt_matrices_retained'] and retention['actual_solver_unchanged'];traces+=1
   for attempt in r['attempts']:
    trimmed=compact and attempt['raw']==0
    if attempt['raw']!=0:failed+=1
    if trimmed:assert all(not row for value in attempt['cached_linearization'].values()if isinstance(value,list)for row in value)
    for event in attempt['curvature_events']:
     if trimmed:
      assert all(not event[k]for k in ['hessian_before','hessian_after','dynamics_a','dynamics_b','reduced_before','reduced_after'])
      assert event['valid'] and event['post_minimum_eigenvalue']>event['rho'];scalar+=1;continue
     if not event['valid']:continue  # Full original callback failure stays a failure, never promoted.
     n=event['active_steps'];assert event['hessian_before'] and event['hessian_after']
     for suffix,key in [('before','minimum_eigenvalue'),('after','post_minimum_eigenvalue')]:
      _,_,ref,_,_,_,defect=guard.assemble(event['hessian_'+suffix],event['dynamics_a'],event['dynamics_b'],n);got=guard.matrix(event['reduced_'+suffix],4*n,4*n);comparison=guard.strict(got,ref);assert comparison['pass'] and defect<1e-12;maximum=max(maximum,comparison['maxabs_error']);spectrum=guard.classify(ref);assert guard.strict(event[key],spectrum['minimum_eigenvalue'])['pass']
      if suffix=='before':assert guard.strict(event['rho'],spectrum['rho'])['pass'] and event['projected']==spectrum['projected']
      else:assert spectrum['minimum_eigenvalue']>spectrum['rho']
     dense+=1
  assert traces>0
  result=dict(pass_=True,traces=traces,all_failed_attempts_full=True,failed_attempts=failed,full_matrix_events=dense,compact_success_scalar_events=scalar,max_full_matrix_error=maximum,solver_called=False,controller_unseen_test=False)
 a.output.write_text(json.dumps(result,indent=2)+'\n');print(result)
if __name__=='__main__':main()

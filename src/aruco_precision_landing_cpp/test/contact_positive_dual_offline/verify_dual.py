"""Independent exact original-row nonnegative certificate and complete all-return clock check."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
from dual_data import prepared,physical,need,same,dump,finite_tree,cpj
original=physical.row.old


def exact_bound(model,q,weights):
    problem=model['problem'];n=problem['columns'];need(len(weights)==len(problem['b']) and len(q)==n,'original dense dimensions');weights=list(map(F,weights));need(all(w>=0 for w in weights),'nonnegative paid dual')
    residual=[F(q[k])-sum((w*F(problem['a'][i*n+k])for i,w in enumerate(weights)),F(0))for k in range(n)]
    return sum((w*F(b)for w,b in zip(weights,problem['b'])),F(0))+sum(map(abs,residual),F(0))


def certificates(data,records):
    finite_tree([data,records]);need(records and records[-1]['record']=='summary' and len(records)==len(data['jobs'])+1,'all paid returns recorded');valid=tight=0;failures=[];gaps=[];maximum_residual=F(0);kernel=F(0);max_rows=steps=pivots=0
    for id,(job,r)in enumerate(zip(data['jobs'],records[:-1])):
        m=data['models'][job['model']];n=m['problem']['columns'];need(r['record']=='purified' and type(r['id'])is int and r['id']==id and r['model']==job['model'] and r['model_id']==m['id'] and type(r['revision'])is int and r['revision']==m['revision'] and same(r['q'],job['q']) and same(r['source'],job['source']),'original paid return provenance/version/q')
        need(job['native_status']==0 and 0<=job['native_iterations']<=100 and F(job['native_bound'])>=exact_bound(m,job['q'],job['dual']),'original paid native certificate')
        need(type(r['valid'])is bool and type(r['tight'])is bool and type(r['steps'])is int and type(r['pivots'])is int and type(r['zero_steps'])is int and 0<=r['pivots']<=r['steps']<=len(job['dual']) and 0<=r['zero_steps']<=r['steps'],'bounded elimination work')
        need(type(r['total_s'])in (int,float) and r['total_s']>=0 and r['erased_weight_max']>=0,'all actual postprocessing clocks');kernel+=F(r['total_s']);steps+=r['steps'];pivots+=r['pivots']
        if not r['valid']:
            need(r['tight'] is False and r['upper'] is None and isinstance(r['reason'],str),'explicit failed return');failures.append(dict(id=id,reason=r['reason']));continue
        valid+=1;need(len(r['rows'])<=n and all(type(i)is int and 0<=i<len(m['problem']['b'])for i in r['rows']) and all(F(w)>0 for w in r['weights']),'sparse positive original rows')
        upper=original.certificate(m,dict(q=job['q'],constant_exact='0'),r);gap=upper-F(job['native_bound']);need(not r['tight'] or gap<=F(1e-10),'absolute tightness relative to same paid certificate')
        tight+=r['tight'] and bool(r['rows']);gaps.append(float(gap));max_rows=max(max_rows,len(r['rows']));maximum_residual=max(maximum_residual,sum((max(map(abs,map(F,pair)))for pair in r['residual']),F(0)))
    summary=records[-1];need(summary['attempted']==len(data['jobs']) and summary['valid']==valid and summary['tight_nonempty']==tight and abs(F(summary['kernel_s'])-kernel)<F(1e-12),'complete all-return counts')
    need(summary['candidate_gate']==(tight>=67) and summary['native_calls']==0 and summary['only_paid_dual_postprocessing'] is True and summary['H_s']==0 and all(summary[k]is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'paid postprocessor cannot qualify source')
    return dict(pass_math=True,attempted=len(data['jobs']),valid=valid,tight_nonempty=tight,candidate_gate=tight>=67,max_rows=max_rows,max_residual_l1_upper=float(maximum_residual),bound_changes=gaps,failures=failures,steps=steps,pivots=pivots,kernel_s=float(kernel),max_bound_change=max(gaps) if gaps else None,min_bound_change=min(gaps) if gaps else None,max_erased_weight=max(r['erased_weight_max']for r in records[:-1]))


def clocks(timing,runner,launcher,candidate,kernel_s):
    finite_tree([timing,runner,launcher]);need(timing['record']=='timing' and type(runner['exit'])is int and runner['exit']==(0 if candidate else 1) and type(launcher['exit'])is int and launcher['exit']==0 and runner['failure']is None,'actual postprocessor exit')
    need(all(r[k]is False for r in (runner,launcher)for k in ('source_gate_pass','adoptable','full_offline_goal_pass')),'no paid oracle source qualification')
    values=[timing[k]for k in ('dom_ms','core_inclusive_ms','internal_inclusive_ms')]+[runner['subprocess_through_fsync_ms'],launcher['launcher_total_ms']];need(all(type(v)in (int,float)for v in values),'finite actual numeric clocks');dom,core,internal,subprocess,whole=values
    need(0<=dom and 0<=kernel_s*1000<=core<=internal<=subprocess<=whole and abs(dom+core-internal)<1e-6,'full paid postprocessor clock scopes')
    return core<=10. and whole<=450.


def audit(root,input_path,actual):
    data=json.loads(input_path.read_bytes());need(same(data,prepared(root)),'exact whole275/all83 paid role input')
    with (actual/'raw.cpj').open('rb')as f:records=[r for _,_,r in cpj.records(f)]
    if any(r['record']=='failure'for r in records):return dict(pass_math=False,complete=False,development_pass=False,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    report=certificates(data,records);timing=json.loads((actual/'native.stderr').read_bytes());runner=json.loads((actual/'runner.json').read_bytes());launcher=json.loads((actual/'launcher.json').read_bytes());cost=clocks(timing,runner,launcher,report['candidate_gate'],report['kernel_s'])
    report.update(core_inclusive_ms=timing['core_inclusive_ms'],dom_ms=timing['dom_ms'],internal_inclusive_ms=timing['internal_inclusive_ms'],runner_through_fsync_ms=runner['subprocess_through_fsync_ms'],launcher_total_ms=launcher['launcher_total_ms'],core_outside_purify_ms=timing['core_inclusive_ms']-report['kernel_s']*1000,cost_gate=cost,development_pass=report['candidate_gate'] and cost,original_paid_native_upper_calls=83,postprocessing_native_calls=0,not_runtime_discovery=True,new_complete_window_executed=False,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    return report


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();report=audit(a.root,a.input,a.actual);dump(a.output,report);print(report)

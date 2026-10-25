"""Independent Fraction + 80-digit current-row proofs; never imports producer or LP."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import sys
import mpmath as mp
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_prediction_journal_offline'))
from independent_journal import records
mp.mp.dps=80
INPUT_SHA='407112a9d2a429ed17179c45ce7a34754bb25b77540d235d90e5ab58657ff0ca'


def need(ok,why):
    if not ok:raise ValueError(why)


def finite(x):return type(x)in(int,float)and math.isfinite(x)


def mm(x):
    v=F(x);return mp.mpf(v.numerator)/v.denominator


def proof(a,b,q,weights,upper):
    need(len(a)==len(b)==len(weights)and finite(upper),'proof shape/finite')
    need(all(finite(w)and w>=0 for w in weights),'nonnegative certificate weights')
    rhs=sum((F(w)*F(v)for w,v in zip(weights,b)),F(0));residual=[F(q[j])-sum((F(w)*F(row[j])for w,row in zip(weights,a)),F(0))for j in range(len(q))]
    exact=rhs+sum(map(abs,residual),F(0));need(F(upper)>=exact,'full current rhs + box residual outer bound')
    high=sum((mm(w)*mm(v)for w,v in zip(weights,b)),mp.mpf(0))+sum((abs(mm(q[j])-sum((mm(w)*mm(row[j])for w,row in zip(weights,a)),mp.mpf(0)))for j in range(len(q))),mp.mpf(0))
    need(abs(high-mm(exact))<=mp.mpf('1e-65')*max(1,abs(high)),'independent80digit cross-check')
    return dict(rhs=str(rhs),residual_l1=str(sum(map(abs,residual),F(0))),exact=str(exact),padding=float(F(upper)-exact))


def certificate(model,row):
    p=model['problem'];n=p['columns'];a=[p['a'][i:i+n]for i in range(0,len(p['a']),n)];b=p['b'];aug=a+[[float(sign)if k==j else 0. for k in range(n)]for j in range(n)for sign in(1,-1)];rhs=b+[1.]*(2*n)
    ids=row['rows'];w=row['weights'];need(len(ids)==len(w)<=n and len(set(ids))==len(ids)and all(type(i)is int and 0<=i<len(rhs)for i in ids),'stable sparse original/box rows')
    sparse=proof([aug[i]for i in ids],[rhs[i]for i in ids],row['q'],w,row['sparse_bound']);expected=row['sparse_bound'];full=None;negative=0
    if row['backend_attempted']:
        x=row['backend'];need(x is not None,'complete backend record')
        if x['valid']:
            need(x['status']==0 and 0<=x['iterations']<=100 and len(x['dual'])==len(b),'unchanged native acceptance')
            need(all(finite(v)for v in x['dual']),'finite raw native dual');negative=sum(v<0 for v in x['dual']);full=proof(a,b,row['q'],[max(0.,v)for v in x['dual']],x['bound']);expected=min(expected,x['bound'])
        else:need(x['bound']is None,'failed backend cannot return consumable bound')
    else:need(row['backend']is None,'no invented backend')
    need(row['bound']==expected and row['used_backend']==(full is not None and row['backend']['bound']<row['sparse_bound']),'exact certificate selection')
    return dict(sparse=sparse,full=full,raw_negative_duals=negative)


def direction(model,row):
    s=model['spec'];q=row['q'];n=len(s['scale']);slot=row['slot'];need(len(q)==n and all(finite(v)for v in q),'finite fixed dimension')
    if row['kind']=='coefficient_final_P':
        need(s['harmonic']and 18<=slot<=21,'fixed coefficient slot');expected=[0.]*n;expected[2+(slot-18)//2]=1. if slot%2 else -1.;need(q==expected,'original coefficient direction');return
    need(row['kind']=='current'and slot in(0,1,6,7,12,13),'fixed current slot');d=slot//6;sign=1 if slot%2 else -1;t=mm(1009.65)-mm(s['reference']);w=mm(s['frequency']);sn=mp.sin(w*t);cs=mp.cos(w*t)
    if not s['harmonic']:terms=([1,t]if d==0 else[0,1]if d==1 else[0,0])
    elif d==0:terms=[1,t,sn,cs-1,t*cs,-t*sn,0]
    elif d==1:terms=[0,1,w*cs,-w*sn,cs-w*t*sn,-sn-w*t*cs,0]
    else:terms=[0,0,-w*w*sn,-w*w*cs,-2*w*sn-w*w*t*cs,-2*w*cs+w*w*t*sn,0]
    for v,scale,z in zip(terms,s['scale'],q):need(abs(sign*mp.mpf(v)*mm(scale)-mm(z))<=mp.mpf('2e-12')*max(1,abs(mm(z))),'80digit original current derivative direction')


def clocks(t,r):
    need(t['all_output_flush_included']is True and finite(t['complete_core_ms'])and t['complete_core_ms']>=0,'complete core clock')
    need(r['exit']in(0,1) and r['failure']is None and finite(r['parent_through_fsync_ms'])and r['parent_through_fsync_ms']>=t['complete_core_ms'],'complete parent clock/status')
    return r['exit']==0 and t['complete_core_ms']<=25. and r['parent_through_fsync_ms']<=450.


def read_stream(path):
    rows=[];error=None
    with path.open('rb')as f:
        try:
            for _,_,r in records(f):rows.append(r)
        except ValueError as e:error=str(e)
        offset=f.tell()
    return rows,error,offset


def audit(input_path,actual):
    need(hashlib.sha256(input_path.read_bytes()).hexdigest()==INPUT_SHA,'original275 P/spec/ref/physical input identity')
    data=json.loads(input_path.read_bytes());models=[m for a in data['axes']for m in a['models']];need(len(models)==275 and sum(len(m['problem']['b'])for m in models)==105486,'complete physical constraints')
    expected=[(idx,slot)for idx,m in enumerate(models)for slot in(([18,19,20,21]if m['spec']['harmonic']else[])+[0,1,6,7,12,13])]
    need(len(expected)==2738,'all original fixed directions');modes=[];certificates=[[],[]];counts=[];invalid=[];cost=True
    for mode in(0,1):
        path=actual/str(mode);rs,error,offset=read_stream(path/'raw.cpj');runner=json.loads((path/'runner.json').read_bytes());summary=rs[-1]if rs and rs[-1]['record']=='summary'else None
        rows=rs[:-1]if summary else rs;complete=summary is not None and len(rows)==2738 and error is None
        need(complete or runner['exit']!=0 or runner['failure']is not None,'incomplete/truncated output cannot claim success')
        native=transferred=checked=0
        for i,r in enumerate(rows):
            need(i<len(expected)and r['record']=='query'and r['id']==i,'complete ordered prefix, no skipped record')
            idx,slot=expected[i];m=models[idx];need(r['model']==idx and r['slot']==slot and r['axis']==m['axis']and r['leaf']==m['id']and r['revision']==m['revision'],'current constraint version and fixed slot order')
            direction(m,r);certificates[mode].append(certificate(m,r));native+=r['backend_attempted'];transferred+=r['transferred'];checked+=r['transfer_checked']
            need(r['cached']!=r['used_fallback']and (not r['transferred']or r['transfer_checked'])and finite(r['transfer_check_s'])and r['transfer_check_s']>=0,'branch schema')
            if not mode:need(not r['transfer_checked']and not r['transferred']and r['transfer_check_s']==0,'default path unchanged')
            if r['backend_attempted']and not r['backend']['valid']:invalid.append([mode,i])
            if r['used_fallback']:need(r['fallback']['stop']in range(5)and 0<=r['fallback']['pivots']<=100,'original numeric budgets')
        if summary:
            need(summary['mode']==bool(mode)and summary['models']==275 and summary['queries']==len(rows)==2738 and summary['native']==native and summary['transferred']==transferred and summary['transfer_checked']==checked,'all counters from actual calls')
            need(summary['numeric_backend_failure']==any(k==mode for k,i in invalid),'original numeric failure status')
            need(summary['source_gate_pass']is False and summary['full_offline_goal_pass']is False,'no primitive promotion')
        stderr=(path/'native.stderr').read_bytes();timing=json.loads(stderr)if complete else None
        need(finite(runner['parent_through_fsync_ms'])and runner['parent_through_fsync_ms']>=0,'all parent failure clocks retained')
        cost=(clocks(timing,runner)if complete else False)and cost
        counts.append(dict(complete=complete,complete_query_records=len(rows),native_in_complete_records=native,native_total=native if complete else None,transferred=transferred,checked=checked,complete_core_ms=timing['complete_core_ms']if timing else None,complete_parent_ms=runner['parent_through_fsync_ms'],exit=runner['exit'],failure=runner['failure'],decode_error=error,decode_end_byte=offset,raw_bytes=(path/'raw.cpj').stat().st_size,raw_sha256=hashlib.sha256((path/'raw.cpj').read_bytes()).hexdigest()))
        modes.append(rows)
    comparisons=[];quality=True
    for i,(old,new)in enumerate(zip(*modes)):
        for k in('id','model','axis','leaf','revision','slot','q','kind'):need(old[k]==new[k],'same paired direction/current constraints')
        delta=F(new['bound'])-F(old['bound']);ok=delta<=F(1e-9)*max(F(1),abs(F(old['bound'])));quality=quality and ok
        comparisons.append(dict(id=i,model=old['model'],axis=old['axis'],slot=old['slot'],old=old['bound'],new=new['bound'],delta=float(delta),quality=ok))
    launcher=json.loads((actual/'launcher.json').read_bytes());need(finite(launcher['paired_launcher_total_ms'])and launcher['paired_launcher_total_ms']>=sum(c['complete_parent_ms']for c in counts),'complete paired launch including imports/exit')
    cost=cost and launcher['paired_launcher_total_ms']<=450.;complete=all(c['complete']for c in counts)
    count_gate=counts[1]['native_total']*2<=counts[0]['native_total']if complete else None;passed=complete and quality and count_gate and cost and not invalid
    return dict(pass_math=complete,pass_all_emitted_complete_certificates=True,complete_pair=complete,models=275,original_rows=105486,required_queries_per_mode=2738,counts=counts,paired_launcher_total_ms=launcher['paired_launcher_total_ms'],certificates=certificates,comparisons=comparisons,quality_common_prefix_gate=quality,quality_full_pair_gate=quality if complete else None,quality_fail_ids=[x['id']for x in comparisons if not x['quality']],native_half_gate=count_gate,complete_cost_gate=cost,invalid_backend=invalid,development_pass=passed,status='NECESSARY_PRIMITIVE_PASS_ONLY'if passed else'STOP_FIXED_FEASIBLE_BASIS_PRIMITIVE',coefficient_queries_use_final_current_P=True,not_actual_cap_before_RHS_or_original_warm_source290=True,new_complete_window_executed=False,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in('input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();report=audit(a.input,a.actual)
    with a.output.open('x')as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:v for k,v in report.items()if k not in('certificates','comparisons')}),flush=True)

"""Exact current native provenance, sparse positive rows, residuals and whole live clocks."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline'))
from physical_data import module,need,same,finite_tree,cpj
physical=module('purified_physical_reader',Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline/verify_physical.py')
demand=physical.row.demand


def legacy_weights(model,record):
    n=model['problem']['columns'];m=len(model['problem']['b']);raw=record['raw'];weights=[0.]*(m+2*n)
    if record['full_backend_certificate']:weights[:m]=[max(0.,x)for x in raw['backend']['dual']]
    else:
        for i,w in zip(raw['rows'],raw['weights']):weights[i]=w
    return weights


def upper(model,query,record):
    finite_tree(record);old=legacy_weights(model,record);demand.upper(model,query,{**record,'weights':old});p=record['provider'];n=model['problem']['columns'];m=len(model['problem']['b'])
    need(p['kind']=='CURRENT_NATIVE_PURIFICATION' and type(p['model_id'])is int and p['model_id']==model['id'] and type(p['revision'])is int and p['revision']==model['revision'],'live provider current identity')
    need(type(p['attempted'])is bool and type(p['selected'])is bool and p['attempted']==(record['admitted'] and record['full_backend_certificate']),'actual already-paid native role')
    need(type(p['total_s'])in (int,float) and p['total_s']>=0,'inclusive provider cost')
    if not p['attempted']:
        need(p['selected'] is False and p['kernel_s'] is None and record['weights']==old,'no free purification or changed fallback');return
    b=record['raw']['backend'];need(p['native_bound']==b['bound'],'same current native bound')
    rows,bounds=demand.original(model);dual=list(map(F,old));residual=[F(q)-sum((w*r[k]for w,r in zip(dual,rows)),F(0))for k,q in enumerate(query['q'])]
    need(F(b['bound'])>=sum((w*v for w,v in zip(dual,bounds)),F(0))+sum(map(abs,residual),F(0)),'original dense nonnegative certificate')
    need(type(p['valid'])is bool and type(p['tight'])is bool and isinstance(p['reason'],str) and type(p['steps'])is int and type(p['pivots'])is int and type(p['zero_steps'])is int and 0<=p['pivots']<=p['steps']<=m and 0<=p['zero_steps']<=p['steps'],'bounded live elimination')
    need(type(p['kernel_s'])in (int,float) and 0<=p['kernel_s']<=p['total_s'] and p['erased_weight_max']>=0,'all purification clocks')
    expected=old
    if p['valid']:
        need(all(F(w)>=0 for w in b['dual']),'no clipping negative native dual')
        need(len(p['rows'])<=n and len(p['rows'])==len(p['weights']) and all(type(i)is int and 0<=i<m for i in p['rows']) and all(F(w)>0 for w in p['weights']),'sparse positive original physical rows')
        U=demand.certificate(model,dict(q=query['q'],constant_exact='0'),p)
        need((not p['tight'] or U-F(b['bound'])<=F(1e-10)) and p['selected']==(p['tight'] and bool(p['rows'])),'absolute same-direction tightness and selection')
        if p['selected']:
            expected=[0.]*(m+2*n)
            for i,w in zip(p['rows'],p['weights']):expected[i]=w
    else:need(p['tight'] is False and p['selected'] is False and p['upper'] is None,'failed purification cannot qualify')
    need(record['weights']==expected,'actual transformed weights or unchanged fallback')


def audit(root,input_path,actual,record_transform=None,family_check=None):
    result=physical.audit(root,input_path,actual,upper_check=upper,record_transform=record_transform,family_check=family_check)
    with (actual/'raw.cpj').open('rb')as f:records=[r for _,_,r in cpj.records(f)]
    if record_transform:records=[record_transform(r)for r in records]
    if records[0]['record']!='setup':return result
    need(records[0]['live_current_native_purification'] is True,'explicit live transaction')
    parts=physical.streams(records);owners=[]
    for id,(part,clock)in enumerate(parts):
        events=[r for r in part if r['record']=='upper'];providers=[r['provider']for r in events];frame=sum(r['math_ms']for r in part if r['record']=='group');backend=sum(r['total_s']for r in part if r['record']in ('upper','lower'))*1000;cost=sum(p['total_s']for p in providers)*1000
        need(0<=cost<=frame-backend+1e-8 or not clock['complete'],'provider included in complete Frame clock')
        owners.append(dict(owner=id,attempted=sum(p['attempted']for p in providers),selected=sum(p['selected']for p in providers),provider_inclusive_ms=cost,kernel_ms=1000*sum(p['kernel_s']or 0 for p in providers),families=sum(len(r['families_added'])for r in part if r['record']=='group'),family_proofs=sum(p['family']>=0 for r in part if r['record']=='group'for p in r['proofs'])))
    result['live_provider']=dict(attempted=sum(p['attempted']for p in owners),selected=sum(p['selected']for p in owners),per_owner=owners,archived_duals_used_as_runtime_input=False)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();result=audit(a.root,a.input,a.actual)
    with a.output.open('x')as out:json.dump(result,out,indent=2,allow_nan=False);out.write('\n')
    print(json.dumps(result))

"""Exact original-row identities, signed expansion, old full proofs and whole clocks."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_deferred_support_offline'))
import verify_deferred as previous
live=previous.live
physical=live.physical
need=previous.need
same=live.same


def opposite(model,index):
    p=model['problem'];n=p['columns'];m=len(p['b']);total=m+2*n;need(type(index)is int and 0<=index<total,'current original row index')
    def row(i):return list(map(F,p['a'][i*n:(i+1)*n]))if i<m else[F((1 if(i-m)%2==0 else-1)if k==(i-m)//2 else 0)for k in range(n)]
    original=row(index)
    for j in range(max(0,index-3),min(total,index+4)):
        if j!=index and all(a==-b for a,b in zip(original,row(j))):return [j]
    for start in range(max(0,index-3),min(index,m-4)+1):
        indices=list(range(start,start+4));rows=[row(i)for i in indices]
        if all(sorted(a[k]for a in rows)==sorted(-a[k]for a in rows)for k in range(n)):
            out=[i for i in indices if i!=index];need(all(original[k]+sum((row(i)[k]for i in out),F(0))==0 for k in range(n)),'exact original four-row identity');return out
    return []


def family(model,query,source,proof):
    need(all(type(source[key])is int for key in ('id','axis','columns','original_rows','source_group','source_leaf')),'original family metadata types')
    signed=proof['signed_weights'];need(type(signed)is list,'explicit signed proof schema')
    if not signed:need(proof['rows']==source['rows'],'unchanged positive original family');return
    ids=source['rows'];need(len(signed)==len(ids)<=model['problem']['columns']and all(type(x)in (float,int)for x in signed)and min(map(F,signed))<0,'actual finite signed family coefficients');mapped={}
    for i,value in zip(ids,signed):
        weight=F(value)
        if weight==0:continue
        rows=[i]if weight>0 else opposite(model,i);need(rows,'all negative terms have exact current original representation')
        for j in rows:mapped[j]=mapped.get(j,0.)+abs(value)
    need(proof['rows']==sorted(mapped)and same(proof['weights'],[mapped[i]for i in sorted(mapped)]),'all positive contributions retained in actual binary64 order')
    live.demand.certificate(model,query,proof)


def records(raw):
    with raw.open('rb')as f:wire=[r for _,_,r in previous.cpj.records(f)]
    return list(map(previous.expand,wire))


def audit(root,input_path,actual):
    result=live.audit(root,input_path,actual,record_transform=previous.expand,family_check=family);values=records(actual/'raw.cpj')
    if values[0]['record']!='setup':return result
    setup=values[0];need(setup['completed_original_families']is True and setup['deferred_families']is True and setup['weight_encoding']=='sparse_f64_v1','explicit signed original-family transaction');counts=dict(completion_preparations=0,completed_trials=0,completion_rejections=0,signed_proofs=0);signed_per_owner=[]
    for part,clock in physical.streams(values):
        signed_count=0
        for group in (r for r in part if r['record']=='group'):
            for key in ('completion_preparations','completed_trials','completion_rejections'):
                need(type(group[key])is int and group[key]>=0,'actual bounded completion counters');counts[key]+=group[key]
            need(group['completion_rejections']<=group['completed_trials'],'rejected completion is counted')
            for proof in group['proofs']:
                need(type(proof['signed_weights'])is list,'all explicit signed fields')
                if proof['family']<0:need(proof['signed_weights']==[],'direct and unitbox proofs cannot fabricate a family')
                signed_count+=bool(proof['signed_weights'])
        signed_per_owner.append(signed_count);counts['signed_proofs']+=signed_count
    reduction=result.get('complete',False)and result['counts']['upper']<=129 and result['counts']['native']<=30
    result.update(original_row_completion=counts,signed_proofs_per_owner=signed_per_owner,discovery_reduction_gate=reduction,development_pass=result.get('development_pass',False)and reduction,old_stopped_candidates_not_repeated=True)
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('root','input','actual','output'):p.add_argument('--'+key,type=Path,required=True)
    a=p.parse_args();result=audit(a.root,a.input,a.actual)
    with a.output.open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(result))

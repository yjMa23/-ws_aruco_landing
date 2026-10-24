"""Strict sparse weight expansion before unchanged exact original-row/physical proof checks."""
import argparse
import copy
import json
import math
from pathlib import Path
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_purified_transaction_offline'))
import verify_transaction as live
need=live.need;cpj=live.cpj


def weights(value):
    need(type(value)is dict and set(value)=={'encoding','length','indices','values'} and value['encoding']=='sparse_f64_v1','explicit sparse weights encoding')
    n=value['length'];ids=value['indices'];values=value['values'];need(type(n)is int and 0<=n<=2062 and type(ids)is list and type(values)is list and len(ids)==len(values),'bounded sparse shape')
    need(all(type(i)is int and 0<=i<n for i in ids) and all(a<b for a,b in zip(ids,ids[1:])),'strict sparse index order')
    need(all(not(type(v)is float and v==0. and math.copysign(1.,v)>0)for v in values),'positive float zeros must be omitted')
    out=[0.]*n
    for i,v in zip(ids,values):out[i]=v
    return out


def expand(record):
    out=copy.deepcopy(record)
    if out['record']=='upper':out['weights']=weights(out['weights'])
    elif out['record']=='group':
        for name in ('visits','lower_requests'):
            need(type(out[name])is list,'explicit visits array')
            for visit in out[name]:visit['weights']=weights(visit['weights'])
    return out


def audit(root,input_path,actual):
    with (actual/'raw.cpj').open('rb')as f:records=[r for _,_,r in cpj.records(f)]
    if records[0]['record']=='setup':need(records[0]['deferred_families'] is True and records[0]['weight_encoding']=='sparse_f64_v1','explicit deferred sparse source')
    result=live.audit(root,input_path,actual,record_transform=expand);result['deferred_families']=True;result['weight_encoding']='sparse_f64_v1';return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','input','actual','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();result=audit(a.root,a.input,a.actual)
    with a.output.open('x')as out:json.dump(result,out,indent=2,allow_nan=False);out.write('\n')
    print(json.dumps(result))

"""Read-only exact selected-row geometry pool; never executes a factorization or source."""
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import struct
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_equivalent_execution_offline'))
import verify_equivalent as previous
from physical_data import prepared
need=previous.need
INPUT_SHA='407112a9d2a429ed17179c45ce7a34754bb25b77540d235d90e5ab58657ff0ca'
RAW_SHA='a34e3b2a565095ed119c241fd614c7f40e4486778791b1d9ad86cd6a315cd9f6'
REPORT_SHA='9cf7923e323a76b8db6a11b61f6458c2b567a839f611ec1b7f97c2b7c0155fe9'


def frozen(path,digest):
    raw=path.read_bytes();need(hashlib.sha256(raw).hexdigest()==digest,'frozen original identity '+str(path));return raw


def validate(models,families):
    need(type(models)is list and 0<len(models)<=4096,'complete target models');ids=set()
    for model in models:
        p=model['problem'];n=p['columns'];m=len(p['b'])
        need(all(type(model[k])is int for k in ('id','axis','revision'))and model['id']>=0 and model['id']not in ids and 0<=model['axis']<6 and model['revision']>=0,'target identity/version');ids.add(model['id'])
        need(type(n)is int and n in (2,7)and m<=2048 and len(p['a'])==m*n and all(type(x)in(int,float)and math.isfinite(x)for x in p['a']+p['b']),'all original finite P rows')
    first=models[0];n=first['problem']['columns'];m=len(first['problem']['b'])
    need(all((x['axis'],x['problem']['columns'],len(x['problem']['b']))==(first['axis'],n,m)for x in models),'one original current cohort')
    need(type(families)is list,'original family list')
    for index,f in enumerate(families):
        need(all(type(f[k])is int for k in ('id','axis','columns','original_rows','source_group','source_leaf'))and f['id']==index and (f['axis'],f['columns'],f['original_rows'])==(first['axis'],n,m),'family identity/types/current constraint shape')
        rows=f['rows'];need(type(rows)is list and 0<len(rows)<=n and all(type(i)is int and 0<=i<m+2*n for i in rows)and len(set(rows))==len(rows),'all original selected row indices')
        need((f['source_group']==f['source_leaf']==-1)or(0<=f['source_group']<2 and 0<=f['source_leaf']<len(models)),'actual family source identity')


def coefficient(p,row,k):
    n=p['columns'];m=len(p['b']);return float(p['a'][row*n+k])if row<m else((1. if(row-m)%2==0 else-1.)if(row-m)//2==k else 0.)


def key(model,rows):
    p=model['problem'];return struct.pack('<II',p['columns'],len(rows))+b''.join(struct.pack('<d',coefficient(p,i,k))for i in rows for k in range(p['columns']))


def pool(models,families,actual_factors):
    validate(models,families);need(type(actual_factors)is int and 0<=actual_factors<=len(models)*len(families),'actual factor count subset of possible pool')
    classes={};entries=[]
    for f in families:
        for leaf,model in enumerate(models):
            geometry=key(model,f['rows']);classes[geometry]=classes.get(geometry,0)+1;entries.append([f['id'],leaf,model['id'],model['revision'],hashlib.sha256(geometry).hexdigest()])
    geometries={hashlib.sha256(k).hexdigest():dict(key_hex=k.hex(),multiplicity=v)for k,v in classes.items()};need(len(geometries)==len(classes),'no digest collision may merge different matrices')
    N=len(entries);D=len(classes);upper=min(max(0,actual_factors-1),N-D)
    return dict(possible_pairs=N,distinct_matrices=D,possible_redundancy=N-D,actual_factorizations=actual_factors,actual_reusable_upper=upper,actual_reusable_upper_fraction=upper/actual_factors if actual_factors else 0.,multiplicity_histogram=dict(sorted(Counter(classes.values()).items())),entries=entries,geometries=geometries)


def owners(data,records):
    parts=previous.previous.physical.streams(records);need(len(parts)==12,'all twelve original owners');out=[]
    for owner,(part,clock)in enumerate(parts):
        axis=owner//2;need(clock['axis']==axis and clock['sign']==owner%2*2-1 and clock['complete']is True,'all complete ordered owners');groups=[x for x in part if x['record']=='group'];need([g['id']for g in groups]==[0,1],'both original endpoint groups')
        need(all(type(g['factorizations'])is int and g['factorizations']>=0 for g in groups),'actual complete factor counters');families=[f for g in groups for f in g['families_added']];F=sum(g['factorizations']for g in groups);out.append((data['axes'][axis]['models'],families,F))
    return out


def gates(pools):
    need(len(pools)==12,'all twelve pool bounds');F=sum(p['actual_factorizations']for p in pools);U=sum(p['actual_reusable_upper']for p in pools)
    need(F>0,'actual factor workload');heavy=[4,5,8,9,10,11];each=all(pools[i]['actual_reusable_upper']*2>=pools[i]['actual_factorizations']for i in heavy)
    return dict(total_actual_factors=F,total_reusable_upper=U,total_reusable_upper_fraction=U/F,heavy_owners=heavy,heavy_owner_necessary_gate=each,necessary_gate=U*5>=F*3 and each,actual_cache_hits=None,actual_saved_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


def audit(root,input_path,raw_path,report_path):
    start=time.perf_counter_ns();data=json.loads(frozen(input_path,INPUT_SHA));frozen(raw_path,RAW_SHA);report=json.loads(frozen(report_path,REPORT_SHA));need(data==prepared(root),'independent current full275 physical/spec/reference binding')
    need(all(report[k]is True for k in ('complete','pass_math','continuous_math_gate','improvement_gate','discovery_reduction_gate'))and all(report[k]is False for k in ('development_pass','cost_gate','source_gate_pass','adoptable','full_offline_goal_pass')),'original complete valid but stopped transaction')
    bound=time.perf_counter_ns();records=previous.previous.records(raw_path);work=owners(data,records);pools=[pool(*x)for x in work];result=gates(pools)
    need(result['total_actual_factors']==7530,'all original actual factors');need(sum(len(x['models'])for x in data['axes'])==275,'all275 original models');result.update(owners=pools,original_input_sha256=INPUT_SHA,original_raw_sha256=RAW_SHA,original_math_report_sha256=REPORT_SHA,all_possible_pool_is_not_actual_work=True,no_factor_or_LP_or_source_calls=True,binding_ms=(bound-start)/1e6,whole_audit_before_encoding_ms=(time.perf_counter_ns()-start)/1e6)
    return result


if __name__=='__main__':
    raise SystemExit('STOP: all7530 owner-local selected-row matrices are distinct; zero exact reuse upper, do not implement or tune this cache')

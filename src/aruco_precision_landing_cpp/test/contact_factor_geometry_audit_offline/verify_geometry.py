"""Independent column-major float.hex classes and exact original row payloads."""
from array import array
from collections import Counter
import hashlib
import json
import math
from pathlib import Path
import sys
import audit as source
need=source.need


def verify_pool(models,families,F,result):
    source.validate(models,families);need(type(F)is int and 0<=F<=len(models)*len(families),'actual factor subset size');n=models[0]['problem']['columns'];keys={};digest_to_key={};key_to_digest={};expected_entries=[]
    need(type(result['entries'])is list and all(type(e)is list and len(e)==5 and all(type(x)is int for x in e[:4])and type(e[4])is str for e in result['entries']),'explicit original pair identity types')
    for leaf in reversed(range(len(models))):
        model=models[leaf];p=model['problem'];m=len(p['b'])
        for family in reversed(families):
            rows=family['rows'];columns=[]
            for k in range(n):
                column=[]
                for row in rows:
                    value=float(p['a'][row*n+k])if row<m else float(((-1 if(row-m)%2 else 1)if(row-m)//2==k else 0));column.append(value)
                columns.append(column)
            identity=(n,len(rows),tuple(tuple(x.hex()for x in column)for column in columns));keys[identity]=keys.get(identity,0)+1
            payload=array('d',(columns[k][j]for j in range(len(rows))for k in range(n)))
            if sys.byteorder!='little':payload.byteswap()
            wire=n.to_bytes(4,'little')+len(rows).to_bytes(4,'little')+payload.tobytes();digest=hashlib.sha256(wire).hexdigest();geometry=result['geometries'][digest]
            need(geometry['key_hex']==wire.hex(),'all exact original matrix bytes, including negative zero');need(digest not in digest_to_key or digest_to_key[digest]==identity,'distinct geometry may not collide');need(identity not in key_to_digest or key_to_digest[identity]==digest,'one exact class cannot be split')
            digest_to_key[digest]=identity;key_to_digest[identity]=digest;expected_entries.append([family['id'],leaf,model['id'],model['revision'],digest])
    need(sorted(expected_entries)==sorted(result['entries']),'complete original possible pairs/current versions');need(len(result['geometries'])==len(keys),'no fabricated/missing geometry classes')
    for digest,identity in digest_to_key.items():need(type(result['geometries'][digest]['multiplicity'])is int and result['geometries'][digest]['multiplicity']==keys[identity],'all exact class multiplicities')
    N=len(expected_entries);D=len(keys);bound=min(max(F-1,0),N-D)
    expected=dict(possible_pairs=N,distinct_matrices=D,possible_redundancy=N-D,actual_factorizations=F,actual_reusable_upper=bound,actual_reusable_upper_fraction=bound/F if F else 0.,multiplicity_histogram={str(k):v for k,v in sorted(Counter(keys.values()).items())})
    for k,v in expected.items():need(type(result[k])is type(v)and result[k]==v,'pool count/upper/histogram '+k)
    need(all(type(x)is int for x in result['multiplicity_histogram'].values()),'histogram counts cannot be bool')
    return expected


def verify(data,records,result):
    for k,v in [('original_input_sha256',source.INPUT_SHA),('original_raw_sha256',source.RAW_SHA),('original_math_report_sha256',source.REPORT_SHA)]:need(result[k]==v,'same frozen audit source '+k)
    work=source.owners(data,records);pools=[verify_pool(*args,entry)for args,entry in zip(work,result['owners'])];need(len(result['owners'])==12,'no dropped slow/low-reuse owner')
    F=sum(x['actual_factorizations']for x in pools);bound=sum(x['actual_reusable_upper']for x in pools);heavy=all(pools[i]['actual_reusable_upper']*2>=pools[i]['actual_factorizations']for i in (4,5,8,9,10,11));gate=bound*5>=F*3 and heavy
    expected=dict(total_actual_factors=F,total_reusable_upper=bound,total_reusable_upper_fraction=bound/F,heavy_owners=[4,5,8,9,10,11],heavy_owner_necessary_gate=heavy,necessary_gate=gate,actual_cache_hits=None,actual_saved_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    for k,v in expected.items():need(type(result[k])is type(v)and result[k]==v,'whole necessary bound '+k)
    need(result['all_possible_pool_is_not_actual_work']is True and result['no_factor_or_LP_or_source_calls']is True,'static audit only')
    for k in ('binding_ms','whole_audit_before_encoding_ms'):need(type(result[k])in(int,float)and math.isfinite(result[k])and result[k]>=0,'full static clock '+k)
    need(result['whole_audit_before_encoding_ms']>=result['binding_ms'],'whole static audit includes original binding')
    return dict(pass_geometry=True,necessary_gate=gate,total_actual_factors=F,total_reusable_upper=bound,per_owner=pools,actual_cache_hits=None,actual_saved_ms=None,static_only=True,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


def clocks(result,launcher):
    need(type(launcher['exit'])is int and launcher['exit']==0,'static process complete exit')
    for key in ('launcher_total_ms','encoding_fsync_ms'):need(type(launcher[key])in(int,float)and math.isfinite(launcher[key])and launcher[key]>=0,'complete static parent clock')
    need(launcher['launcher_total_ms']>=result['whole_audit_before_encoding_ms']+launcher['encoding_fsync_ms'],'parent includes import/bind/audit/encoding/fsync/exit')


if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser()
    for k in ('input','raw','report','audit','launcher','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();data=json.loads(source.frozen(a.input,source.INPUT_SHA));source.frozen(a.raw,source.RAW_SHA);source.frozen(a.report,source.REPORT_SHA);record=json.loads(a.audit.read_text());result=verify(data,source.previous.previous.records(a.raw),record)
    clocks(record,json.loads(a.launcher.read_text()))
    with a.output.open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(result))

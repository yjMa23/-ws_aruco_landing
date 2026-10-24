"""Exact typed non-clock identity; full independent original-P audit remains mandatory."""
import argparse
import hashlib
import json
from pathlib import Path
import struct
import sys
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_completed_family_offline'))
import verify_completed as previous
need=previous.need
REFERENCE_SHA256='9526e49d91e5b48951f85c5c5f9d5429838a62c38efbbfdab03aabab5a0c6c3c'
ROOT_CLOCKS={'owner_begin':{'begin_ms'},'owner_clock':{'begin_ms','finish_ms'},'summary':{'joined_ms'},'group':{'math_ms'},'upper':{'total_s'},'lower':{'total_s'}}
NESTED_CLOCKS={('upper',('provider',)):{'kernel_s','total_s'},('upper',('raw',)):{'certify_s','check_s','retighten_s','total_s'},('upper',('raw','fallback')):{'total_s'},('upper',('raw','backend')):{'certify_s','prepare_s','solve_s','total_s'},('lower',('phase',)):{'certify_s','prepare_s','solve_s','total_s'}}
NESTED_CLOCKS[('comparison',('baseline',))]={'whole_s'}


def canonical(value,record,path=()):
    if type(value)is dict:
        omit=ROOT_CLOCKS.get(record,set())if not path else NESTED_CLOCKS.get((record,path),set())
        return ('dict',tuple((key,canonical(v,record,path+(key,)))for key,v in sorted(value.items())if key not in omit))
    if type(value)is list:return ('list',tuple(canonical(v,record,path+('[]',))for v in value))
    if type(value)is float:return ('binary64',struct.pack('>d',value).hex())
    return (type(value).__name__,value)


def compare(reference,candidate):
    need(len(reference)==len(candidate)>0,'all original records retained')
    original=[]
    for k,(a,b)in enumerate(zip(reference,candidate)):
        need(a['record']==b['record'],'original record order '+str(k));ca=canonical(a,a['record']);need(ca==canonical(b,b['record']),'typed non-clock bit identity record '+str(k));original.append(ca)
    digest=hashlib.sha256(repr(original).encode()).hexdigest()
    return dict(pass_bit_identity=True,records=len(reference),non_clock_typed_binary64_sha256=digest,only_explicit_original_elapsed_fields_excluded=True,all_math_counters_status_and_sources_identical=True)


def audit(root,input_path,actual,reference):
    reference_sha=hashlib.sha256(reference.read_bytes()).hexdigest();need(reference_sha==REFERENCE_SHA256,'frozen c5e6a33 actual reference; cannot compare candidate with itself')
    result=previous.audit(root,input_path,actual)
    identity=compare(previous.records(reference),previous.records(actual/'raw.cpj'))
    result.update(execution_equivalence=identity,reference_raw_sha256=reference_sha,candidate_raw_sha256=hashlib.sha256((actual/'raw.cpj').read_bytes()).hexdigest())
    return result


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('root','input','actual','reference','output'):p.add_argument('--'+key,type=Path,required=True)
    a=p.parse_args();result=audit(a.root,a.input,a.actual,a.reference)
    with a.output.open('x')as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps(result))

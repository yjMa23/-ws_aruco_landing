"""Original bounded CBOR subset, with one explicit unused-zero-query diagnostic extension."""
import math
import struct


def need(ok,why):
    if not ok:raise ValueError(why)


def decode(body):
    offset=0;nans=0
    def take(n):
        nonlocal offset
        need(n>=0 and offset+n<=len(body),'TRUNCATED_CBOR');out=body[offset:offset+n];offset+=n;return out
    def value(depth=0,path=()):
        nonlocal nans
        need(depth<=64,'CBOR_DEPTH');head=take(1)[0];major=head>>5;small=head&31
        if major==7:
            if small in(20,21):return small==21
            if small==22:return None
            need(small in(25,26,27),'CBOR_SIMPLE_TYPE')
            size,kind={25:(2,'>e'),26:(4,'>f'),27:(8,'>d')}[small];out=struct.unpack(kind,take(size))[0]
            if not math.isfinite(out):
                need(math.isnan(out) and path==('value','supports','[]','fallback','max_violation'),'CBOR_NONFINITE')
                nans+=1;return None
            return out
        need(major in(0,1,3,4,5),'CBOR_MAJOR_TYPE')
        if small<24:n=small
        else:
            need(small in(24,25,26,27),'CBOR_INDEFINITE');n=int.from_bytes(take(1<<(small-24)),'big')
        if major==0:return n
        if major==1:return -1-n
        need(n<=len(body),'CBOR_RESOURCE')
        if major==3:return take(n).decode('utf-8')
        if major==4:return [value(depth+1,(*path,'[]'))for _ in range(n)]
        out={}
        for _ in range(n):
            key=value(depth+1,path);need(type(key)is str and key not in out,'CBOR_MAP_KEY');out[key]=value(depth+1,(*path,key))
        return out
    out=value();need(offset==len(body),'CBOR_TRAILING_BYTES')
    if nans:
        need(out.get('record')=='prefix_event' and out['value'].get('record')=='current_query_proof','UNUSED_NAN_RECORD')
        zero=[r for r in out['value']['supports'] if r.get('fallback',{}).get('max_violation',0) is None]
        need(len(zero)==nans and all(r['derivative']==2 and r['tau']==0 and not r['backend_attempted'] and all(type(v) in (int,float) and v==0 for v in r['q']) for r in zero),'UNUSED_ZERO_QUERY_NAN_ONLY')
    return out

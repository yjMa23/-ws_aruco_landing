"""Bounded independent definite-CBOR frame decoder; exact native float values."""
import math
import struct


def need(ok,why):
    if not ok:raise ValueError(why)


def decode(body):
    offset=0
    def take(n):
        nonlocal offset
        need(n>=0 and offset+n<=len(body),'TRUNCATED_CBOR');out=body[offset:offset+n];offset+=n;return out
    def value(depth=0):
        need(depth<=64,'CBOR_DEPTH');head=take(1)[0];major=head>>5;small=head&31
        if major==7:
            if small in(20,21):return small==21
            if small==22:return None
            need(small in(25,26,27),'CBOR_SIMPLE_TYPE')
            size,kind={25:(2,'>e'),26:(4,'>f'),27:(8,'>d')}[small];out=struct.unpack(kind,take(size))[0]
            need(math.isfinite(out),'CBOR_NONFINITE');return out
        need(major in(0,1,3,4,5),'CBOR_MAJOR_TYPE')
        if small<24:n=small
        else:
            need(small in(24,25,26,27),'CBOR_INDEFINITE');n=int.from_bytes(take(1<<(small-24)),'big')
        if major==0:return n
        if major==1:return -1-n
        need(n<=len(body),'CBOR_RESOURCE')
        if major==3:return take(n).decode('utf-8')
        if major==4:return [value(depth+1)for _ in range(n)]
        out={}
        for _ in range(n):
            key=value(depth+1);need(type(key)is str and key not in out,'CBOR_MAP_KEY');out[key]=value(depth+1)
        return out
    out=value();need(offset==len(body),'CBOR_TRAILING_BYTES');return out


def frames(raw):
    offset=0;out=[]
    while offset<len(raw):
        need(offset+8<=len(raw),'TRUNCATED_PREFIX');size=int.from_bytes(raw[offset:offset+8],'little');offset+=8
        need(0<size<=16*1024*1024,'FRAME_RESOURCE');need(offset+size<=len(raw),'TRUNCATED_FRAME')
        out.append(decode(raw[offset:offset+size]));offset+=size
    need(out,'EMPTY_STREAM');return out

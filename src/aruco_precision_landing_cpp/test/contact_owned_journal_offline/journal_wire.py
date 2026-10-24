"""Bounded CPJ capture and independent, stateless, exact cap-run restoration."""
import importlib.util
import math
from pathlib import Path

s=importlib.util.spec_from_file_location('owner_cpj_standard_library',Path(__file__).resolve().parent.parent/'contact_prediction_journal_offline/independent_journal.py')
cpj=importlib.util.module_from_spec(s);s.loader.exec_module(cpj)
CONTROL={'owner_boot','owner_frame','owner_query_done','initialization_step','worker_summary','worker_exception'}


def need(ok,why):
    if not ok:raise ValueError(why)


def unpack(value):
    need(type(value) is dict and type(value.get('record')) is str,'record object')
    kind=value['record']
    if kind=='frame':
        need(set(value)=={'record','value'} and type(value['value']) is dict and value['value'].get('record') in CONTROL,'control wrapper')
        cpj.shape(value['value'])
        return value['value']
    if kind!='owner_caps_rle':return value
    need(set(value)=={'record','value','length','runs'},'RLE wrapper')
    n=value['length'];runs=value['runs']
    need(type(n) is int and 0<=n<=2048 and type(runs) is list and len(runs)<=n,'RLE dimensions')
    original=value['value']
    need(type(original) is dict and original.get('record')=='event' and type(original.get('value')) is dict,'RLE original')
    event=original['value'];need(type(event.get('record')) is str and 'row_caps' not in event,'RLE duplicate or missing record')
    caps=[]
    for pair in runs:
        need(type(pair) is list and len(pair)==2,'RLE pair');count,cap=pair
        need(type(count) is int and 0<count<=n-len(caps),'RLE count')
        need(type(cap) in (int,float) and math.isfinite(cap) and cap>=0,'finite nonnegative cap')
        caps.extend([cap]*count)
    need(len(caps)==n,'RLE full coverage');event['row_caps']=caps
    original['value']=dict(sorted(event.items()))
    return original


def packets(stream):
    """Yield raw fragments before rejecting them, preserving every bad-prefix byte."""
    magic=stream.read(8)
    yield magic,None
    need(magic==cpj.MAGIC,'CPJ magic')
    while True:
        header=stream.read(5)
        if not header:return
        yield header,None
        need(len(header)==5,'truncated header')
        tag,size=header[0],int.from_bytes(header[1:],'little')
        need(tag in (0,1) and 1<=size<=cpj.MAX_PAYLOAD,'invalid tag or length')
        payload=stream.read(size)
        if len(payload)!=size:
            yield payload,None
            raise ValueError('truncated payload')
        yield payload,payload if tag==1 else None


def control(payload):
    return unpack(cpj.payload_value(1,payload))


def records(stream):
    for tag,payload,value in cpj.records(stream):
        yield unpack(value)

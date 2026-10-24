"""Read-only full original-stream conversion; no Axis, LP, sample or source run."""
import argparse
import hashlib
import json
import lzma
import os
from pathlib import Path
import subprocess
import threading
import time
import journal_wire as wire


def info(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return dict(bytes=path.stat().st_size,sha256=h.hexdigest())


def convert(binary,mode,source,target):
    start=time.monotonic_ns();errors=[]
    with lzma.open(source,'rb') as src, lzma.open(target,'xb',preset=1) as dst, target.with_suffix('.stderr').open('xb') as err:
        child=subprocess.Popen([str(binary),mode],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,bufsize=1<<20)
        def drain():
            try:
                for chunk in iter(lambda:child.stdout.read(1<<20),b''):dst.write(chunk)
            except Exception as e:errors.append(repr(e))
        thread=threading.Thread(target=drain);thread.start()
        try:
            for chunk in iter(lambda:src.read(1<<20),b''):child.stdin.write(chunk)
            child.stdin.close()
        finally:
            code=child.wait(timeout=120);thread.join(timeout=120)
        err.flush();os.fsync(err.fileno())
    with target.open('rb') as f:os.fsync(f.fileno())
    assert code==0 and not errors and not thread.is_alive(),(code,errors)
    return dict(operation=mode,exit_code=code,elapsed_ns=time.monotonic_ns()-start,output=info(target))


def compare(original,encoded,decoded):
    counts={};total=0;bytes193=0
    with lzma.open(original,'rb') as src,lzma.open(encoded,'rb') as binary,lzma.open(decoded,'rb') as native:
        for tag,payload,value in wire.cpj.records(binary):
            restored=wire.unpack(value);old=src.readline();canonical=native.readline()
            assert old and canonical==old,('native complete literal identity',total)
            wire.cpj.exact(restored,wire.cpj.load_json(old));total+=1
            kind=restored['record'];counts[kind]=counts.get(kind,0)+1
            if ((kind=='event' and restored['value'].get('frame_id')==193 and restored['value']['record'] in ('cap_event','rhs_event'))
                or (kind=='owner_frame' and restored['id']==193)):
                bytes193+=len(payload)+5
        assert not src.read(1) and not native.read(1),'full exact record coverage'
    return dict(records=total,counts=counts,frame193_wire_bytes=bytes193,exact_all_values_types_float_bits=True,exact_native_json_bytes=True)


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('input','binary','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);report=dict(no_source_or_LP=True,inputs={},streams={})
    for original in sorted(a.input.glob('axis*.xz')):
        name=original.stem;encoded=a.output/(name+'.cpj.xz');decoded=a.output/(name+'.decoded.xz')
        report['inputs'][original.name]=info(original)
        operations=[convert(a.binary,'--encode',original,encoded),convert(a.binary,'--decode',encoded,decoded)]
        report['streams'][original.name]=dict(operations=operations,**compare(original,encoded,decoded))
        (a.output/'progress.json').write_text(json.dumps(report,indent=2)+'\n')
    assert len(report['streams'])==12
    report['frame193_wire_bytes']=sum(x['frame193_wire_bytes'] for x in report['streams'].values())
    report['pass_representation_gate']=report['frame193_wire_bytes']<=3*1024*1024
    report.update(source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    (a.output/'report.json').write_text(json.dumps(report,indent=2)+'\n')
    print(json.dumps({k:v for k,v in report.items() if k not in ('inputs','streams')}))

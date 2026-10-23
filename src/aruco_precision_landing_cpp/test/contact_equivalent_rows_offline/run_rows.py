"""Retain one fixed structural probe, including failures and complete outer IO."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time


def sha(path):
    digest=hashlib.sha256()
    with path.open('rb')as source:
        for block in iter(lambda:source.read(1048576),b''):digest.update(block)
    return digest.hexdigest()


def save(path,value):
    with path.open('x')as output:
        json.dump(value,output,indent=2,allow_nan=False);output.write('\n')
        output.flush();os.fsync(output.fileno())


def run(binary,inputs,identity,destination,timeout):
    if not 0<timeout<=3600:raise ValueError('invalid timeout')
    started=time.monotonic();destination.mkdir()
    argv=[str(binary),'--battery',str(identity)]
    command=dict(argv=argv,input=str(inputs),identity=str(identity),binary=str(binary),
        timeout_s=timeout,cwd=str(Path.cwd()),
        environment={k:os.environ.get(k)for k in('PATH','LD_LIBRARY_PATH','OMP_NUM_THREADS','OPENBLAS_NUM_THREADS')})
    timed_out,failure,child=False,None,None
    handles=[];outputs=[];command_written=False
    try:
        for name,path in(('input',inputs),('identity',identity),('binary',binary)):
            command[name+'_sha256']=sha(path)
        save(destination/'command.json',command);command_written=True
        source=inputs.open('rb');handles.append(source)
        output=(destination/'raw.jsonl').open('xb');handles.append(output);outputs.append(output)
        error=(destination/'stderr.txt').open('xb');handles.append(error);outputs.append(error)
        child=subprocess.Popen(argv,stdin=source,stdout=output,stderr=error)
        child.wait(timeout=timeout)
    except BaseException as caught:
        timed_out=isinstance(caught,subprocess.TimeoutExpired);failure=repr(caught)
    finally:
        if child is not None and child.poll()is None:
            child.kill();child.wait()
        for stored in outputs:
            try:stored.flush();os.fsync(stored.fileno())
            except OSError as caught:failure=(failure+'; 'if failure else '')+repr(caught)
        for stored in reversed(handles):
            try:stored.close()
            except OSError as caught:failure=(failure+'; 'if failure else '')+repr(caught)
        if not command_written:save(destination/'command.json',command)
    outer_s=time.monotonic()-started
    receipt=dict(exit_code=child.returncode if child is not None else None,timed_out=timed_out,failure=failure,outer_s=outer_s,
        raw_sha256=sha(destination/'raw.jsonl')if(destination/'raw.jsonl').exists()else None,
        stderr_sha256=sha(destination/'stderr.txt')if(destination/'stderr.txt').exists()else None,
        H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False,
        timing='Input/identity/executable SHA read, startup/parse/all attempts/output/flush, parent wait/close/fsync and child exit included; receipt and post-run hashes excluded. No polling deduction.')
    save(destination/'exit.json',receipt);print(json.dumps(receipt),flush=True)
    return 1 if failure else child.returncode


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    for name in('binary','inputs','identity','destination'):parser.add_argument('--'+name,type=Path,required=True)
    parser.add_argument('--timeout',type=float,required=True)
    args=parser.parse_args()
    raise SystemExit(run(args.binary.resolve(),args.inputs.resolve(),args.identity.resolve(),args.destination.resolve(),args.timeout))

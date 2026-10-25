"""One fixed cold paired primitive; every launch, failure, output and fsync retained."""
import time
START=time.perf_counter_ns()
import argparse
import json
import os
from pathlib import Path
import resource
import subprocess


def save(path,value):
    with path.open('x')as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())


def limits():resource.setrlimit(resource.RLIMIT_CPU,(1,1))


def execute(binary,input_path,output,mode):
    output.mkdir(parents=True,exist_ok=False);start=time.perf_counter_ns()
    with(output/'raw.cpj').open('xb')as stdout,(output/'native.stderr').open('xb')as stderr:
        try:
            p=subprocess.run([str(binary),str(input_path),str(mode)],stdout=stdout,stderr=stderr,timeout=3.,preexec_fn=limits,env={**os.environ,'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1'})
            code=p.returncode;failure=None
        except subprocess.TimeoutExpired:code=None;failure='original parent3s watchdog'
        stdout.flush();stderr.flush();os.fsync(stdout.fileno());os.fsync(stderr.fileno())
    save(output/'runner.json',dict(mode=mode,exit=code,failure=failure,parent_through_fsync_ms=(time.perf_counter_ns()-start)/1e6,source_gate_pass=False,full_offline_goal_pass=False))

if __name__=='__main__':
    raise SystemExit('STOP: fixed feasible-basis primitive failed quality and complete cost; retain CPU-killed baseline prefix, do not tune warm/slot/order/budget/precision/threads or rerun')

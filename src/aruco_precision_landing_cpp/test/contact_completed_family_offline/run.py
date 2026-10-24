"""One finite closed-cell trial, all output/exit/import costs retained; no full source."""
import os
from pathlib import Path
import subprocess
import time
import json

def dump(path,value):
    with path.open('x') as f:json.dump(value,f,separators=(',',':'),allow_nan=False);f.write('\n')


def execute(binary,input_path,out):
    out.mkdir(parents=True,exist_ok=False);start=time.perf_counter_ns()
    with (out/'raw.cpj').open('xb') as stdout,(out/'native.stderr').open('xb') as stderr:
        try:
            p=subprocess.run([str(binary),str(input_path)],stdout=stdout,stderr=stderr,timeout=3.,env={**os.environ,'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1'})
            code=p.returncode;failure=None
        except subprocess.TimeoutExpired:code=None;failure='parent watchdog'
        stdout.flush();stderr.flush();os.fsync(stdout.fileno());os.fsync(stderr.fileno())
    dump(out/'runner.json',dict(exit=code,failure=failure,subprocess_through_fsync_ms=(time.perf_counter_ns()-start)/1e6,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False))


if __name__=='__main__':
    raise SystemExit('STOP: fixed completed-original-family execution passed math/reduction but failed full core25ms; preserve evidence, do not tune or rerun')

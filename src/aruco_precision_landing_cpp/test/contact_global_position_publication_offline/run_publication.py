"""Single frozen fixed193 execution, CPU1s/wall3s; retain all output and timeout prefixes."""
import hashlib
import json
import os
from pathlib import Path
import resource
import subprocess
import time
INPUT_SHA='407112a9d2a429ed17179c45ce7a34754bb25b77540d235d90e5ab58657ff0ca'
OWNER_SHA='7f68ab1563bc4e0839de3ee885fec7dee27f4583b2ebcb128c81b04adc127021'


def dump(path,value):
    with path.open('x') as f:
        json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())


def verify_file(record):
    path=Path(record['path']);raw=path.read_bytes()
    if len(raw)!=record['bytes'] or hashlib.sha256(raw).hexdigest()!=record['sha256']:
        raise ValueError('FROZEN_FILE_CHANGED '+str(path))
    return path


def limits():
    resource.setrlimit(resource.RLIMIT_CPU,(1,1))


def execute(frozen,out):
    start=time.perf_counter_ns();out.mkdir(parents=True,exist_ok=False);(out/'owners').mkdir();executed=False;code=None;failure=None
    try:
        manifest=json.loads(frozen.read_bytes())
        if Path(manifest['output_path']).resolve()!=out.resolve():raise ValueError('FROZEN_SINGLE_OUTPUT_PATH')
        if manifest['input']['sha256']!=INPUT_SHA or manifest['mapping']['sha256']!=OWNER_SHA or manifest['cpu_seconds']!=1 or manifest['wall_seconds']!=3 or manifest['fixed_transaction_not_previously_run'] is not True:
            raise ValueError('FIXED_ORIGINAL_TRANSACTION_CONTRACT')
        source=verify_file(manifest['input']);mapping=verify_file(manifest['mapping']);binary=verify_file(manifest['binary'])
        if not os.access(binary,os.X_OK):raise ValueError('FROZEN_EXECUTABLE_PERMISSION')
        for library in manifest['libraries']:verify_file(library)
        env={**os.environ,'LD_LIBRARY_PATH':manifest['ld_library_path'],'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1'}
        with (out/'raw.cpj').open('xb') as stdout,(out/'native.stderr').open('xb') as stderr:
            try:
                executed=True;p=subprocess.run([str(binary),str(source),str(mapping),str(out/'owners')],stdout=stdout,stderr=stderr,timeout=3.,preexec_fn=limits,env=env);code=p.returncode
            except subprocess.TimeoutExpired:failure='PARENT_WALL_WATCHDOG_3S'
            stdout.flush();stderr.flush();os.fsync(stdout.fileno());os.fsync(stderr.fileno())
        for path in (out/'owners').glob('*.cpj'):
            with path.open('rb') as f:os.fsync(f.fileno())
    except Exception as error:
        failure=type(error).__name__+': '+str(error)
    elapsed=time.perf_counter_ns()-start
    dump(out/'runner.json',dict(exit=code,failure=failure,subprocess_executed=executed,subprocess_through_fsync_ns=elapsed,subprocess_through_fsync_ms=elapsed/1e6,all_owner_prefixes_retained=True,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False))


if __name__=='__main__':
    raise SystemExit('STOP: fixed193 completed the 160ms mathematical window but failed complete core and owner cost gates; preserve evidence, do not tune or rerun')

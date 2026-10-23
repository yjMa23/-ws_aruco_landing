"""One-shot frozen affine-step diagnostic, never executes an LP iteration."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from verify_newton import TRACE_SHA


def digest(path):
    data=path.read_bytes();return dict(bytes=len(data),sha256=hashlib.sha256(data).hexdigest())


def save(path,value):
    with path.open('x')as f:json.dump(value,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())


def main():
    p=argparse.ArgumentParser()
    for k in('binary','trace','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();binary=a.binary.resolve();trace_path=a.trace.resolve();output=a.output.resolve()
    trace=trace_path.read_bytes();assert hashlib.sha256(trace).hexdigest()==TRACE_SHA,'FROZEN_TRACE'
    assert len(trace.splitlines())==1;record=json.loads(trace)
    request=dict(record='recorded_affine_input',trace_sha256=TRACE_SHA,**{k:record[k]for k in('G','s','w','rp','rd')})
    assert record['lane']==10 and record['iteration']==27 and record['G']['rows']==350 and record['G']['columns']==2
    output.mkdir(parents=True,exist_ok=False)
    literal=json.dumps(request,separators=(',',':'),allow_nan=False)+'\n'
    with (output/'input.jsonl').open('x')as f:f.write(literal);f.flush();os.fsync(f.fileno())
    module=Path(__file__).resolve().parent
    protected={p.resolve()for p in module.rglob('*')if p.is_file()and '__pycache__'not in p.parts}
    repo=module.parents[3]
    protected.update(repo/path for path in('docs/reference/CONTACT_SQUARE_ROOT_JOINT_SUPPORT.md',
        'docs/guides/CONTACT_SQUARE_ROOT_JOINT_SUPPORT_BUILD.md','docs/guides/CONTACT_SQUARE_ROOT_JOINT_SUPPORT_IMPLEMENTATION.md'))
    protected.update((binary,trace_path,output/'input.jsonl',module.parent/'contact_native_support_offline/native_support.hpp',module.parent/'contact_joint_strip_offline/interval.hpp'))
    # 编译器记录的实际头与动态加载闭包一同冻结，不能只绑定当前cpp。
    for dep in (binary.parent/'CMakeFiles').rglob('*.o.d'):
        words=dep.read_text().replace('\\\n',' ').split()
        protected.update(Path(x).resolve()for x in words[1:]if Path(x).is_file())
    link=subprocess.run(['ldd',str(binary)],capture_output=True,check=True,text=True).stdout
    protected.update(Path(x).resolve()for x in re.findall(r'(/[^\s()]+)',link)if Path(x).is_file())
    before={str(path):digest(path)for path in sorted(protected)}
    save(output/'before.json',dict(operation='one_affine_linear_step_no_LP',files=before,ldd=link,
        threshold=1e-12,step_deadline_s=1,source_gate_pass=False,full_offline_goal_pass=False))
    start=time.perf_counter_ns()
    with (output/'input.jsonl').open('rb')as inp,(output/'stdout.jsonl').open('xb')as out,(output/'stderr.log').open('xb')as err:
        result=subprocess.run([str(binary),'--recorded-affine'],stdin=inp,stdout=out,stderr=err,timeout=5)
        out.flush();os.fsync(out.fileno());err.flush();os.fsync(err.fileno())
    elapsed=time.perf_counter_ns()-start
    unchanged=all(digest(Path(path))==value for path,value in before.items())
    save(output/'execution.json',dict(exit_code=result.returncode,parent_outer_ns=elapsed,protected_unchanged=unchanged,
        output_files={name:digest(output/name)for name in('stdout.jsonl','stderr.log')},LP_iterations=0,linear_steps=1,
        source_gate_pass=False,full_offline_goal_pass=False))
    assert unchanged,'PROTECTED_CHANGED'
    if result.returncode:return result.returncode
    return subprocess.run([sys.executable,str(module/'verify_newton.py'),'--input',str(output/'input.jsonl'),
        '--output',str(output/'stdout.jsonl'),'--trace',str(trace_path),'--report',str(output/'independent_report.json')],check=False).returncode


if __name__=='__main__':raise SystemExit(main())

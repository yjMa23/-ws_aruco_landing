"""One frozen original screen; captures full sources/ELF before the sole call."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
from verify_joint import INPUT_SHA,LOWER_SHA,v


def info(p):
    raw=p.read_bytes();return dict(bytes=len(raw),sha256=hashlib.sha256(raw).hexdigest())


def save(p,r):
    with p.open('x')as f:json.dump(r,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())


def preflight(inputs,lowers):
    v.need(hashlib.sha256(inputs).hexdigest()==INPUT_SHA and hashlib.sha256(lowers).hexdigest()==LOWER_SHA,'ORIGINAL_INPUTS')
    cases=[json.loads(x)for x in inputs.splitlines()];bank=json.loads(lowers);seen=set()
    for w in bank['witnesses']:
        key=(w['case_id'],w['query_id']);v.need(key not in seen,'DUPLICATE_L');seen.add(key);case=cases[key[0]];q=case['queries'][key[1]]['q']
        rows,bounds=v.problem(case);point=list(map(F,w['point_exact']));v.strict_point_exact(rows,bounds,point)
        v.need(w['q']==q and w['matrix_sha256']==case['matrix_sha256']and sum((F(x)*y for x,y in zip(q,point)),F(0))==F(w['lower_exact']),'ORIGINAL_L')
    v.need(seen=={(i,k)for i in range(6)for k in range(20)},'ALL_120_L')
    return dict(fixed_L_full_P_checked=120,new_evaluation_LP_calls=0)


def main():
    p=argparse.ArgumentParser()
    for key in('binary','inputs','lowers','evidence','output'):p.add_argument('--'+key,type=Path,required=True)
    a=p.parse_args();binary=a.binary.resolve();inputs=a.inputs.resolve();lowers=a.lowers.resolve();evidence=a.evidence.resolve();output=a.output.resolve()
    flight=preflight(inputs.read_bytes(),lowers.read_bytes());module=Path(__file__).resolve().parent;repo=module.parents[3]
    for folder in(evidence,evidence/'isolated'):
        v.need(json.loads((folder/'synthetic_counted_report.json').read_bytes())['pass_synthetic_math']is True,'SYNTHETIC_GATE')
        v.need('100% tests passed'in(folder/'ctest_counted.log').read_text(),'CPP_GATE')
        log=(folder/'python_counted.log').read_text();v.need('Ran 17 tests'in log and log.rstrip().endswith('OK'),'PYTHON_GATE_NO_SKIPS')
    output.mkdir(parents=True,exist_ok=False);save(output/'preflight.json',flight)
    protected={p.resolve()for p in module.rglob('*')if p.is_file()and '__pycache__'not in p.parts}
    old=module.parent/'contact_square_root_joint_support_offline'
    protected.update(old/name for name in('newton.hpp','newton.cpp','witness.hpp','witness.cpp','primitive_test.cpp','verify_synthetic.py','verify_newton.py'))
    protected.update((module.parent/'contact_native_support_offline/native_support.hpp',module.parent/'contact_joint_strip_offline/interval.hpp',inputs,lowers,binary))
    protected.update(repo/name for name in('docs/reference/CONTACT_JOINT_DUAL_LIFT.md','docs/guides/CONTACT_JOINT_DUAL_LIFT_BUILD.md'))
    for folder in(evidence,evidence/'isolated'):
        protected.update(folder/name for name in('synthetic_counted_report.json','ctest_counted.log','python_counted.log'))
    for dep in(binary.parent/'CMakeFiles').rglob('*.o.d'):
        protected.update(Path(x).resolve()for x in dep.read_text().replace('\\\n',' ').split()[1:]if Path(x).is_file())
    link=subprocess.run(['ldd',str(binary)],capture_output=True,check=True,text=True).stdout
    protected.update(Path(x).resolve()for x in re.findall(r'(/[^\s()]+)',link)if Path(x).is_file())
    before={str(p):info(p)for p in sorted(protected)}
    retained={}
    for path in protected:
        if path.is_relative_to(repo/'src')or path.is_relative_to(repo/'docs'):
            target=output/'frozen_source'/path.relative_to(repo);target.parent.mkdir(parents=True,exist_ok=True);shutil.copy2(path,target)
            v.need(info(target)==before[str(path)],'SOURCE_RETAINED');retained[str(path)]=str(target)
    frozen_binary=output/'joint_screen_probe';shutil.copy2(binary,frozen_binary);v.need(info(frozen_binary)==info(binary),'ELF_RETAINED')
    retained[str(binary)]=str(frozen_binary)
    save(output/'before.json',dict(operation='one_joint_group_original_120',files=before,retained_sources=retained,ldd=link,
        parent_outer_limit_ns=25000000,nonzero_anchor_obligations=42,transfer_obligations=72,source_gate_pass=False,full_offline_goal_pass=False))
    start=time.perf_counter_ns()
    with inputs.open('rb')as inp,(output/'stdout.cbor').open('xb')as out,(output/'stderr.log').open('xb')as err:
        result=subprocess.run([str(frozen_binary),'--screen'],stdin=inp,stdout=out,stderr=err)
        out.flush();os.fsync(out.fileno());err.flush();os.fsync(err.fileno())
    elapsed=time.perf_counter_ns()-start;unchanged=all(info(Path(path))==value for path,value in before.items())
    save(output/'execution.json',dict(exit_code=result.returncode,parent_outer_ns=elapsed,protected_unchanged=unchanged,
        outputs={name:info(output/name)for name in('stdout.cbor','stderr.log')},source_gate_pass=False,full_offline_goal_pass=False))
    v.need(unchanged,'PROTECTED_CHANGED')
    return subprocess.run([sys.executable,str(module/'verify_joint.py'),'--raw',str(output/'stdout.cbor'),'--report',str(output/'independent_report.json'),
        '--inputs',str(inputs),'--lowers',str(lowers),'--receipt',str(output/'execution.json')]).returncode


if __name__=='__main__':raise SystemExit(main())

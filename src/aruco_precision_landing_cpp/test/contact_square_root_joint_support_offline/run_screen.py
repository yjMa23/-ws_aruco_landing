"""One frozen original six-model screen; no retries or evaluator solver."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from run_recorded_step import digest,save
from verify_screen import INPUT_SHA,LOWER_SHA
from verify_synthetic import problem,need


def preflight(inputs,lower):
    need(hashlib.sha256(inputs).hexdigest()==INPUT_SHA and hashlib.sha256(lower).hexdigest()==LOWER_SHA,'FROZEN_INPUTS')
    cases=[json.loads(x)for x in inputs.splitlines()];bank=json.loads(lower)
    need(len(cases)==7 and len(bank['witnesses'])==120 and bank['all_lower_witnesses_certified']is True,'COVERAGE');seen=set()
    for w in bank['witnesses']:
        key=(w['case_id'],w['query_id']);need(key not in seen,'DUPLICATE_LOWER');seen.add(key)
        case=cases[key[0]];q=case['queries'][key[1]]['q'];rows,bounds=problem(case);x=list(map(F,w['point_exact']))
        need(w['matrix_sha256']==case['matrix_sha256']and w['q']==q and len(x)==case['problem']['columns'],'LOWER_IDENTITY')
        need(all(sum((a*b for a,b in zip(row,x)),F(0))<=bound for row,bound in zip(rows,bounds)),'LOWER_ORIGINAL_FULL_P')
        need(sum((F(a)*b for a,b in zip(q,x)),F(0))==F(w['lower_exact']),'LOWER_VALUE')
    need(seen=={(i,k)for i in range(6)for k in range(20)},'ALL_LOWER_KEYS')
    return dict(fixed_L_full_P_checked=120,no_new_evaluation_LP=True)


def main():
    p=argparse.ArgumentParser()
    for k in('binary','inputs','lowers','evidence','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();binary=a.binary.resolve();inputs=a.inputs.resolve();lowers=a.lowers.resolve();evidence=a.evidence.resolve();output=a.output.resolve()
    flight=preflight(inputs.read_bytes(),lowers.read_bytes());module=Path(__file__).resolve().parent;repo=module.parents[3]
    for directory in(evidence,evidence/'isolated_screen'):
        need(json.loads((directory/'synthetic_complete_report.json').read_bytes())['pass_synthetic_math']is True,'SYNTHETIC_MATH')
        need((directory/'python_screen_tests.log').read_text().rstrip().endswith('OK'),'ALL_READER_AND_DRIVER_TESTS')
        need('100% tests passed'in(directory/'ctest_final.log').read_text(),'CPP_TESTS')
    step=evidence/'actual_recorded_affine';report=json.loads((step/'independent_report.json').read_bytes());need(report['pass_newton']is True,'RECORDED_AFFINE_GATE')
    need((step/'independent_report.json').read_bytes()==(step/'isolated_report.json').read_bytes(),'ISOLATED_STEP_READER')
    linear_before=json.loads((step/'before.json').read_bytes())['files']
    for name in('newton.hpp','newton.cpp','witness.hpp','witness.cpp','batch.hpp','batch.cpp'):
        need(digest(module/name)==linear_before[str(module/name)],'CORE_CHANGED_AFTER_LINEAR_GATE')
    output.mkdir(parents=True,exist_ok=False);save(output/'preflight.json',flight)
    protected={p.resolve()for p in module.rglob('*')if p.is_file()and '__pycache__'not in p.parts}
    protected.update((binary,inputs,lowers,module.parent/'contact_native_support_offline/native_support.hpp',module.parent/'contact_joint_strip_offline/interval.hpp'))
    protected.update(repo/path for path in('docs/reference/CONTACT_SQUARE_ROOT_JOINT_SUPPORT.md','docs/guides/CONTACT_SQUARE_ROOT_JOINT_SUPPORT_BUILD.md',
        'docs/guides/CONTACT_SQUARE_ROOT_JOINT_SUPPORT_IMPLEMENTATION.md','docs/guides/CONTACT_SQUARE_ROOT_JOINT_SUPPORT_SCREEN.md'))
    protected.update(step/name for name in('before.json','input.jsonl','stdout.jsonl','independent_report.json','isolated_report.json','execution.json'))
    for directory in(evidence,evidence/'isolated_screen'):
        protected.update(directory/name for name in('synthetic_complete_report.json','python_screen_tests.log','ctest_final.log'))
    for dep in(binary.parent/'CMakeFiles').rglob('*.o.d'):
        protected.update(Path(x).resolve()for x in dep.read_text().replace('\\\n',' ').split()[1:]if Path(x).is_file())
    link=subprocess.run(['ldd',str(binary)],capture_output=True,check=True,text=True).stdout
    protected.update(Path(x).resolve()for x in re.findall(r'(/[^\s()]+)',link)if Path(x).is_file())
    before={str(path):digest(path)for path in sorted(protected)}
    save(output/'before.json',dict(operation='single_original_six_model_120_screen',files=before,ldd=link,parent_outer_limit_ns=25000000,
        source_gate_pass=False,full_offline_goal_pass=False))
    start=time.perf_counter_ns()
    with inputs.open('rb')as inp,(output/'stdout.jsonl').open('xb')as out,(output/'stderr.log').open('xb')as err:
        result=subprocess.run([str(binary),'--screen'],stdin=inp,stdout=out,stderr=err)
        out.flush();os.fsync(out.fileno());err.flush();os.fsync(err.fileno())
    elapsed=time.perf_counter_ns()-start;unchanged=all(digest(Path(path))==value for path,value in before.items())
    save(output/'execution.json',dict(exit_code=result.returncode,parent_outer_ns=elapsed,protected_unchanged=unchanged,
        outputs={name:digest(output/name)for name in('stdout.jsonl','stderr.log')},source_gate_pass=False,full_offline_goal_pass=False))
    need(unchanged,'PROTECTED_CHANGED')
    return subprocess.run([sys.executable,str(module/'verify_screen.py'),'--inputs',str(inputs),'--raw',str(output/'stdout.jsonl'),
        '--lowers',str(lowers),'--receipt',str(output/'execution.json'),'--output',str(output/'independent_report.json')]).returncode


if __name__=='__main__':raise SystemExit(main())

"""Frozen single original necessary screen; all pre-paid inputs remain explicit."""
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
from verify_correlated import need, problem, finite, interval

INPUT_SHA = 'ce222d1becd997ce62c59b15c8bcfc347cb136e72193f32ec9713113fcdb9479'


def info(path):
    raw = path.read_bytes(); return dict(bytes=len(raw), sha256=hashlib.sha256(raw).hexdigest())


def save(path, data):
    with path.open('x') as out:
        json.dump(data, out, indent=2, allow_nan=False); out.write('\n'); out.flush(); os.fsync(out.fileno())


def qualify(report, process, outer_ms, unchanged):
    need(type(process) is int and type(unchanged) is bool, 'PROCESS_TYPES')
    math_pass = report.get('pass_math') is True
    complete = report.get('models') == 275 and report.get('groups') == 12 and report.get('obligations') == 550
    reduction = report.get('pass_reduction') is True and type(report.get('visits')) is int and report['visits'] <= 110
    kernel = type(report.get('math_ms')) in (int, float) and 0 <= report['math_ms'] <= 25.
    outer = type(outer_ms) in (int, float) and 0 <= outer_ms <= 450.
    return dict(pass_math=math_pass, pass_complete=complete, pass_reduction=reduction, pass_kernel_cost=kernel, pass_outer_cost=outer,
                outer_ms=outer_ms, math_ms=report.get('math_ms'), process_exit=process, protected_unchanged=unchanged,
                pass_screen=math_pass and complete and reduction and kernel and outer and process == 0 and unchanged,
                source_gate_pass=False, full_offline_goal_pass=False)


def execute(binary, inputs, output, timeout=120):
    start = time.perf_counter_ns()
    with (output/'stdout.cbor').open('xb') as out, (output/'stderr.log').open('xb') as err:
        try:
            code = subprocess.run([str(binary), str(inputs)], stdout=out, stderr=err, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            code = 124
        out.flush(); os.fsync(out.fileno()); err.flush(); os.fsync(err.fileno())
    return code, (time.perf_counter_ns()-start)/1e6


def preflight(raw):
    need(hashlib.sha256(raw).hexdigest() == INPUT_SHA, 'ORIGINAL_FULL_INPUT')
    data = json.loads(raw); models = data['models']; need(len(models) == 275 and len(data['groups']) == 12, 'ORIGINAL_SCOPE')
    rows = list(map(problem, models)); count = 0
    for group in data['groups']:
        for q in group['queries']:
            i = q['leaf']; a, b = rows[i]; point = list(map(F, q['point_exact'])); w = list(map(finite, q['dual']))
            need(len(w) == len(b) and all(x >= 0 for x in w), 'NONNEGATIVE_OLD_ORACLE')
            need(all(sum((x*y for x, y in zip(row, point)), F(0)) <= v for row, v in zip(a, b)), 'STRICT_OLD_POINT')
            lower = sum((finite(x)*y for x, y in zip(q['q'], point)), F(0))+F(q['constant_exact'])
            lo, hi = interval(q['lower_interval']); need(lo <= lower <= hi, 'ORIGINAL_LOWER'); count += 1
    need(count == 550, 'ALL_550_OLD_ORACLES')
    return dict(original_models=275, obligations=count, input_sha256=INPUT_SHA, new_LP_QR_source_calls=0, old_oracle_discovery_total_s=data['old_oracle_discovery_total_s'])


def main():
    p = argparse.ArgumentParser()
    for key in ('root', 'binary', 'input', 'evidence', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); root, binary, inputs, evidence, output = [getattr(a, k).resolve() for k in ('root', 'binary', 'input', 'evidence', 'output')]
    module = Path(__file__).resolve().parent
    for folder in (evidence, evidence/'isolated'):
        need('100% tests passed' in (folder/'ctest_ready.log').read_text(), 'CPP_GATE')
        log = (folder/'python_ready.log').read_text(); need('Ran 20 tests' in log and log.rstrip().endswith('OK'), 'PYTHON_GATE')
    output.mkdir(parents=True, exist_ok=False); before_preflight = time.perf_counter_ns(); checked = preflight(inputs.read_bytes())
    checked['preflight_ns'] = time.perf_counter_ns()-before_preflight; save(output/'preflight.json', checked)
    protected = {p.resolve() for p in module.rglob('*') if p.is_file() and '__pycache__' not in p.parts}
    protected.update(root/p for p in ('docs/reference/CONTACT_CORRELATED_UNION_SUPPORT.md', 'docs/guides/CONTACT_CORRELATED_UNION_SUPPORT_BUILD.md',
                                    'src/aruco_precision_landing_cpp/test/contact_native_support_offline/native_support.hpp',
                                    'src/aruco_precision_landing_cpp/test/contact_joint_strip_offline/interval.hpp',
                                    'src/aruco_precision_landing_cpp/test/contact_joint_dual_lift_offline/wire.hpp'))
    protected.update((binary, inputs))
    for folder in (evidence, evidence/'isolated'):
        protected.update(folder/p for p in ('ctest_ready.log', 'python_ready.log'))
    for path in (binary.parent/'CMakeFiles').rglob('*.o.d'):
        protected.update(Path(v).resolve() for v in path.read_text().replace('\\\n', ' ').split()[1:] if Path(v).is_file())
    link = subprocess.run(['ldd', str(binary)], capture_output=True, check=True, text=True).stdout
    protected.update(Path(v).resolve() for v in re.findall(r'(/[^\s()]+)', link) if Path(v).is_file())
    before = {str(p): info(p) for p in sorted(protected)}
    for path in protected:
        if path.is_relative_to(root/'src') or path.is_relative_to(root/'docs'):
            target = output/'frozen_source'/path.relative_to(root); target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(path, target)
    shutil.copy2(binary, output/'correlated_probe'); shutil.copy2(inputs, output/'input.json')
    save(output/'before_execution.json', dict(files=before, linked=link, new_LP_QR_source_calls=0))
    code, elapsed = execute(output/'correlated_probe', output/'input.json', output)
    save(output/'process.json', dict(exit_code=code, outer_ms=elapsed, raw=info(output/'stdout.cbor'), all_slow_samples_retained=True))
    with (output/'independent.log').open('x') as log:
        reader = subprocess.run([sys.executable, str(module/'verify_correlated.py'), '--input', str(output/'input.json'), '--raw', str(output/'stdout.cbor'), '--output', str(output/'independent.json')], stdout=log, stderr=subprocess.STDOUT)
    unchanged = all(info(Path(p)) == value for p, value in before.items())
    report = json.loads((output/'independent.json').read_bytes()) if reader.returncode == 0 else {}
    gate = qualify(report, code, elapsed, unchanged); gate['reader_exit'] = reader.returncode; save(output/'gate.json', gate)
    print(json.dumps(gate)); return 0 if gate['pass_screen'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

"""One finite retrospective screen, sources/ELF retained before the sole call."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
from verify_union import need


def info(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return dict(bytes=path.stat().st_size, sha256=h.hexdigest())


def save(path, data):
    with path.open('x') as stream:
        json.dump(data, stream, indent=2, allow_nan=False); stream.write('\n'); stream.flush(); os.fsync(stream.fileno())


def qualify(report, process, outer_ms, unchanged):
    need(type(process) is int and type(unchanged) is bool, 'PROCESS_GUARD_TYPES')
    math_pass = report.get('pass_math') is True and report.get('pass_tightness') is True
    complete = report.get('models') == 275 and report.get('groups') == 12 and report.get('obligations') == 550
    count_pass = report.get('pass_reduction') is True and type(report.get('visits')) is int and report['visits'] <= 110
    cost_pass = type(outer_ms) in (float, int) and 0 <= outer_ms <= 450.
    return dict(pass_math=math_pass, pass_complete=complete, pass_reduction=count_pass, pass_cost=cost_pass,
                process_exit=process, protected_unchanged=unchanged, outer_ms=outer_ms,
                pass_screen=math_pass and complete and count_pass and cost_pass and process == 0 and unchanged,
                source_gate_pass=False, full_offline_goal_pass=False)


def execute(binary, inputs, output, timeout=120):
    """Retain partial output and elapsed outer time also on a process deadline."""
    start = time.perf_counter_ns()
    with (output/'stdout.cbor').open('xb') as out, (output/'stderr.log').open('xb') as err:
        try:
            code = subprocess.run([str(binary), str(inputs)], stdout=out, stderr=err, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            code = 124
        out.flush(); os.fsync(out.fileno()); err.flush(); os.fsync(err.fileno())
    return code, (time.perf_counter_ns()-start)/1e6


def main():
    p = argparse.ArgumentParser()
    for key in ('root', 'binary', 'evidence', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); root, binary, evidence, output = [getattr(a, k).resolve() for k in ('root', 'binary', 'evidence', 'output')]
    module = Path(__file__).resolve().parent
    for folder in (evidence, evidence/'isolated'):
        need('100% tests passed' in (folder/'ctest_ready.log').read_text(), 'CPP_PRECONDITION')
        log = (folder/'python_ready.log').read_text()
        need('Ran 22 tests' in log and log.rstrip().endswith('OK'), 'PYTHON_PRECONDITION')
    output.mkdir(parents=True, exist_ok=False)
    protected = {p.resolve() for p in module.rglob('*') if p.is_file() and '__pycache__' not in p.parts}
    protected.update(root/p for p in ('docs/reference/CONTACT_CERTIFIED_UNION_ENVELOPE.md', 'docs/guides/CONTACT_CERTIFIED_UNION_ENVELOPE_BUILD.md',
                                    'src/aruco_precision_landing_cpp/test/contact_native_support_offline/native_support.hpp',
                                    'src/aruco_precision_landing_cpp/test/contact_joint_strip_offline/interval.hpp',
                                    'src/aruco_precision_landing_cpp/test/contact_joint_dual_lift_offline/wire.hpp',
                                    'build/contact_direction_matched_support_20261023/models.jsonl.xz',
                                    'build/contact_primal_stream_20261023/inputs/battery.jsonl',
                                    'build/contact_direction_matched_support_20261023/certified_complete_raw.jsonl.xz',
                                    'build/contact_direction_matched_support_20261023/certified_complete_independent_report.json'))
    protected.add(binary)
    for folder in (evidence, evidence/'isolated'):
        protected.update(folder/name for name in ('ctest_ready.log', 'python_ready.log'))
    for dependency in (binary.parent/'CMakeFiles').rglob('*.o.d'):
        protected.update(Path(x).resolve() for x in dependency.read_text().replace('\\\n', ' ').split()[1:] if Path(x).is_file())
    linked = subprocess.run(['ldd', str(binary)], capture_output=True, text=True, check=True).stdout
    protected.update(Path(x).resolve() for x in re.findall(r'(/[^\s()]+)', linked) if Path(x).is_file())
    before = {str(p): info(p) for p in sorted(protected)}
    for path in protected:
        if path.is_relative_to(root/'src') or path.is_relative_to(root/'docs'):
            target = output/'frozen_source'/path.relative_to(root); target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(path, target)
    shutil.copy2(binary, output/'union_enclosure_probe'); save(output/'before_execution.json', dict(files=before, linked=linked, oracle_is_retrospective=True))
    start = time.perf_counter_ns()
    with (output/'prepare.log').open('x') as log:
        subprocess.run([sys.executable, str(module/'prepare_screen.py'), '--root', str(root), '--output', str(output/'input.json')], stdout=log, stderr=subprocess.STDOUT, check=True)
    save(output/'prepare_receipt.json', dict(elapsed_ns=time.perf_counter_ns()-start, input=info(output/'input.json'), new_lp_calls=0))
    process_exit, outer_ms = execute(output/'union_enclosure_probe', output/'input.json', output)
    save(output/'process.json', dict(exit_code=process_exit, outer_ms=outer_ms, raw=info(output/'stdout.cbor'), slow_samples_retained=True))
    with (output/'independent.log').open('x') as log:
        reader = subprocess.run([sys.executable, str(module/'verify_union.py'), '--input', str(output/'input.json'), '--raw', str(output/'stdout.cbor'), '--output', str(output/'independent.json')], stdout=log, stderr=subprocess.STDOUT)
    unchanged = all(info(Path(path)) == value for path, value in before.items())
    report = json.loads((output/'independent.json').read_bytes()) if reader.returncode == 0 else {}
    gate = qualify(report, process_exit, outer_ms, unchanged); gate['reader_exit'] = reader.returncode
    save(output/'gate.json', gate); print(json.dumps(gate)); return 0 if gate['pass_screen'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

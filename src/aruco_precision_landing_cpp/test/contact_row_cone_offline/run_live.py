"""One real-discovery necessary screen; preserve all failed/partial records."""
import argparse
import hashlib
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import time
from run import execute, info, save
from verify import need


def qualify_live(report, code, reader, elapsed, unchanged):
    math = report.get('pass_math') is True
    complete = all(type(report.get(k)) is int and report[k] == v for k, v in (('models', 275), ('groups', 132), ('obligations', 670)))
    visits = type(report.get('real_support_discoveries')) is int and report['real_support_discoveries'] <= 134
    kernel = type(report.get('math_ms')) in (int, float) and 0 <= report['math_ms'] <= 25.
    outer = type(elapsed) in (int, float) and 0 <= elapsed <= 50.
    return dict(pass_math=math, pass_complete=complete, pass_reduction=visits, pass_kernel_cost=kernel, pass_outer_cost=outer,
                math_ms=report.get('math_ms'), outer_ms=elapsed, process_exit=code, reader_exit=reader, protected_unchanged=unchanged,
                pass_screen=math and complete and visits and kernel and outer and type(code) is int and code == 0 and type(reader) is int and reader == 0 and unchanged is True,
                source_gate_pass=False, adoptable_window_pass=False, full_offline_goal_pass=False)


def main():
    p = argparse.ArgumentParser()
    for key in ('root', 'binary', 'evidence', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); root, binary, evidence, output = [getattr(a, k).resolve() for k in ('root', 'binary', 'evidence', 'output')]
    module = Path(__file__).resolve().parent; prior = root/'build/contact_row_cone_support_20261024/incremental_actual'
    need(json.loads((prior/'gate.json').read_bytes())['pass_screen'] is True, 'PREPAID_DEVELOPMENT_GATE')
    for folder in (evidence, evidence/'isolated'):
        need('100% tests passed' in (folder/'ctest_ready.log').read_text(), 'CPP_GATE')
        for file, count in (('python_original.log', 20), ('python_live_final.log', 14)):
            log = (folder/file).read_text(); need('Ran '+str(count)+' tests' in log and log.rstrip().endswith('OK'), 'PYTHON_GATE')
    original = prior/'input.json'; lower = root/'build/contact_primal_stream_20261023/independent_lower_once/lower_witnesses.json'
    need(info(original)['sha256'] == '02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f' and info(lower)['sha256'] == '408e55fc1ce6a8f4cea102c026efd6d343dcc3fb935fd24c6a8b0faecaa74456', 'ORIGINAL_REGRESSION_INPUTS')
    core = json.loads((evidence/'before_implementation_final.json').read_bytes())
    for path, digest in core.items():
        if Path(path).name != 'CMakeLists.txt':
            need(info(root/path)['sha256'] == digest, 'FROZEN_CORE_AND_THEORY')
    output.mkdir(parents=True, exist_ok=False); started = time.perf_counter_ns()
    with (output/'prepare.log').open('x') as log:
        prepared = subprocess.run([sys.executable, str(module/'prepare_live.py'), '--original', str(original), '--output', str(output/'input.json')], stdout=log, stderr=subprocess.STDOUT)
    save(output/'prepare_process.json', dict(exit_code=prepared.returncode, elapsed_ms=(time.perf_counter_ns()-started)/1e6, not_source_timing=True)); need(prepared.returncode == 0, 'PREPARED_INPUT')
    protected = {x.resolve() for x in module.rglob('*') if x.is_file() and '__pycache__' not in x.parts}
    protected.update((binary, original, lower, prior/'gate.json', evidence/'before_implementation_final.json', output/'input.json'))
    for folder in (evidence, evidence/'isolated'):
        protected.update(folder/n for n in ('ctest_ready.log', 'python_original.log', 'python_live_final.log'))
    protected.update((root/'docs/reference/CONTACT_ROW_CONE_LIVE_DISCOVERY.md', root/'docs/guides/CONTACT_ROW_CONE_LIVE_DISCOVERY_BUILD.md'))
    for dep in (binary.parent/'CMakeFiles').rglob('*.o.d'):
        protected.update(Path(x).resolve() for x in dep.read_text().replace('\\\n', ' ').split()[1:] if Path(x).is_file())
    linked = subprocess.run(['ldd', str(binary)], capture_output=True, check=True, text=True).stdout
    protected.update(Path(x).resolve() for x in re.findall(r'(/[^\s()]+)', linked) if Path(x).is_file())
    before = {str(x): info(x) for x in sorted(protected)}
    for x in protected:
        if x.is_relative_to(root/'src') or x.is_relative_to(root/'docs'):
            target = output/'frozen_source'/x.relative_to(root); target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(x, target)
    shutil.copy2(binary, output/'row_cone_live_probe'); save(output/'before_execution.json', dict(files=before, linked=linked, true_discovery=True, old_points_and_fixed_L_not_in_producer=True))
    code, elapsed = execute(output/'row_cone_live_probe', output/'input.json', output)
    save(output/'process.json', dict(exit_code=code, outer_ms=elapsed, raw=info(output/'stdout.cbor'), all_slow_and_initial_samples_retained=True))
    with (output/'independent.log').open('x') as log:
        reader = subprocess.run([sys.executable, str(module/'verify_live.py'), '--original', str(original), '--input', str(output/'input.json'), '--raw', str(output/'stdout.cbor'), '--fixed-lowers', str(lower), '--output', str(output/'independent.json')], stdout=log, stderr=subprocess.STDOUT)
    report = json.loads((output/'independent.json').read_bytes()) if reader.returncode == 0 else {}
    unchanged = all(info(Path(k)) == v for k, v in before.items()); gate = qualify_live(report, code, reader.returncode, elapsed, unchanged)
    save(output/'gate.json', gate); print(json.dumps(gate)); return 0 if gate['pass_screen'] else 1


if __name__ == '__main__':
    raise SystemExit('REAL_DISCOVERY_SIGN_AND_COST_FAIL_FROZEN: no further real replay; use the read-only failure audit.')

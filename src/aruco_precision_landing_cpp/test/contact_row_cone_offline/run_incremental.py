"""Sole exact-reuse implementation comparison, without repeating real reference."""
import argparse
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
from run import execute, info, qualify, save
from verify import need


def main():
    p = argparse.ArgumentParser()
    for key in ('root', 'binary', 'evidence', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); root, binary, evidence, output = [getattr(a, k).resolve() for k in ('root', 'binary', 'evidence', 'output')]
    module = Path(__file__).resolve().parent; reference = evidence/'actual_screen_ready'
    old = json.loads((reference/'gate.json').read_bytes()); need(old['pass_math'] is True and old['pass_kernel_cost'] is False and old['pass_screen'] is False, 'REFERENCE_FAIL_PRESERVED')
    for folder, cpp, py in ((evidence, 'incremental_ctest_ready.log', 'incremental_python_ready.log'), (evidence/'incremental_isolated', 'ctest_ready.log', 'python_ready.log')):
        need('100% tests passed' in (folder/cpp).read_text(), 'CPP_GATE'); text = (folder/py).read_text()
        need('Ran 20 tests' in text and text.rstrip().endswith('OK'), 'PYTHON_GATE')
    inputs = reference/'input.json'; raw = reference/'stdout.cbor'; lower = root/'build/contact_primal_stream_20261023/independent_lower_once/lower_witnesses.json'
    need(info(inputs)['sha256'] == '02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f' and info(raw)['sha256'] == 'd11b2ba4d89aabaf79cf1799950bcb38edbd9dcb8f599be71738188858a5df8c', 'SAME_ORIGINAL_INPUT_AND_REFERENCE')
    old_files = json.loads((reference/'before_execution.json').read_bytes())['files']; need(info(lower) == old_files[str(lower)], 'FIXED_EVALUATION_L_UNCHANGED')
    protected = {x.resolve() for x in module.rglob('*') if x.is_file() and '__pycache__' not in x.parts}
    protected.update((binary, inputs, raw, lower, reference/'independent.json', reference/'gate.json', evidence/'reuse_census.json', evidence/'before_exact_reuse_implementation.json', evidence/'exact_reuse_code_before.json'))
    protected.update(root/x for x in ('docs/reference/CONTACT_ROW_CONE_SUPPORT.md', 'docs/guides/CONTACT_ROW_CONE_SUPPORT_BUILD.md', 'docs/reference/CONTACT_ROW_CONE_EXACT_REUSE.md', 'docs/guides/CONTACT_ROW_CONE_EXACT_REUSE_BUILD.md',
                                     'src/aruco_precision_landing_cpp/test/contact_native_support_offline/native_support.hpp', 'src/aruco_precision_landing_cpp/test/contact_joint_strip_offline/interval.hpp', 'src/aruco_precision_landing_cpp/test/contact_joint_dual_lift_offline/wire.hpp'))
    for folder, cpp, py in ((evidence, 'incremental_ctest_ready.log', 'incremental_python_ready.log'), (evidence/'incremental_isolated', 'ctest_ready.log', 'python_ready.log')):
        protected.update((folder/cpp, folder/py))
    for path in (binary.parent/'CMakeFiles').rglob('*.o.d'):
        protected.update(Path(x).resolve() for x in path.read_text().replace('\\\n', ' ').split()[1:] if Path(x).is_file())
    link = subprocess.run(['ldd', str(binary)], capture_output=True, check=True, text=True).stdout
    protected.update(Path(x).resolve() for x in re.findall(r'(/[^\s()]+)', link) if Path(x).is_file())
    output.mkdir(parents=True, exist_ok=False); before = {str(x): info(x) for x in sorted(protected)}
    for x in protected:
        if x.is_relative_to(root/'src') or x.is_relative_to(root/'docs'):
            target = output/'frozen_source'/x.relative_to(root); target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(x, target)
    shutil.copy2(binary, output/'row_cone_probe'); shutil.copy2(inputs, output/'input.json')
    save(output/'before_execution.json', dict(files=before, linked=link, reference_not_reexecuted=True, fixed_L_not_given_to_native=True))
    code, elapsed = execute(output/'row_cone_probe', output/'input.json', output)
    save(output/'process.json', dict(exit_code=code, outer_ms=elapsed, raw=info(output/'stdout.cbor'), all_slow_samples_retained=True))
    with (output/'independent.log').open('x') as log:
        reader = subprocess.run([sys.executable, str(module/'verify.py'), '--input', str(output/'input.json'), '--raw', str(output/'stdout.cbor'), '--fixed-lowers', str(lower), '--output', str(output/'independent.json')], stdout=log, stderr=subprocess.STDOUT)
    with (output/'identity.log').open('x') as log:
        identical = subprocess.run([sys.executable, str(module/'identity.py'), '--reference', str(raw), '--candidate', str(output/'stdout.cbor'), '--census', str(evidence/'reuse_census.json'), '--output', str(output/'identity.json')], stdout=log, stderr=subprocess.STDOUT)
    report = json.loads((output/'independent.json').read_bytes()) if reader.returncode == 0 else {}; unchanged = all(info(Path(x)) == value for x, value in before.items())
    gate = qualify(report, code, elapsed, unchanged); gate.update(reader_exit=reader.returncode, identity_exit=identical.returncode, pass_identity=identical.returncode == 0)
    gate['pass_screen'] = gate['pass_screen'] and gate['pass_identity']; save(output/'gate.json', gate); print(json.dumps(gate)); return 0 if gate['pass_screen'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

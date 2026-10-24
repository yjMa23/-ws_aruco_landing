"""One fixed paired execution; preserve all initialization, errors and output."""
import argparse
import importlib.util
import json
import lzma
import os
from pathlib import Path
import re
import shutil
import subprocess
import threading
import time

helper = Path(__file__).resolve().parent.parent/'contact_joint_proposal_witness_offline/run_source.py'
spec = importlib.util.spec_from_file_location('batch_receipt_helpers', helper)
receipt = importlib.util.module_from_spec(spec); spec.loader.exec_module(receipt)


def main():
    p = argparse.ArgumentParser()
    for k in ('root', 'binary', 'evidence', 'output', 'prefix'):
        p.add_argument('--'+k, required=True, type=Path)
    a = p.parse_args(); root, binary, evidence, out, prefix = [getattr(a, k).resolve() for k in ('root', 'binary', 'evidence', 'output', 'prefix')]
    frames = root/'build/contact_current_state_capture_prefix_20261019/inputs/frames.json'
    assert receipt.info(frames)['sha256'] == '1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade'
    for folder in (evidence, evidence/'isolated'):
        assert '100% tests passed' in (folder/'ctest_ready.log').read_text()
        assert 'Ran 14 tests' in (folder/'python_ready.log').read_text() and (folder/'python_ready.log').read_text().rstrip().endswith('OK')
    out.mkdir(parents=True, exist_ok=False); shutil.copy2(frames, out/'frames.json')
    protected = {x.resolve() for x in Path(__file__).parent.rglob('*') if x.is_file() and '__pycache__' not in x.parts}
    protected.update((frames, binary, helper, binary.parent/'CMakeCache.txt'))
    protected.update(root/x for x in ('docs/reference/CONTACT_BATCH_OBSERVATION.md', 'docs/guides/CONTACT_BATCH_OBSERVATION_BUILD.md'))
    for dep in binary.parent.rglob('*.o.d'):
        protected.update(Path(x).resolve() for x in dep.read_text().replace('\\\n', ' ').split()[1:] if Path(x).is_file())
    protected.update(binary.parent.rglob('flags.make')); protected.update(binary.parent.rglob('link.txt'))
    env = dict(os.environ); env.update(LD_LIBRARY_PATH=str(prefix/'lib')+(':'+env['LD_LIBRARY_PATH'] if env.get('LD_LIBRARY_PATH') else ''), OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    linked = subprocess.run(['ldd', str(binary)], env=env, text=True, capture_output=True, check=True).stdout
    protected.update(Path(x).resolve() for x in re.findall(r'(/[^\s()]+)', linked) if Path(x).is_file()); before = {str(x): receipt.info(x) for x in sorted(protected)}
    for path in protected:
        if path.is_relative_to(root/'src') or path.is_relative_to(root/'docs'):
            dest = out/'frozen_source'/path.relative_to(root); dest.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(path, dest)
        elif path.is_relative_to(binary.parent):
            dest = out/'frozen_build'/path.relative_to(binary.parent); dest.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(path, dest)
    executable = out/'batch_observation_probe'; shutil.copy2(binary, executable); command = [str(executable), str(out/'frames.json')]
    receipt.save(out/'before_execution.json', dict(files=before, command=command, linked=linked, environment={k: env[k] for k in ('LD_LIBRARY_PATH', 'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS')}))
    errors = []; summary = None; start = time.monotonic_ns()
    with (out/'stderr.log').open('xb') as err, lzma.open(out/'native_raw.jsonl.xz', 'xb', preset=1) as stream:
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=err, env=env)
        def timeout():
            if child.poll() is None:
                errors.append('PROCESS_TIMEOUT_30S'); child.kill()
        guard = threading.Timer(30., timeout); guard.start()
        try:
            for line in child.stdout:
                stream.write(line)
                if b'"record":"summary"' in line:
                    summary = json.loads(line)
        finally:
            code = child.wait(timeout=10); guard.cancel(); guard.join(); child.stdout.close(); err.flush(); os.fsync(err.fileno())
    with (out/'native_raw.jsonl.xz').open('rb') as stream:
        os.fsync(stream.fileno())
    elapsed = (time.monotonic_ns()-start)/1e9
    receipt.save(out/'process.json', dict(exit_code=code, errors=errors, summary=summary, full_parent_s=elapsed,
        raw_sha256=receipt.info(out/'native_raw.jsonl.xz')['sha256'], source_gate_pass=False, adoptable=False, full_offline_goal_pass=False))
    assert all(receipt.info(Path(k)) == v for k, v in before.items()), 'PROTECTED_CHANGED'
    assert code == 0 and summary is not None and not errors
    print(json.dumps(dict(exit_code=code, full_parent_s=elapsed, summary=summary)))


if __name__ == '__main__':
    raise SystemExit('STOP: fixed serial bulk append43.351659ms>25ms and ideal window95ms<Tc100ms; retain actual paired data, do not replay or tune this configuration')

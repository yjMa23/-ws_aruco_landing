"""One paid causal prefix and live current-P screen, preserving all output."""
import argparse
import hashlib
import json
import importlib.util
import lzma
import os
from pathlib import Path
import re
import shutil
import subprocess
import time
import threading


def info(p):
    return dict(bytes=p.stat().st_size, sha256=hashlib.sha256(p.read_bytes()).hexdigest())


def save(p, value):
    with p.open('x') as out:
        json.dump(value, out, indent=2, allow_nan=False); out.write('\n'); out.flush(); os.fsync(out.fileno())


def main():
    p = argparse.ArgumentParser()
    for k in ('root', 'binary', 'output', 'evidence', 'prefix'):
        p.add_argument('--'+k, type=Path, required=True)
    a = p.parse_args(); root, binary, out, evidence, prefix = [getattr(a, k).resolve() for k in ('root', 'binary', 'output', 'evidence', 'prefix')]
    source = root/'build/contact_row_cone_support_20261024/incremental_actual/input.json'
    observations = root/'build/contact_current_state_capture_prefix_20261019/inputs/frames.json'
    assert info(source)['sha256'] == '02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f'
    assert info(observations)['sha256'] == '1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade'
    spec = importlib.util.spec_from_file_location('persistent_query_input_builder', Path(__file__).parent/'reader.py')
    reader = importlib.util.module_from_spec(spec); spec.loader.exec_module(reader)
    for folder in (evidence, evidence/'isolated'):
        assert '100% tests passed' in (folder/'ctest_fp_ready.log').read_text()
        assert 'Ran 8 tests' in (folder/'python_ready.log').read_text() and (folder/'python_ready.log').read_text().rstrip().endswith('OK')
    data = reader.directions(json.loads(source.read_bytes())); assert len(data['models']) == 275 and len(data['groups']) == 132 and sum(len(g['queries']) for g in data['groups']) == 670
    assert all(not {'dual','point_exact','point_interval','oracle_admitted','oracle_source'} & set(q) for g in data['groups'] for q in g['queries'])
    out.mkdir(parents=True, exist_ok=False); save(out/'directions.json', data); shutil.copy2(observations, out/'frames.json')
    protected = {x.resolve() for x in Path(__file__).parent.rglob('*') if x.is_file() and '__pycache__' not in x.parts}; protected.update((binary, source, observations))
    protected.update(root/x for x in ('docs/reference/CONTACT_PERSISTENT_DIRECTION_QUERY.md','docs/guides/CONTACT_PERSISTENT_DIRECTION_QUERY_BUILD.md'))
    for dep in binary.parent.rglob('*.o.d'):
        protected.update(Path(x).resolve() for x in dep.read_text().replace('\\\n',' ').split()[1:] if Path(x).is_file())
    protected.add(binary.parent/'CMakeCache.txt'); protected.update(binary.parent.rglob('flags.make')); protected.update(binary.parent.rglob('link.txt'))
    env = dict(os.environ); env.update(LD_LIBRARY_PATH=str(prefix/'lib')+(':'+env['LD_LIBRARY_PATH'] if env.get('LD_LIBRARY_PATH') else ''), OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    linked = subprocess.run(['ldd', str(binary)], env=env, text=True, capture_output=True, check=True).stdout
    protected.update(Path(x).resolve() for x in re.findall(r'(/[^\s()]+)', linked) if Path(x).is_file()); before = {str(x): info(x) for x in sorted(protected)}
    for x in protected:
        if x.is_relative_to(root/'src') or x.is_relative_to(root/'docs'):
            target = out/'frozen_source'/x.relative_to(root); target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(x,target)
        elif x.is_relative_to(binary.parent):
            target = out/'frozen_build_metadata'/x.relative_to(binary.parent); target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(x,target)
    shutil.copy2(binary, out/'persistent_direction_probe'); command = [str(out/'persistent_direction_probe'), str(out/'directions.json'), str(out/'frames.json')]
    save(out/'before_execution.json', dict(files=before, command=command, linked=linked, environment={k: env[k] for k in ('LD_LIBRARY_PATH','OMP_NUM_THREADS','OPENBLAS_NUM_THREADS')}, old_oracle_not_in_producer=True, source_gate_pass=False))
    start = time.perf_counter()
    errors = []
    with lzma.open(out/'raw.cbor.xz', 'xb', preset=1) as raw, (out/'stderr.log').open('xb') as err:
        child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=err, env=env)
        def timeout():
            if child.poll() is None:
                errors.append('PROCESS_TIMEOUT_30S'); child.kill()
        guard = threading.Timer(30., timeout); guard.start()
        try:
            for chunk in iter(lambda: child.stdout.read(1 << 20), b''):
                raw.write(chunk)
        finally:
            code = child.wait(timeout=10); guard.cancel(); guard.join(); child.stdout.close(); err.flush(); os.fsync(err.fileno())
    with (out/'raw.cbor.xz').open('rb') as stream:
        os.fsync(stream.fileno())
    elapsed = time.perf_counter()-start
    save(out/'process.json', dict(exit_code=code, errors=errors, full_parent_s=elapsed, raw=info(out/'raw.cbor.xz'), all_failures_initialization_and_slow_calls_retained=True, source_gate_pass=False, full_offline_goal_pass=False))
    assert all(info(Path(k)) == v for k, v in before.items()), 'PROTECTED_CHANGED'
    print(json.dumps(dict(exit_code=code, full_parent_s=elapsed)))


if __name__ == '__main__':
    raise SystemExit('STOP: fixed persistent-direction transaction93.932246ms>25ms; one complete causal prefix/670 run retained, no replay or slot/profile tuning')

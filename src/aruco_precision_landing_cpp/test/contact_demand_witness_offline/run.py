"""One frozen real current-P screen, including cold construction and all output."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import subprocess
import time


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
    source = root/'build/contact_row_cone_live_discovery_20261024/actual/input.json'
    assert info(source)['sha256'] == 'b19565b78de94e5d467e732bc09469a4593b8ab36a5dfc188fdc411f40e9404f'
    for folder in (evidence, evidence/'isolated'):
        assert '100% tests passed' in (folder/'ctest_all_ready.log').read_text()
        assert 'Ran 16 tests' in (folder/'python_all_ready.log').read_text() and (folder/'python_all_ready.log').read_text().rstrip().endswith('OK')
    data = json.loads(source.read_bytes()); assert len(data['models']) == 275 and len(data['groups']) == 132 and sum(len(g['queries']) for g in data['groups']) == 670
    assert all(not {'dual','point_exact','point_interval','oracle_admitted','oracle_source'} & set(q) for g in data['groups'] for q in g['queries'])
    out.mkdir(parents=True, exist_ok=False); shutil.copy2(source, out/'input.json')
    protected = {x.resolve() for x in Path(__file__).parent.rglob('*') if x.is_file() and '__pycache__' not in x.parts}; protected.update((binary, source))
    protected.update(root/x for x in ('docs/reference/CONTACT_DEMAND_WITNESS_SUPPORT.md','docs/guides/CONTACT_DEMAND_WITNESS_SUPPORT_BUILD.md'))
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
    shutil.copy2(binary, out/'demand_probe'); command = [str(out/'demand_probe'), str(out/'input.json')]
    save(out/'before_execution.json', dict(files=before, command=command, linked=linked, environment={k: env[k] for k in ('LD_LIBRARY_PATH','OMP_NUM_THREADS','OPENBLAS_NUM_THREADS')}, old_oracle_not_in_producer=True, source_gate_pass=False))
    start = time.perf_counter()
    with (out/'raw.cbor').open('xb') as raw, (out/'stderr.log').open('xb') as err:
        done = subprocess.run(command, stdout=raw, stderr=err, env=env, timeout=10)
        raw.flush(); os.fsync(raw.fileno()); err.flush(); os.fsync(err.fileno())
    elapsed = time.perf_counter()-start
    save(out/'process.json', dict(exit_code=done.returncode, full_parent_s=elapsed, raw=info(out/'raw.cbor'), all_failures_initialization_and_slow_calls_retained=True, source_gate_pass=False, full_offline_goal_pass=False))
    assert all(info(Path(k)) == v for k, v in before.items()), 'PROTECTED_CHANGED'
    print(json.dumps(dict(exit_code=done.returncode, full_parent_s=elapsed)))


if __name__ == '__main__':
    raise SystemExit('STOP: fixed cold-oracle math74.616491ms>25ms; original670 run retained, no replay or parameter search')

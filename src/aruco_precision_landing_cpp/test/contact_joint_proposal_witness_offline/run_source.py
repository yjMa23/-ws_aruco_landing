"""One original194 execution; retain all outputs, initialization and slow frames."""
import argparse
import hashlib
import json
import lzma
import os
from pathlib import Path
import re
import shutil
import subprocess
import threading
import time


def info(path):
    h = hashlib.sha256()
    with path.open('rb') as source:
        for part in iter(lambda: source.read(1 << 20), b''):
            h.update(part)
    return dict(bytes=path.stat().st_size, sha256=h.hexdigest())


def save(path, data):
    with path.open('x') as out:
        json.dump(data, out, indent=2, allow_nan=False); out.write('\n'); out.flush(); os.fsync(out.fileno())


def main():
    p = argparse.ArgumentParser()
    for key in ('root', 'binary', 'output', 'evidence', 'prefix'):
        p.add_argument('--'+key, type=Path, required=True)
    p.add_argument('--proposals', action='store_true'); a = p.parse_args(); root, binary, output, evidence, prefix = [getattr(a, k).resolve() for k in ('root', 'binary', 'output', 'evidence', 'prefix')]
    original = root/'build/contact_current_state_capture_prefix_20261019'; frames = original/'inputs/frames.json'
    assert info(frames)['sha256'] == '1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade'
    for folder in (evidence, evidence/'isolated'):
        assert '100% tests passed' in (folder/'ctest_ready.log').read_text()
        py = (folder/'python_ready.log').read_text(); assert 'Ran 12 tests' in py and py.rstrip().endswith('OK')
    if a.proposals:
        baseline = json.loads((evidence/'baseline_identity.json').read_bytes()); assert baseline['pass_identity'] is True
    output.mkdir(parents=True, exist_ok=False); shutil.copytree(original/'inputs', output/'inputs')
    protected = {p.resolve() for p in Path(__file__).resolve().parent.rglob('*') if p.is_file() and '__pycache__' not in p.parts}
    protected.update((binary, frames, original/'native_raw.jsonl.xz', original/'independent_report.json'))
    protected.update(root/n for n in ('docs/reference/CONTACT_JOINT_PROPOSAL_WITNESS.md', 'docs/guides/CONTACT_JOINT_PROPOSAL_WITNESS_BUILD.md'))
    for dep in binary.parent.rglob('*.o.d'):
        protected.update(Path(x).resolve() for x in dep.read_text().replace('\\\n', ' ').split()[1:] if Path(x).is_file())
    protected.add(binary.parent/'CMakeCache.txt')
    protected.update(binary.parent.rglob('flags.make')); protected.update(binary.parent.rglob('link.txt'))
    env = dict(os.environ); env.update(LD_LIBRARY_PATH=str(prefix/'lib')+(':'+env['LD_LIBRARY_PATH'] if env.get('LD_LIBRARY_PATH') else ''), OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    linked = subprocess.run(['ldd', str(binary)], capture_output=True, text=True, check=True, env=env).stdout
    protected.update(Path(x).resolve() for x in re.findall(r'(/[^\s()]+)', linked) if Path(x).is_file())
    before = {str(x): info(x) for x in sorted(protected)}
    for x in protected:
        if x.is_relative_to(root/'src') or x.is_relative_to(root/'docs'):
            target = output/'frozen_source'/x.relative_to(root); target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(x, target)
        elif x.is_relative_to(binary.parent):
            target = output/'frozen_build_metadata'/x.relative_to(binary.parent); target.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(x, target)
    shutil.copy2(binary, output/'export_proposals'); command = [str(output/'export_proposals')]+([str(output/'proposals.jsonl')] if a.proposals else [])
    save(output/'before_execution.json', dict(files=before, command=command, linked=linked, environment={k: env[k] for k in ('LD_LIBRARY_PATH', 'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS')}, no_GT_or_control=True))
    start = time.perf_counter(); inputs = json.loads(frames.read_bytes()); errors = []; timing = []; frame_count = 0; summary = None; current = None
    with (output/'stderr.log').open('xb') as err:
        child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err, env=env)
        def feed():
            try:
                for f in inputs:
                    child.stdin.write((json.dumps(f, separators=(',', ':'), allow_nan=False)+'\n').encode())
                child.stdin.close()
            except BaseException as e:
                errors.append(repr(e))
        writer = threading.Thread(target=feed); writer.start()
        try:
            with lzma.open(output/'native_raw.jsonl.xz', 'xb', preset=1) as out:
                for line in child.stdout:
                    out.write(line); e = json.loads(line)
                    if e['record'] == 'frame':
                        assert e['id'] == frame_count; frame_count += 1; current = e
                    elif e['record'] == 'frame_timing':
                        assert current and e['id'] == current['id']; timing.append(dict(id=e['id'], ready=e['ready'], initialization=e['includes_initialization'], through_flush_s=e['through_frame_json_flush_s'], **{k: current[k] for k in ('parse_s', 'append_s', 'initialize_s', 'predict_s', 'continuous_s')}))
                    elif e['record'] == 'summary':
                        summary = e
        except BaseException as e:
            errors.append(repr(e)); child.terminate()
        finally:
            try:
                code = child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                child.kill(); code = child.wait(); errors.append('WAIT_TIMEOUT')
            writer.join(timeout=10); child.stdout.close(); err.flush(); os.fsync(err.fileno()); assert not writer.is_alive()
    for path in (output/'native_raw.jsonl.xz', output/'proposals.jsonl'):
        if path.exists():
            with path.open('rb') as stream:
                os.fsync(stream.fileno())
    elapsed = time.perf_counter()-start
    save(output/'process.json', dict(exit_code=code, frames=frame_count, timing_frames=len(timing), summary=summary, errors=errors, full_parent_s=elapsed,
        raw=info(output/'native_raw.jsonl.xz'), proposals=info(output/'proposals.jsonl') if a.proposals and (output/'proposals.jsonl').exists() else None,
        all_initialization_and_slow_frames_retained=True, source_gate_pass=False, full_offline_goal_pass=False))
    save(output/'timing.json', dict(samples=timing, deadline_misses=sum(x['through_flush_s'] > .05 for x in timing),
        timing_scope='per-frame through native stdout flush includes callback writes; parent also includes proposal final fsync/close, stdout compression and exit', actual_control_chain=False))
    assert all(info(Path(k)) == v for k, v in before.items()), 'PROTECTED_CHANGED'
    assert code == 0 and frame_count == len(timing) == 194 and summary['frames'] == 194 and not errors
    print(json.dumps(dict(exit_code=code, frames=frame_count, full_parent_s=elapsed, proposals=a.proposals)))


if __name__ == '__main__':
    raise SystemExit('STOP: fixed uniform-mean frame193 coverage188<248 and cost15.145288ms>10ms; original runs retained, no replay or parameter search')

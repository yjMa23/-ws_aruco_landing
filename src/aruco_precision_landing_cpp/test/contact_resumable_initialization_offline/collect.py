"""One default regression or one paced initialization run; all cycles retained."""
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
helper_path = Path(__file__).resolve().parent.parent/'contact_joint_proposal_witness_offline/run_source.py'
helper_spec = importlib.util.spec_from_file_location('source_receipt_helpers', helper_path)
receipt_helpers = importlib.util.module_from_spec(helper_spec); helper_spec.loader.exec_module(receipt_helpers)
info, save = receipt_helpers.info, receipt_helpers.save


def cache_file(binary, root):
    for folder in binary.parents:
        if not folder.is_relative_to(root):
            break
        if (folder/'CMakeCache.txt').is_file():
            return folder/'CMakeCache.txt'
    raise ValueError('BUILD_CACHE_MISSING')


def main():
    p = argparse.ArgumentParser()
    for k in ('root', 'binary', 'output', 'evidence', 'prefix'):
        p.add_argument('--'+k, type=Path, required=True)
    p.add_argument('--mode', choices=('legacy', 'paced'), required=True); a = p.parse_args()
    root, binary, out, evidence, prefix = [getattr(a, k).resolve() for k in ('root', 'binary', 'output', 'evidence', 'prefix')]
    original = root/'build/contact_current_state_capture_prefix_20261019'; source = original/'inputs/frames.json'
    assert info(source)['sha256'] == '1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade'
    for folder in (evidence, evidence/'isolated'):
        assert '100% tests passed' in (folder/'ctest_final_ready.log').read_text()
        assert 'Ran 22 tests' in (folder/'python_ready.log').read_text() and (folder/'python_ready.log').read_text().rstrip().endswith('OK')
    assert binary.name == ('export_proposals' if a.mode == 'legacy' else 'export_initialization')
    ready = json.loads((evidence/'readiness_before_execution.json').read_bytes())
    assert ready['gtests_per_tree'] == 125 and ready['binaries'][str(binary)] == info(binary)
    if a.mode == 'paced':
        assert json.loads((evidence/'default_identity.json').read_bytes())['pass_identity'] is True
    out.mkdir(parents=True, exist_ok=False); shutil.copytree(original/'inputs', out/'inputs')
    protected = {x.resolve() for x in Path(__file__).parent.rglob('*') if x.is_file() and '__pycache__' not in x.parts}
    protected.update((binary, source, Path(__file__).resolve().parent.parent/'contact_joint_proposal_witness_offline/run_source.py'))
    protected.update(root/x for x in ('docs/reference/CONTACT_RESUMABLE_INITIALIZATION.md','docs/guides/CONTACT_RESUMABLE_INITIALIZATION_BUILD.md'))
    for dep in binary.parent.rglob('*.o.d'):
        protected.update(Path(x).resolve() for x in dep.read_text().replace('\\\n',' ').split()[1:] if Path(x).is_file())
    protected.add(cache_file(binary, root)); protected.update(binary.parent.rglob('flags.make')); protected.update(binary.parent.rglob('link.txt'))
    env = dict(os.environ); env.update(LD_LIBRARY_PATH=str(prefix/'lib')+(':'+env['LD_LIBRARY_PATH'] if env.get('LD_LIBRARY_PATH') else ''), OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    linked = subprocess.run(['ldd', str(binary)], env=env, text=True, capture_output=True, check=True).stdout
    protected.update(Path(x).resolve() for x in re.findall(r'(/[^\s()]+)', linked) if Path(x).is_file()); before = {str(x): info(x) for x in sorted(protected)}
    for x in protected:
        if x.is_relative_to(root/'src') or x.is_relative_to(root/'docs'):
            dest = out/'frozen_source'/x.relative_to(root); dest.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(x, dest)
        elif x.is_relative_to(binary.parent):
            dest = out/'frozen_build_metadata'/x.relative_to(binary.parent); dest.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(x, dest)
    executable = out/binary.name; shutil.copy2(binary, executable)
    save(out/'before_execution.json', dict(files=before, command=[str(executable)], linked=linked, mode=a.mode,
         environment={k: env[k] for k in ('LD_LIBRARY_PATH','OMP_NUM_THREADS','OPENBLAS_NUM_THREADS')}, source_gate_pass=False))
    clock = lambda: time.clock_gettime_ns(time.CLOCK_MONOTONIC)
    start_ns = clock(); data = json.loads((out/'inputs/frames.json').read_bytes()); sends = []; received = []; errors = []; summary = None
    with (out/'stderr.log').open('xb') as err, (out/'attempted_input.jsonl').open('xb') as attempted:
        child = subprocess.Popen([str(executable)], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err, env=env)
        def timeout():
            if child.poll() is None:
                errors.append('PROCESS_TIMEOUT_25S'); child.kill()
        guard = threading.Timer(25., timeout); guard.start()
        def feed():
            try:
                for f in data:
                    scheduled = start_ns+f['id']*50_000_000 if a.mode == 'paced' else None
                    if a.mode == 'paced':
                        delay = (scheduled-clock())/1e9
                        if delay > 0:
                            time.sleep(delay)
                        sent = clock(); value = dict(frame=f, scheduled_ns=scheduled, send_start_ns=sent)
                    else:
                        sent = clock(); value = f
                    encoded = (json.dumps(value, separators=(',', ':'), allow_nan=False)+'\n').encode(); attempted.write(encoded); child.stdin.write(encoded); child.stdin.flush()
                    sends.append(dict(id=f['id'], scheduled_ns=scheduled, send_start_ns=sent, sent_complete_ns=clock(), bytes=len(encoded)))
                child.stdin.close()
            except Exception as exc:
                errors.append(repr(exc))
        writer = threading.Thread(target=feed); writer.start()
        target = out/('native_raw.jsonl.xz' if a.mode == 'legacy' else 'native_raw.jsonl')
        stream = lzma.open(target, 'xb', preset=1) if a.mode == 'legacy' else target.open('xb')
        with stream:
            for line in iter(child.stdout.readline, b''):
                arrival = clock(); stream.write(line)
                if b'"record":"initialization_frame"' in line:
                    value = json.loads(line); received.append(dict(id=value['id'], raw_receive_ns=arrival, received_complete_ns=clock()))
                elif b'"record":"initialization_summary"' in line or b'"record":"summary"' in line:
                    summary = json.loads(line)
        code = child.wait(timeout=10); writer.join(timeout=10); guard.cancel(); guard.join(); child.stdout.close(); err.flush(); os.fsync(err.fileno()); attempted.flush(); os.fsync(attempted.fileno())
    with target.open('rb') as stream:
        os.fsync(stream.fileno())
    elapsed_ns = clock()-start_ns
    save(out/'process.json', dict(exit_code=code, full_parent_ns=elapsed_ns, mode=a.mode, summary=summary, errors=errors, raw=info(target), attempted_input=info(out/'attempted_input.jsonl'),
         all_initialization_and_slow_frames_retained=True, source_gate_pass=False, full_offline_goal_pass=False))
    save(out/'clock_trace.json', dict(start_ns=start_ns, sends=sends, received=received, actual_paced_observations=a.mode == 'paced', actual_controller_chain=False))
    assert code == 0 and len(sends) == 194 and not errors and not writer.is_alive() and summary is not None
    assert all(info(Path(k)) == v for k, v in before.items()), 'PROTECTED_CHANGED'
    print(json.dumps(dict(mode=a.mode, exit_code=code, full_parent_ns=elapsed_ns, raw=info(target))))


if __name__ == '__main__':
    raise SystemExit('COMPLETE: original194 default regression and paced snapshot initialization already executed; use retained data/readers, do not replay this fixed protocol')

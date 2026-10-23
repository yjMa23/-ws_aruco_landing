"""Retain one fixed probe process, including timeout prefixes and outer IO cost."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1048576), b''):
            digest.update(block)
    return digest.hexdigest()


def save(path, value):
    with path.open('x') as output:
        json.dump(value, output, indent=2, allow_nan=False)
        output.write('\n')
        output.flush()
        os.fsync(output.fileno())


def run(binary, inputs, destination, mode, scope, timeout):
    # 从首次文件身份检查开始计时，包含输入读/解析、全部内核/失败、输出与父进程fsync。
    start = time.monotonic()
    destination.mkdir()
    argv = [str(binary), '--'+mode, '--'+scope]
    save(destination/'command.json', dict(argv=argv, input=str(inputs), input_sha256=sha(inputs),
         binary_sha256=sha(binary), timeout_s=timeout, cwd=str(Path.cwd()),
         environment={k: os.environ.get(k) for k in ('LD_LIBRARY_PATH', 'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS')}))
    timed_out, failure = False, None
    with inputs.open('rb') as source, (destination/'raw.jsonl').open('xb') as output, (destination/'stderr.txt').open('xb') as error:
        child = subprocess.Popen(argv, stdin=source, stdout=output, stderr=error)
        try:
            child.wait(timeout=timeout)
        except BaseException as caught:
            timed_out = isinstance(caught, subprocess.TimeoutExpired)
            failure = repr(caught)
            if child.poll() is None:
                child.kill()
            child.wait()
        for stored in (output, error):
            stored.flush()
            os.fsync(stored.fileno())
    outer_s = time.monotonic()-start
    receipt = dict(exit_code=child.returncode, timed_out=timed_out, failure=failure,
                   outer_s=outer_s, raw_sha256=sha(destination/'raw.jsonl'),
                   stderr_sha256=sha(destination/'stderr.txt'), H_s=0,
                   source_gate_pass=False, full_offline_goal_pass=False, adoptable=False,
                   timing='Includes input/executable SHA read, child startup/parse/all attempts/encode/flush/exit, parent wait/close/fsync; excludes this receipt and post-run output hashes. No polling deduction.')
    save(destination/'exit.json', receipt)
    print(json.dumps(receipt), flush=True)
    return 1 if failure else child.returncode


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--inputs', type=Path, required=True)
    parser.add_argument('--destination', type=Path, required=True)
    parser.add_argument('--mode', choices=('joint', 'control'), required=True)
    parser.add_argument('--scope', choices=('screen', 'battery'), required=True)
    parser.add_argument('--timeout', type=float, required=True)
    args = parser.parse_args()
    if not 0 < args.timeout <= 3600:
        parser.error('timeout must be positive and at most 3600 seconds')
    raise SystemExit(run(args.binary.resolve(), args.inputs.resolve(), args.destination.resolve(), args.mode, args.scope, args.timeout))

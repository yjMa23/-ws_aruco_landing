"""Exercise fixed251 EOF/input guards with no bootstrap or support calls.

Run only after the root task builds the driver. Every case retains its exact
input, output, stderr and command/exit receipt in a fresh output directory.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess
import time


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def write(path, data):
    with path.open('xb') as stream:
        stream.write(data);stream.flush();os.fsync(stream.fileno())


def save(path, value):
    write(path, (json.dumps(value, indent=2, allow_nan=False)+'\n').encode())


def frame(index, available=False):
    return dict(id=index, episode=0, tick=index, time=1000.+index*.05,
                available=int(available), recapture=0, values=[0.]*6, errors=[.01]*6)


def trajectory(data):
    """Read only framed trajectory JSON; no CBOR proof decoder or source import."""
    assert data[:8] == b'CPJCB001', 'original framed mode required'
    offset, result, proofs = 8, [], 0
    while offset < len(data):
        assert len(data)-offset >= 5, 'truncated header'
        tag, size = data[offset], int.from_bytes(data[offset+1:offset+5], 'little')
        assert tag in (0, 1) and 1 <= size <= 16*1024*1024
        offset += 5
        payload = data[offset:offset+size]
        assert len(payload) == size, 'truncated payload'
        offset += size
        if tag == 1:
            result.append(json.loads(payload))
        else:
            proofs += 1
    assert offset == len(data) and proofs == 0, 'no-observation/early guards must not invoke bootstrap or proofs'
    return result


def run_case(binary, run, name, inputs, success, expected_frames, reason=None):
    directory = run/name;directory.mkdir()
    raw = b''.join((json.dumps(item, separators=(',', ':'), allow_nan=True)+'\n').encode() for item in inputs)
    write(directory/'stdin.jsonl', raw)
    command = [str(binary), '--current-state-taylor-cbor-proof']
    env = dict(os.environ, CONTACT_COST_PROFILE=str(directory/'native_sidecar.json'))
    save(directory/'command.json', dict(argv=command, binary_sha256=sha(binary),
        input_sha256=sha(directory/'stdin.jsonl'), CONTACT_COST_PROFILE=env['CONTACT_COST_PROFILE'],
        environment={k: env.get(k) for k in ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'LD_LIBRARY_PATH')}))
    start = time.monotonic()
    try:
        result = subprocess.run(command, input=raw, capture_output=True, env=env, timeout=10)
    except subprocess.TimeoutExpired as error:
        write(directory/'stdout.bin', error.stdout or b'');write(directory/'stderr.txt', error.stderr or b'')
        save(directory/'exit.json', dict(timed_out=True, elapsed_s=time.monotonic()-start, pass_=False))
        raise
    write(directory/'stdout.bin', result.stdout);write(directory/'stderr.txt', result.stderr)
    # Save the actual exit before validating it, so an assertion preserves failure.
    save(directory/'exit.json', dict(exit_code=result.returncode, elapsed_s=time.monotonic()-start,
        stdout_sha256=sha(directory/'stdout.bin'), stderr_sha256=sha(directory/'stderr.txt')))
    records = trajectory(result.stdout)
    frames = [item for item in records if item['record'] == 'frame']
    timings = [item for item in records if item['record'] == 'frame_timing']
    summaries = [item for item in records if item['record'] == 'summary']
    assert len(frames) == len(timings) == expected_frames, 'failure must occur at intended input/EOF boundary'
    assert [item['id'] for item in frames] == [item['id'] for item in timings] == list(range(expected_frames))
    assert all(item['ready'] is False and item['H_s'] == 0 for item in frames)
    assert all(item['H_s'] == 0 for item in timings)
    if success:
        assert result.returncode == 0 and len(summaries) == 1
        summary = summaries[0]
        assert summary['frames'] == 251 and summary['ready_frames'] == 0
        assert summary['axis_bootstraps'] == summary['yaw_recaptures'] == 0
        assert summary['H_s'] == 0 and summary['full_source_gate_pass'] is False
    else:
        assert result.returncode > 0 and not summaries, 'expected controlled rejection, not success or signal'
        assert result.stderr, 'failure reason must be retained'
        if reason:
            assert reason in result.stderr.decode(errors='replace'), 'wrong early rejection reason'
    report = dict(name=name, pass_=True, frames=expected_frames, expected_success=success,
                  exit_code=result.returncode, no_bootstrap_or_support=True)
    save(directory/'checked.json', report)
    return report


def main(binary, run):
    assert binary.is_file()
    run.mkdir(parents=True, exist_ok=False)
    digest = sha(binary)
    cases = []
    for size in (250, 251, 252):
        cases.append(('unavailable_'+str(size), [frame(i) for i in range(size)], size == 251, min(size, 251), None))
    cases.append(('unordered', [frame(0), frame(2)], False, 1, 'stream frame identity'))
    bad = frame(1, True);bad['values'][2] = float('nan')
    cases.append(('nonfinite_observation', [frame(0, True), bad], False, 1, None))
    duplicate = frame(1, True);duplicate['time'] = 1000.
    cases.append(('duplicate_sample_clock', [frame(0, True), duplicate], False, 1, 'noncausal sample time'))
    bad = frame(0);bad['recapture'] = 1
    cases.append(('recapture_without_observation', [bad], False, 0, 'recapture without sample'))
    results = [run_case(binary, run, *case) for case in cases]
    assert sha(binary) == digest, 'driver changed during tests'
    save(run/'report.json', dict(pass_=True, cases=results, binary_sha256=digest,
        no_bootstrap_or_support=True, no_GT_read=True, H_s=0, source_gate_pass=False, full_offline_goal_pass=False))
    print(json.dumps(dict(pass_=True, cases=len(results), no_bootstrap_or_support=True)), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--run', type=Path, required=True)
    arguments = parser.parse_args()
    main(arguments.binary.resolve(), arguments.run.resolve())

"""Toy-only CLI guards; never manufacture a complete real 120-query screen.

Every support in the sole partial-prefix fixture has q=0, so these tests invoke
neither QR nor LP. A transport timeout is a killed incomplete input, not a source
50 ms qualification. Exact inputs, outputs and process receipts are retained.
"""
import argparse
import hashlib
import json
import os
from pathlib import Path
import struct
import subprocess
import time


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def store(path, data):
    with path.open('xb') as output:
        output.write(data)
        output.flush()
        os.fsync(output.fileno())


def save(path, value):
    store(path, (json.dumps(value, indent=2, allow_nan=False)+'\n').encode())


def toy():
    """One affine, zero-direction case; never six fake real model cases."""
    a, b = [1., 0., -1., 0.], [1., 1.]
    digest = hashlib.sha256(struct.pack('=6d', *(a+b))).hexdigest()
    return dict(record='joint_case', id=0, kind='state_193', frame_id=193,
                key=[0, 0, 0, 0], samples=171, rhs_revision=0, row_count=2,
                origin=1009.65, current_time=1009.65, model_reference=1000.,
                spec=dict(reference=1000., first=1000.), candidate=None,
                matrix_sha256=digest, problem=dict(columns=2, a=a, b=b),
                model_index=0, queries=[dict(id=i, q=[0., 0.]) for i in range(20)])


def summary():
    return dict(record='battery_preparation_summary', cases=6, queries=120, phase_cases=0)


def case(binary, run, name, records, reason=None, prefix=False, args=('--joint', '--screen')):
    directory = run/name
    directory.mkdir()
    data = records if isinstance(records, bytes) else b''.join(
        (json.dumps(x, separators=(',', ':'), allow_nan=True)+'\n').encode() for x in records)
    store(directory/'stdin.jsonl', data)
    argv = [str(binary), *args]
    save(directory/'command.json', dict(argv=argv, binary_sha256=sha(binary),
         stdin_sha256=sha(directory/'stdin.jsonl'),
         environment={k: os.environ.get(k) for k in ('LD_LIBRARY_PATH', 'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS')}))
    start = time.monotonic()
    try:
        result = subprocess.run(argv, input=data, capture_output=True, timeout=10)
    except subprocess.TimeoutExpired as error:
        store(directory/'stdout.jsonl', error.stdout or b'')
        store(directory/'stderr.txt', error.stderr or b'')
        save(directory/'exit.json', dict(timed_out=True, wall_s=time.monotonic()-start))
        raise
    store(directory/'stdout.jsonl', result.stdout)
    store(directory/'stderr.txt', result.stderr)
    save(directory/'exit.json', dict(exit_code=result.returncode, wall_s=time.monotonic()-start,
         stdout_sha256=sha(directory/'stdout.jsonl'), stderr_sha256=sha(directory/'stderr.txt')))
    actual = [json.loads(line) for line in result.stdout.splitlines()]
    assert result.returncode == 2 and actual[-1]['record'] == 'joint_rejection', name
    assert all(x['H_s'] == 0 and x['adoptable'] is False for x in actual), name
    assert not any(x['record'] == 'joint_summary' for x in actual), name
    if reason:
        assert reason in actual[-1]['reason'], (name, actual[-1])
    outputs = [x for x in actual if x['record'] == 'joint_result']
    assert len(outputs) == int(prefix), (name, actual)
    if prefix:
        assert len(outputs[0]['supports']) == 20
        assert all(x['reason'] == 'ZERO_DIRECTION' and x['valid'] for x in outputs[0]['supports'])
        assert outputs[0]['phase'] is None and outputs[0]['source_gate_pass'] is False
    checked = dict(name=name, pass_=True, prefix_cases=len(outputs), no_QR_or_LP=True)
    save(directory/'checked.json', checked)
    return checked


def timeout_case(binary, run):
    """An unclosed input cannot yield a completion or any adoptable output."""
    directory = run/'transport_timeout'
    directory.mkdir()
    argv = [str(binary), '--joint', '--screen']
    save(directory/'command.json', dict(argv=argv, binary_sha256=sha(binary),
         timeout_s=.05, stdin='open empty pipe; no input record sent'))
    start = time.monotonic()
    child = subprocess.Popen(argv, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.PIPE)
    expired = False
    try:
        try:
            child.wait(timeout=.05)
        except subprocess.TimeoutExpired:
            expired = True
        assert expired, 'incomplete open input must not complete'
    finally:
        if child.poll() is None:
            child.kill()
        out, err = child.communicate(timeout=10)
        store(directory/'stdout.jsonl', out)
        store(directory/'stderr.txt', err)
        save(directory/'exit.json', dict(exit_code=child.returncode, timed_out=expired,
             wall_s=time.monotonic()-start, source_deadline_test=False))
    records = [json.loads(line) for line in out.splitlines()]
    assert not any(x['record'] == 'joint_summary' or x['adoptable'] for x in records)
    return dict(name='transport_timeout', pass_=True, no_QR_or_LP=True, source_deadline_test=False)


def main(binary, run):
    run.mkdir(parents=True, exist_ok=False)
    digest = sha(binary)
    checks = []
    checks.append(case(binary, run, 'empty', [], 'INCOMPLETE_BATTERY'))
    checks.append(case(binary, run, 'bad_mode', [], 'BAD_MODE', args=('--bad', '--screen')))
    checks.append(case(binary, run, 'bad_scope', [], 'BAD_SCOPE', args=('--joint', '--bad')))
    checks.append(case(binary, run, 'missing_argument', [], 'USE_MODE_AND_SCOPE', args=('--joint',)))
    checks.append(case(binary, run, 'wrong_record', [dict(record='unknown')], 'CASE_RECORD'))
    checks.append(case(binary, run, 'malformed_json', b'{\n'))
    checks.append(case(binary, run, 'summary_without_cases', [summary()], 'INCOMPLETE_BATTERY'))
    checks.append(case(binary, run, 'trailing_after_summary', [summary(), summary()], 'TRAILING_INPUT'))
    bad = summary();bad['queries'] = 119
    checks.append(case(binary, run, 'wrong_summary_count', [bad], 'INTEGER_RANGE'))
    bad = summary();bad['cases'] = 6.0
    checks.append(case(binary, run, 'fractional_summary_integer', [bad], 'INTEGER_TYPE'))
    for field in ('id', 'frame_id', 'samples', 'rhs_revision', 'row_count', 'model_index'):
        bad = toy();bad[field] = float(bad[field])
        checks.append(case(binary, run, 'noninteger_'+field, [bad], 'INTEGER_TYPE'))
    bad = toy();bad['problem']['columns'] = 2.0
    checks.append(case(binary, run, 'noninteger_columns', [bad], 'INTEGER_TYPE'))
    bad = toy();bad['key'][1] = .1
    checks.append(case(binary, run, 'noninteger_key', [bad], 'INTEGER_TYPE'))
    for field in ('origin', 'current_time', 'model_reference'):
        bad = toy();bad[field] -= .05
        checks.append(case(binary, run, 'wrong_'+field, [bad], 'CASE_CLOCK'))
    bad = toy();bad['spec']['reference'] = bad['model_reference'] = 999.
    checks.append(case(binary, run, 'shifted_reference', [bad], 'CASE_CLOCK'))
    bad = toy();bad['spec']['first'] = 999.
    checks.append(case(binary, run, 'shifted_first', [bad], 'CASE_CLOCK'))
    bad = toy();bad['kind'] = 'state_100'
    checks.append(case(binary, run, 'kind_frame_mismatch', [bad], args=('--joint', '--battery')))
    bad = toy();bad['id'] = 1
    checks.append(case(binary, run, 'unordered_case_id', [bad], 'INTEGER_RANGE'))
    bad = toy();bad['queries'][1]['id'] = 0
    checks.append(case(binary, run, 'duplicate_query_id', [bad], 'INTEGER_RANGE'))
    bad = toy();bad['queries'][0]['id'] = .1
    checks.append(case(binary, run, 'noninteger_query_id', [bad], 'INTEGER_TYPE'))
    for label, change in (
            ('nonfinite_matrix', lambda x: x['problem']['a'].__setitem__(0, float('nan'))),
            ('nonfinite_direction', lambda x: x['queries'][0]['q'].__setitem__(0, float('inf'))),
            ('matrix_shape', lambda x: x['problem']['a'].pop()),
            ('matrix_digest', lambda x: x.__setitem__('matrix_sha256', '0'*64)),
            ('direction_shape', lambda x: x['queries'][0].__setitem__('q', [0.])),
            ('missing_direction', lambda x: x['queries'].pop()),
            ('unexpected_candidate', lambda x: x.__setitem__('candidate', {}))):
        bad = toy();change(bad)
        checks.append(case(binary, run, label, [bad]))
    checks.append(case(binary, run, 'partial_zero_prefix', [toy()], 'INCOMPLETE_BATTERY', prefix=True))
    bad = toy();bad['id'] = 0
    checks.append(case(binary, run, 'duplicate_case_after_prefix', [toy(), bad], 'INTEGER_RANGE', prefix=True))
    checks.append(timeout_case(binary, run))
    assert sha(binary) == digest, 'binary changed during toy guards'
    save(run/'report.json', dict(pass_=True, cases=checks, binary_sha256=digest,
         test_sha256=sha(Path(__file__)), real_screen_or_battery_run=False,
         all_toy_objectives_zero=True, no_QR_or_LP=True, H_s=0,
         source_gate_pass=False, full_offline_goal_pass=False))
    print(json.dumps(dict(pass_=True, cases=len(checks), no_QR_or_LP=True)), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--binary', type=Path, required=True)
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    main(args.binary.resolve(), args.run.resolve())

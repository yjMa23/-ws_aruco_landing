"""Consume qualified complete support once, then reuse frozen range/geometry."""
import argparse
import ast
import hashlib
import json
import lzma
import math
from pathlib import Path
import subprocess
import sys
import time
from run_direction import ROOT, OLD, load, records, save
from probe import range_requests, write_requests


def sha(path):
    value = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1048576), b''):
            value.update(block)
    return value.hexdigest()


def aggregate(records, contexts, domains):
    leaves = {c['index']: c['axis'] for c in contexts}
    expected = {(leaf, d, b, s, k) for leaf in leaves for d in range(3)
                for b in range(len(domains)) for s in (1, -1) for k in range(8)}
    groups, seen = {}, set()
    for number, record in enumerate(records):
        c = record['context']
        identity = (c['leaf'], c['derivative'], c['branch'], c['sign'], c['control'])
        assert record['id'] == number and identity in expected and identity not in seen
        assert leaves[c['leaf']] == c['axis'] and record['result']['valid'] and record['result']['status'] == 0
        value = record['upper']
        assert type(value) in (int, float) and math.isfinite(value)
        seen.add(identity)
        key = (c['axis'], c['derivative'], c['branch'], c['sign'])
        item = groups.setdefault(key, dict(axis=key[0], derivative=key[1], branch=key[2], sign=key[3],
                                          controls=[-math.inf]*8, owners=[-1]*8))
        if value > item['controls'][c['control']]:
            item['controls'][c['control']] = value
            item['owners'][c['control']] = c['leaf']
    assert seen == expected, 'incomplete physical leaf/control coverage'
    return [groups[key] for key in sorted(groups)]


def native(run, name, binary, expected):
    started = time.monotonic()
    source = run / (name+'_requests.jsonl.xz')
    digest = sha(binary)
    save(run / (name+'_command.json'), dict(argv=[str(binary)], input_sha256=sha(source), binary_sha256=digest))
    with lzma.open(source, 'rb') as data:
        result = subprocess.run([str(binary)], input=data.read(), capture_output=True)
    with (run / (name+'_stderr.txt')).open('xb') as target:
        target.write(result.stderr)
    target = run / (name+'_native.jsonl.xz')
    with lzma.open(target, 'xb', preset=1) as output:
        output.write(result.stdout)
    count = len(result.stdout.splitlines())
    save(run / (name+'_native_receipt.json'), dict(exit_code=result.returncode, records=count,
         expected_records=expected, raw_sha256=sha(target), raw_bytes=target.stat().st_size,
         binary_sha256=digest, input_sha256=sha(source), elapsed_s=time.monotonic()-started,
         not_source_or_controller_timing=True))
    assert result.returncode == 0 and count == expected and result.stdout.endswith(b'\n')
    assert sha(binary) == digest, 'binary changed during execution'


def geometry_binary():
    command = load(OLD / 'geometry_actual.command.json')['argv']
    wrapper = ROOT / command[1]
    tree = ast.parse(wrapper.read_text())
    values = [node.value.args[0].value for node in tree.body if isinstance(node, ast.Assign)
              and any(isinstance(t, ast.Name) and t.id == 'binary' for t in node.targets)
              and isinstance(node.value, ast.Call) and isinstance(node.value.func, ast.Name)
              and node.value.func.id == 'Path' and isinstance(node.value.args[0], ast.Constant)]
    assert len(values) == 1
    binary = Path(values[0])
    assert sha(binary) == load(OLD / 'geometry_execution_protocol.json')['binary_sha256']
    return binary, wrapper


def main(run):
    started = time.monotonic()
    report = load(run / 'certified_complete_independent_report.json')
    assert report['pass_math'] is True and report['queries'] == 39600, 'complete independent support gate required'
    protocol = load(OLD / 'protocol_before_implementation.json')
    kernel = ROOT / protocol['kernel_binary']
    proof = kernel.parents[1] / 'independent_report.json'
    assert sha(kernel) == protocol['kernel_binary_sha256']
    assert sha(proof) == protocol['kernel_math_sha256'] and load(proof)['pass_math'] is True
    binary, wrapper = geometry_binary()
    helper = Path(__file__).resolve().parents[1] / 'contact_bernstein_probe_offline/finish_geometry.py'
    inputs = [run/'certified_complete_raw.jsonl.xz', run/'certified_complete_independent_report.json',
              OLD/'snapshot.json.xz', OLD/'leaf_contexts.json.xz', OLD/'protocol_before_implementation.json',
              proof, helper, wrapper, Path(__file__).resolve()]
    save(run/'windows_protocol_before_execution.json', dict(sha256={str(p): sha(p) for p in inputs},
         kernel_binary=str(kernel), kernel_binary_sha256=sha(kernel),
         geometry_binary=str(binary), geometry_binary_sha256=sha(binary), no_GT_read=True, H_s=0))
    contexts = load(OLD/'leaf_contexts.json.xz')
    assert len(contexts) == 275
    controls = aggregate(records(run/'certified_complete_raw.jsonl.xz'), contexts, protocol['analysis_domains'])
    assert len(controls) == 108
    save(run/'aggregate_controls.json.xz', controls)
    with (OLD/'snapshot.json.xz').open('rb') as source, (run/'snapshot.json.xz').open('xb') as target:
        target.write(source.read())
    count = write_requests(run/'range_requests.jsonl.xz',
                           range_requests(load(run/'snapshot.json.xz'), controls, protocol['analysis_domains']))
    save(run/'range_construction_receipt.json', dict(records=count, input_sha256=sha(run/'range_requests.jsonl.xz'),
         elapsed_s=time.monotonic()-started, GT_read=False, offline_construction_not_source_or_adoption_timing=True))
    native(run, 'range', kernel, count)
    command = [sys.executable, str(helper), '--run', str(run)]
    save(run/'finish_geometry_command.json', dict(argv=command, helper_sha256=sha(helper)))
    before = time.monotonic()
    result = subprocess.run(command, capture_output=True)
    for name, data in [('stdout', result.stdout), ('stderr', result.stderr)]:
        with (run/('finish_geometry_'+name+'.txt')).open('xb') as target:
            target.write(data)
    save(run/'finish_geometry_receipt.json', dict(exit_code=result.returncode, elapsed_s=time.monotonic()-before))
    assert result.returncode == 0, 'continuous intersection/geometry construction failed'
    native(run, 'geometry', binary, 3)
    first = next(records(run/'geometry_native.jsonl.xz'))
    assert first['variant'] == 'original_taylor' and first['cells'] == load(run/'snapshot.json.xz')['continuous']['cells']
    save(run/'original_geometry_literal_regression.json', dict(pass_=True, cells=200))
    save(run/'windows_execution.json', dict(records=39600, groups=108, range_records=count, variants=3,
         full_prepare_aggregate_range_geometry_encoding_wall_s=time.monotonic()-started,
         no_GT_read=True, H_s=0, full_source_gate_pass=False, full_offline_goal_pass=False))
    print('WINDOW_GEOMETRY_PRODUCED_INDEPENDENT_READER_REQUIRED', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    main(parser.parse_args().run.resolve())

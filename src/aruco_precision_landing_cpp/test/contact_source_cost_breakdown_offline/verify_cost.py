"""Independent literal stream and complete cost-ledger checks; no source execution.

The original journal reader is the only reused code.  The producer, generator,
collector and solver are never imported.  Passing this diagnostic is not a
source deadline, adoption, controller or landing qualification.
"""
import argparse
import collections
import csv
from fractions import Fraction
import hashlib
import json
import lzma
import math
from pathlib import Path
import re
import time
import types

ROOT = Path(__file__).resolve().parents[4]
DURATION_KEYS = frozenset('append_s backend_whole_s basis_s build_s cache_s certify_s continuous_s '
    'envelope_construct_s initialize_s input_tree_refinement_support_nominal_json_flush_s parse_s '
    'pivot_s predict_s prepare_s refined_build_s scan_s solve_s through_frame_json_flush_s total_s whole_s'.split())
TOKEN = re.compile(rb'("(?:'+b'|'.join(k.encode() for k in sorted(DURATION_KEYS))+rb')":)'
                   rb'(-?[0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?)')
PREFIX_RECORDS = 42101
PREFIX_SHA = 'f994b4903208db9d32c7f668c35c95a6117e5f96d6b0956487473095f2574835'
SUMMARY = dict(record='summary', frames=251, ready_frames=121, axis_bootstraps=7,
               yaw_recaptures=1, H_s=0, full_source_gate_pass=False, not_actual_control_or_plant=True)
PARENT_PHASES = ('read_wait', 'compression_write', 'trajectory_parse', 'snapshot',
                 'reserve_check', 'final_close', 'final_fsync', 'wait_join')
SIDE_FIELDS = {'schema', 'enabled', 'complete', 'frames', 'summary', 'H_s',
               'source_gate_pass', 'full_offline_goal_pass'}
FRAME_FIELDS = {'id', 'episode', 'tick', 'origin', 'ready', 'includes_initialization',
                'complete', 'whole_ns', 'nodes'}
NODE_FIELDS = {'id', 'parent', 'name', 'calls', 'inclusive_ns', 'children_ns',
               'exclusive_ns', 'counters', 'legacy_metrics'}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as source:
        for block in iter(lambda: source.read(1048576), b''):
            value.update(block)
    return value.hexdigest()


def pairs(items):
    value = {}
    for key, child in items:
        require(key not in value, 'duplicate JSON field: '+key)
        value[key] = child
    return value


def parse(data):
    return json.loads(data, object_pairs_hook=pairs,
                      parse_constant=lambda value: require(False, 'nonfinite JSON: '+value))


def load(path):
    with opened(path) as source:
        return parse(source.read())


def opened(path):
    return lzma.open(path, 'rb') if str(path).endswith('.xz') else Path(path).open('rb')


def number(value, label):
    require(type(value) in (int, float) and math.isfinite(value) and value >= 0,
            'nonfinite/negative/nonnumeric '+label)
    return Fraction(value)


def uint(value, label):
    require(type(value) is int and 0 <= value <= 2**64-1, 'invalid integer '+label)
    return value


def durations(value, path='$'):
    """Validate every whitelisted duration without erasing any other field."""
    if isinstance(value, dict):
        for key, child in value.items():
            if key in DURATION_KEYS:
                number(child, path+'.'+key)
            durations(child, path+'.'+key)
    elif isinstance(value, list):
        for index, child in enumerate(value):
            durations(child, path+'['+str(index)+']')
    elif isinstance(value, float):
        require(math.isfinite(value), 'nonfinite JSON number at '+path)


def normalize(line):
    require(isinstance(line, bytes) and line.endswith(b'\n'), 'missing complete decoded line')
    value = parse(line)
    require(isinstance(value, dict) and isinstance(value.get('record'), str), 'journal record object required')
    durations(value)
    return TOKEN.sub(rb'\1#', line), value


def lines(path):
    with opened(path) as source:
        yield from source


def prefix(path, expected_records=PREFIX_RECORDS):
    count = 0
    for line in lines(path):
        _, value = normalize(line)
        count += 1
        yield line
        if value.get('record') == 'frame_timing' and value.get('id') == 250:
            require(count == expected_records, 'original prefix record count differs')
            return
    raise ValueError('original prefix ends before frame_timing250')


def compare_streams(original, control, profile, expected_records=PREFIX_RECORDS,
                    expected_sha=PREFIX_SHA):
    """Compare original tokens, not parsed numeric equality or a *_s wildcard."""
    streams = [iter(prefix(original, expected_records)), iter(lines(control)), iter(lines(profile))]
    hashes = [hashlib.sha256() for _ in streams]
    frames, clocks, counts = [], [], collections.Counter()
    frame_counts = [collections.Counter() for _ in range(251)]
    for index, reference in enumerate(streams[0]):
        values = []
        normalized = []
        for which, line in enumerate([reference, next(streams[1], b''), next(streams[2], b'')]):
            literal, value = normalize(line)
            hashes[which].update(literal)
            normalized.append(literal)
            values.append(value)
        require(normalized[0] == normalized[1], 'original/control first token difference at record '+str(index))
        require(normalized[1] == normalized[2], 'control/profile first token difference at record '+str(index))
        kind = values[1]['record']
        require(kind != 'summary', 'early summary in fixed prefix')
        counts[kind] += 1
        if kind == 'frame':
            frames.append(values[1:])
        elif kind == 'frame_timing':
            clocks.append(values[1:])
        event = values[1]
        if kind == 'persistent_axis_initialized':
            target = frame_counts[uint(event['frame_id'], 'initialization frame')]
            require(len(event['extra_support_counters']) == 3, 'initialization support counters missing')
            for key, count in zip(('axis_calls', 'axis_cached', 'axis_backend_calls'), event['extra_support_counters']):
                target[key] += uint(count, key)
            target['axis_constructs'] += 1
        elif kind == 'rhs_event':
            target = frame_counts[uint(event['frame_id'], 'RHS frame')]
            target['rhs_batches'] += 1
            target['rhs_changed_rows'] += uint(event['changed_rows'], 'changed RHS rows')
        elif kind == 'bootstrap_node' and event['kind'] == 'RETAINED':
            frame_counts[uint(event['frame_id'], 'bootstrap frame')]['prime_attempts'] += len(event['supports'])
    require(sum(counts.values()) == expected_records, 'fixed prefix count differs')
    require(all(h.hexdigest() == expected_sha for h in hashes), 'frozen normalized prefix SHA differs')
    final = [normalize(next(streams[i], b'')) for i in (1, 2)]
    require(final[0][0] == final[1][0] and final[0][1] == SUMMARY
            and all(type(final[0][1][k]) is type(value) for k, value in SUMMARY.items()), 'fixed251 summary differs')
    require(all(next(streams[i], None) is None for i in (1, 2)), 'extra records after fixed251 summary')
    require(counts['setup'] == 1 and len(frames) == len(clocks) == 251, 'missing/extra frame or timing')
    for index, (frame_pair, clock_pair) in enumerate(zip(frames, clocks)):
        for frame, clock in zip(frame_pair, clock_pair):
            require(type(frame['id']) is int and frame['id'] == frame['tick'] == index
                    and frame['episode'] == 0 and clock['id'] == index, 'frame/timing identity differs')
            require(type(frame['ready']) is bool and frame['ready'] == clock['ready'], 'ready identity differs')
            require(type(clock['includes_initialization']) is bool
                    and clock['includes_initialization'] == (index in (100, 250)), 'initialization sample omitted/changed')
            require(frame['proof_snapshot'] is (index == 100), 'original proof cadence changed')
            require(frame['recapture'] is (index == 247), 'original recapture identity changed')
            number(frame['origin'], 'observation origin')
        if index:
            require(frames[index-1][0]['origin'] < frame_pair[0]['origin'], 'noncausal frame clock')
        for axis in frame_pair[0].get('axes', []):
            for key, source_key in (('axis_calls', 'calls'), ('axis_cached', 'cached'), ('axis_backend_calls', 'backend_calls')):
                frame_counts[index][key] += uint(axis.get(source_key, 0), source_key)
        frame_counts[index]['axis_predicts'] = sum(a.get('reason') != 'YAW_REACQUIRE' for a in frame_pair[0].get('axes', []))
    require(sum(p[0]['ready'] for p in frames) == 121, 'fixed ready count differs')
    return dict(records=expected_records+1, record_counts=dict(counts), normalized_prefix_sha256=expected_sha,
                duration_keys=sorted(DURATION_KEYS), frames=frames, clocks=clocks, frame_counts=frame_counts)


def journal_reader():
    path = ROOT/'build/contact_lossless_proof_source_20261019/frozen_source/repo/src/aruco_precision_landing_cpp/test/contact_prediction_journal_offline/independent_journal.py'
    require(sha(path) == '4b5c27c1485762ca91a7c7791e5e72ab30d7d6267619aa63dc3c3b98408d77a6', 'qualified independent journal reader differs')
    # Compile the frozen source without an import loader: verification must not
    # create or refresh bytecode files inside preserved historical evidence.
    module = types.ModuleType('qualified_cost_journal_reader')
    module.__file__ = str(path)
    exec(compile(path.read_bytes(), str(path), 'exec'), module.__dict__)
    return module


def frozen_metadata(run, reader):
    theory_path = run/'theory_before_implementation.json'
    require(sha(theory_path) == 'fc0732c785054d18871cb0385ccc05bd90ea98f37636e0bad9349ad60838ee12', 'implementation-before-theory receipt differs')
    theory = load(theory_path)
    erratum_path, amendment_path = run/'erratum_before_execution.json', run/'scope_clock_amendment.json'
    erratum, amendment = load(erratum_path), load(amendment_path)
    require(sha(erratum_path) == '524b5a19a245841cd3813a50d20b05230f936c0fe132bdf8bf70e8afd986f6c8'
            and erratum['previous_receipt'] == sha(theory_path)
            and erratum['new_theory_sha256'] == 'e11c6eb2a528396eb7d00e5dca4f40e0649e093a81b6ef645edcedd8d71753be', 'twenty-key count erratum differs')
    manifest_path = run/'generation_manifest.json'
    manifest = load(manifest_path)
    require(sha(manifest_path) == amendment['generation_manifest_sha256'] == 'd344a7d802eea7d68c4e81a0dc572c52f9af70ef9a6d91a62067ae034466c884', 'frozen generation manifest differs')
    require(amendment['old_header_sha256'] == manifest['profile_header_sha256']
            == '40040fb5ac45a0cfaf6af35727b330dc8110b6d2bdf03801dbc28a29cd3d3746'
            and amendment['new_header_sha256'] == 'ad94bc3a76bd3e75d2446ca3a06197c0b813f997792c7178c795737680448ed0'
            and sha(ROOT/amendment['backup_path']) == amendment['old_header_sha256'], 'explicit scope-clock amendment differs')
    require(manifest['theory_receipt_sha256'] == sha(theory_path)
            and manifest['erratum_sha256'] == sha(erratum_path)
            and manifest['no_original_files_modified'] is True, 'generation provenance differs')
    for name, digest in theory['theory_and_build'].items():
        require(sha(ROOT/name) == (erratum['new_theory_sha256'] if name == 'docs/theory/CONTACT_SOURCE_COST_BREAKDOWN.md' else digest), 'frozen contract differs: '+name)
    for name, digest in theory['frozen_source_files'].items():
        require(sha(ROOT/name) == digest, 'historical frozen source changed: '+name)
    generated = Path(manifest['output']).resolve()
    require(generated.is_relative_to(run.resolve()), 'generated source is outside this isolated run')
    for name, digests in manifest['files'].items():
        require(sha(Path(manifest['source'])/name) == digests['original_sha256']
                and sha(generated/name) == digests['generated_sha256'], 'generated/original source differs: '+name)
    require(sha(generated/'contact_source_cost_breakdown_offline/profile.hpp') == amendment['new_header_sha256'], 'actual isolated profile header differs')
    for key in ('scope_catalog', 'counter_catalog', 'legacy_catalog'):
        require(isinstance(manifest[key], list) and manifest[key] == sorted(set(manifest[key]))
                and all(isinstance(v, str) and v for v in manifest[key]), 'invalid fixed instrumentation catalog')
    original_inputs = ROOT/'build/contact_lossless_proof_source_20261019/inputs/frames.json'
    require(sha(original_inputs) == theory['input_sha256'] == '658647d5600a9eaa2eb9bd4fcce577280bd896348e3bbe628bbeabf0fa09128e', 'original observation input differs')
    inputs = load(run/'inputs/frames.json')
    reader.exact(load(original_inputs)[:251], inputs)
    require(theory['frames'] == 251 and theory['records'] == PREFIX_RECORDS
            and theory['prefix_normalized_sha256'] == PREFIX_SHA, 'frozen prefix contract differs')
    return manifest, dict(theory_sha256=sha(theory_path), erratum_sha256=sha(erratum_path),
        generation_manifest_sha256=sha(manifest_path), scope_clock_amendment_sha256=sha(amendment_path),
        observation_prefix_sha256=sha(run/'inputs/frames.json'))


def check_wire(wire, decoded, reader):
    counts = collections.Counter()
    payload_bytes = 0
    per_frame = [collections.Counter() for _ in range(251)]
    outside = collections.Counter()
    with opened(wire) as source, opened(decoded) as text:
        for index, (tag, payload, value) in enumerate(reader.records(source)):
            line = text.readline()
            require(line.endswith(b'\n'), 'missing decoded wire record '+str(index))
            if tag == 1:
                require(payload == line[:-1], 'trajectory wire bytes differ at '+str(index))
            reader.exact(value, reader.load_json(line))
            counts['trajectory_packets' if tag == 1 else 'proof_packets'] += 1
            counts['records'] += 1
            payload_bytes += len(payload)
            frame_id = value.get('id') if value['record'] in ('frame', 'frame_timing') else value.get('frame_id')
            target = outside if frame_id is None else per_frame[uint(frame_id, 'wire frame')]
            target['journal_packets'] += 1
            target['journal_trajectory_packets' if tag == 1 else 'journal_proof_packets'] += 1
            target['journal_payload_bytes'] += len(payload)
            target['journal_header_bytes'] += 5
        require(not text.read(1), 'decoded stream has extra records')
    return dict(counts, payload_bytes=payload_bytes, header_bytes=8+5*counts['records'],
                per_frame=[dict(v) for v in per_frame], outside_frames=dict(outside))


def check_profile(side, frames, clocks, enabled, catalog=None, expected_counts=None, packet_counts=None):
    require(set(side) == SIDE_FIELDS and side['schema'] == 'contact_cost_tree_v1', 'unknown/missing profile field/schema')
    require(side['enabled'] is enabled and side['complete'] is True and side['H_s'] == 0
            and side['source_gate_pass'] is False and side['full_offline_goal_pass'] is False, 'profile scope/incomplete stream')
    expected_summary = {k: SUMMARY[k] for k in ('frames', 'ready_frames', 'axis_bootstraps', 'yaw_recaptures')}
    require(side['summary'] == expected_summary or side['summary'] == SUMMARY, 'profile summary differs')
    require(len(side['frames']) == len(frames) == len(clocks) == 251, 'missing/extra profile frame')
    exclusive, counters, legacy = collections.Counter(), collections.Counter(), collections.Counter()
    samples = []
    for i, (sample, frame, clock) in enumerate(zip(side['frames'], frames, clocks)):
        require(set(sample) == FRAME_FIELDS and sample['complete'] is True, 'unknown/incomplete profile frame')
        for key in ('id', 'episode', 'tick', 'origin', 'ready'):
            require(type(sample[key]) is type(frame[key]) and sample[key] == frame[key], 'profile frame identity differs: '+key)
        require(sample['id'] == i and sample['includes_initialization'] is clock['includes_initialization'], 'profile initialization identity differs')
        whole = uint(sample['whole_ns'], 'frame whole_ns')
        require(Fraction(whole, 10**9) >= number(clock['through_frame_json_flush_s'], 'native frame duration'), 'profile omits old frame duration/flush')
        nodes = sample['nodes']
        require(isinstance(nodes, list) and nodes and (enabled or len(nodes) == 1), 'profile tree missing/off tree changed')
        child_sums, siblings = collections.Counter(), set()
        frame_counters, scope_calls = collections.Counter(), collections.Counter()
        for n, node in enumerate(nodes):
            require(set(node) == NODE_FIELDS and type(node['id']) is int and node['id'] == n, 'unknown/unordered profile node')
            parent = node['parent']
            require(type(parent) is int and ((n == 0 and parent == -1) or (n > 0 and 0 <= parent < n)), 'invalid tree parent/cycle')
            require(isinstance(node['name'], str) and node['name'] and (parent, node['name']) not in siblings, 'duplicate/invalid sibling name')
            if catalog is not None:
                require(node['name'] == 'frame' or node['name'] in catalog['scope_catalog'], 'unknown profile scope name')
            siblings.add((parent, node['name']))
            require(uint(node['calls'], 'scope calls') > 0, 'scope with zero calls')
            scope_calls[node['name']] += node['calls']
            inclusive, children, residual = (uint(node[k], k) for k in ('inclusive_ns', 'children_ns', 'exclusive_ns'))
            require(inclusive == children+residual, 'inclusive/children/exclusive accounting differs')
            if n == 0:
                require(node['name'] == 'frame' and node['calls'] == 1 and inclusive == whole, 'invalid complete frame root')
            else:
                child_sums[parent] += inclusive
            require(isinstance(node['counters'], dict) and isinstance(node['legacy_metrics'], dict), 'invalid counter/metric object')
            if not enabled:
                require(not node['counters'] and not node['legacy_metrics'], 'disabled profile has detailed metrics')
            for name, count in node['counters'].items():
                require(isinstance(name, str) and name, 'invalid counter name')
                if catalog is not None:
                    require(name in catalog['counter_catalog'], 'unknown profile counter name')
                counters[name] += uint(count, 'counter '+name)
                frame_counters[name] += count
            for name, metric in node['legacy_metrics'].items():
                if catalog is not None:
                    require(name in catalog['legacy_catalog'], 'unknown profile legacy metric name')
                require(set(metric) == {'calls', 'total_s', 'label'} and metric['label'] == 'nested_legacy_not_additive', 'legacy metric must be nested/nonadditive')
                require(uint(metric['calls'], 'legacy metric calls') > 0, 'empty legacy metric')
                legacy[name] += number(metric['total_s'], 'legacy '+name)
            exclusive[node['name']] += residual
        require(all(node['children_ns'] == child_sums[n] for n, node in enumerate(nodes)), 'tree direct-child sum differs/double counted')
        if enabled and catalog is not None:
            for name in ('driver.parse_validate_reset', 'driver.append', 'driver.initialize', 'driver.predict',
                         'driver.frame_pack', 'driver.frame_publish', 'driver.timing_publish'):
                require(scope_calls[name] == 1, 'missing/duplicated fixed frame stage: '+name)
            require(scope_calls['continuous.total'] == int(sample['ready']), 'continuous frame coverage differs')
        if enabled and expected_counts is not None:
            expected = expected_counts[i]
            for key in ('axis_calls', 'axis_cached', 'axis_backend_calls', 'rhs_batches', 'rhs_changed_rows', 'prime_attempts'):
                require(frame_counters[key] == expected[key], 'original/profile call counter differs: '+key+' frame '+str(i))
            require(scope_calls['axis.construct'] == expected['axis_constructs']
                    and scope_calls['axis.predict'] == expected['axis_predicts'], 'axis initialization/predict scope count differs')
            require(frame_counters['axis_calls'] == frame_counters['slot_calls']
                    and frame_counters['axis_cached'] == frame_counters['slot_cached']
                    and frame_counters['axis_backend_calls'] == frame_counters['slot_backend_calls']
                    and frame_counters['slot_calls'] == frame_counters['slot_cached']+frame_counters['slot_fallback'],
                    'support/cache/backend counter identity differs')
            require(scope_calls['queryslot.prime'] == frame_counters['prime_attempts'], 'prime scope/counter identity differs')
        if enabled and packet_counts is not None:
            for key in ('journal_packets', 'journal_trajectory_packets', 'journal_proof_packets', 'journal_payload_bytes', 'journal_header_bytes'):
                require(frame_counters[key] == packet_counts[i].get(key, 0), 'native journal byte/packet counter differs: '+key)
            require(frame_counters['journal_flushes'] == 2 and scope_calls['journal.flush'] == 2, 'frame/timing flush coverage differs')
        samples.append(dict(id=i, whole_ns=whole, ready=sample['ready'], includes_initialization=sample['includes_initialization']))
    return dict(samples=samples, exclusive_ns_by_name=dict(exclusive), counters=dict(counters),
                legacy_nested_seconds={k: float(v) for k, v in legacy.items()},
                legacy_metrics_are_not_added_to_exclusive=True)


def stats(values):
    require(values and all(type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in values), 'invalid cost sample')
    ordered = sorted(values)
    def quantile(p):
        location = (len(ordered)-1)*p
        i = int(location)
        return ordered[i]+(ordered[min(i+1, len(ordered)-1)]-ordered[i])*(location-i)
    return dict(samples=len(values), mean_s=math.fsum(values)/len(values), P95_s=quantile(.95),
                P99_s=quantile(.99), maximum_s=max(values), deadline_50ms_misses=sum(v > .05 for v in values))


def sample_report(samples):
    groups = dict(all=list(range(251)), cold_initialize=[100], target193=[193],
                  long_loss=list(range(200, 247)), recapture=list(range(247, 251)))
    return dict(groups={name: stats([samples[i] for i in ids]) for name, ids in groups.items()},
                all_samples_s=samples, over50ms=[dict(id=i, wall_s=v) for i, v in enumerate(samples) if v > .05])


def check_profile_io(path, profile_path):
    value = load(path)
    fields = {'schema', 'profile_bytes', 'encode_ns', 'open_ns', 'write_ns', 'fsync_ns',
              'close_ns', 'through_profile_close_ns', 'receipt_own_output_in_external_wall_only'}
    require(set(value) == fields and value['schema'] == 'contact_cost_io_v1'
            and value['receipt_own_output_in_external_wall_only'] is True, 'profile IO receipt differs')
    require(value['profile_bytes'] == Path(profile_path).stat().st_size, 'profile sidecar bytes differ')
    measured = [uint(value[k], k) for k in ('encode_ns', 'open_ns', 'write_ns', 'fsync_ns', 'close_ns')]
    require(sum(measured) == uint(value['through_profile_close_ns'], 'profile close wall'), 'profile IO accounting differs')
    return value


def check_parent(parent, outer):
    require(set(parent) == {'exclusive_phases_ns', 'measured_parent_wall_ns', 'exclusive_residual_ns',
        'concurrent_feeder_wall_ns', 'rule', 'frames', 'H_s', 'source_gate_pass', 'full_offline_goal_pass'}, 'unknown/missing parent cost field')
    require(set(parent['exclusive_phases_ns']) == set(PARENT_PHASES), 'unknown/missing parent exclusive phase')
    phases = {k: uint(v, k) for k, v in parent['exclusive_phases_ns'].items()}
    wall, residual, feeder = (uint(parent[k], k) for k in ('measured_parent_wall_ns', 'exclusive_residual_ns', 'concurrent_feeder_wall_ns'))
    require(sum(phases.values())+residual == wall and feeder <= wall, 'parent exclusive accounting/feeder containment differs')
    require(parent['frames'] == 251 and parent['H_s'] == 0 and parent['source_gate_pass'] is False
            and parent['full_offline_goal_pass'] is False, 'parent cost scope differs')
    require(set(outer) == {'command', 'exit_code', 'start_monotonic_ns', 'end_monotonic_ns', 'outer_wall_ns',
        'scope', 'collector_sha256', 'H_s', 'source_gate_pass', 'full_offline_goal_pass'}, 'unknown/missing outer receipt field')
    start, end, whole = (uint(outer[k], k) for k in ('start_monotonic_ns', 'end_monotonic_ns', 'outer_wall_ns'))
    require(end-start == whole and whole >= wall and outer['exit_code'] == 0, 'outer wall/exit differs')
    require(outer['H_s'] == 0 and outer['source_gate_pass'] is False and outer['full_offline_goal_pass'] is False, 'outer source scope differs')
    return dict(parent=parent, outer=outer, overlapping_wall_and_CPU_are_not_added=True)


def check_timing(path, frames, clocks, parent):
    with Path(path).open(newline='') as source:
        rows = list(csv.DictReader(source))
    fields = {'id', 'episode', 'tick', 'ready', 'includes_initialization', 'whole_native_through_frame_flush_s',
        'parent_timing_processed_elapsed_s', 'parent_inter_timing_processed_s', 'parse_s', 'append_s',
        'initialize_s', 'predict_s', 'continuous_s'} | {'parent_'+k+'_ns' for k in PARENT_PHASES}
    require(len(rows) == 251 and all(set(row) == fields for row in rows), 'missing/extra timing CSV row/field')
    previous, totals = Fraction(0), collections.Counter()
    native, inter = [], []
    for i, (row, frame, clock) in enumerate(zip(rows, frames, clocks)):
        require([row[k] for k in ('id', 'episode', 'tick')] == [str(i), '0', str(i)]
                and row['ready'] == str(frame['ready']) and row['includes_initialization'] == str(clock['includes_initialization']), 'timing CSV identity differs')
        for key in ('parse_s', 'append_s', 'initialize_s', 'predict_s', 'continuous_s'):
            require(number(float(row[key]), key) == number(frame[key], key), 'timing CSV phase differs: '+key)
        require(number(float(row['whole_native_through_frame_flush_s']), 'native frame') == number(clock['through_frame_json_flush_s'], 'native frame'), 'timing CSV native duration differs')
        elapsed = number(float(row['parent_timing_processed_elapsed_s']), 'parent elapsed')
        step = number(float(row['parent_inter_timing_processed_s']), 'parent inter-frame')
        # Both fields come from differences of the same binary64 monotonic
        # samples; allow only their independently bounded two rounding ulps.
        tolerance = Fraction(math.ulp(float(elapsed)) + math.ulp(float(step)) + math.ulp(float(previous)))
        require(elapsed >= previous and abs(elapsed-previous-step) <= tolerance, 'parent inter-frame timing does not telescope')
        previous = elapsed
        for key in PARENT_PHASES:
            value = int(row['parent_'+key+'_ns'])
            require(str(value) == row['parent_'+key+'_ns'], 'noninteger parent per-frame duration')
            totals[key] += uint(value, key)
        native.append(float(clock['through_frame_json_flush_s']))
        inter.append(float(step))
    require(all(totals[k] <= parent['exclusive_phases_ns'][k] for k in PARENT_PHASES), 'per-frame parent phase exceeds complete ledger')
    return dict(native=sample_report(native), parent_inter_processed=sample_report(inter),
                parent_per_frame_phase_ns=dict(totals), parent_tail_phase_ns={k: parent['exclusive_phases_ns'][k]-totals[k] for k in PARENT_PHASES})


def verify_run(run, original):
    start = time.monotonic()
    reader = journal_reader()
    catalog, frozen = frozen_metadata(run, reader)
    compared = compare_streams(original, run/'control/decoded.jsonl.xz', run/'profile/decoded.jsonl.xz')
    result = dict(pass_diagnostic=False, normalized_prefix_sha256=compared['normalized_prefix_sha256'],
                  records=compared['records'], duration_keys=compared['duration_keys'], variants={},
                  frozen_provenance=frozen,
                  no_source_or_solver_execution=True, H_s=0, source_gate_pass=False,
                  full_offline_goal_pass=False, actual_adoption_or_contact_qualified=False,
                  endpoint_3850_online_cost_included=False)
    for which, name in enumerate(('control', 'profile')):
        folder = run/name
        frames, clocks = [v[which] for v in compared['frames']], [v[which] for v in compared['clocks']]
        protocol = load(folder/'protocol_before_execution.json')
        require(protocol['frames'] == 251 and protocol['inputs_sha256'] == sha(run/'inputs/frames.json')
                and Path(protocol['inputs']).resolve() == (run/'inputs/frames.json').resolve()
                and sha(Path(protocol['binary'])) == protocol['binary_sha256'], 'variant executable/input protocol differs')
        wire = check_wire(folder/'native_wire.bin.xz', folder/'decoded.jsonl.xz', reader)
        wrapper = load(folder/'native_wrapper.json')
        require(all(wrapper[k] == wire[k] for k in ('records', 'proof_packets', 'trajectory_packets', 'payload_bytes', 'header_bytes'))
                and wire['records'] == PREFIX_RECORDS+1 and wire['trajectory_packets'] == 504
                and wrapper['frames'] == 251
                and wrapper['native_summary'] == SUMMARY and wrapper['exit_code'] == 0
                and not wrapper['writer_errors'] and wrapper['reader_exception'] is None, 'native wrapper packet/summary/exit differs')
        require(wrapper['raw_sha256'] == sha(folder/'native_wire.bin.xz')
                and wrapper['raw_bytes'] == (folder/'native_wire.bin.xz').stat().st_size, 'complete raw wire SHA/bytes differ')
        for key in ('wrapper_whole_through_close_and_fsync_s', 'parent_process_cpu_s', 'child_user_cpu_s', 'child_system_cpu_s'):
            number(wrapper[key], key)
        require(wrapper['H_s'] == 0 and wrapper['source_gate_pass'] is False and wrapper['full_offline_goal_pass'] is False and wrapper['GT_read'] is False, 'native wrapper scope overclaim')
        parent, outer = load(folder/'parent_cost.json'), load(folder/'outer_receipt.json')
        complete = check_parent(parent, outer)
        require(outer['collector_sha256'] == sha(Path(__file__).parent/'collect_cost.py'), 'actual collector source differs')
        profile = check_profile(load(folder/'profile.json'), frames, clocks, name == 'profile', catalog,
                                compared['frame_counts'], wire['per_frame'])
        io = check_profile_io(folder/'profile.json.io.json', folder/'profile.json')
        require(sum(v['whole_ns'] for v in profile['samples'])+io['through_profile_close_ns'] <= parent['measured_parent_wall_ns'], 'complete child/profile output exceeds parent wall')
        timing = check_timing(folder/'timing_samples.csv', frames, clocks, parent)
        result['variants'][name] = dict(wire=wire, tree=profile, profile_io=io, complete_wall=complete,
            costs=timing, complete_native_profile_frame=sample_report([v['whole_ns']/1e9 for v in profile['samples']]))
    control, profile = (result['variants'][k] for k in ('control', 'profile'))
    result.update(pass_diagnostic=True, profile_overhead_comparison_only={
        'control_outer_wall_ns': control['complete_wall']['outer']['outer_wall_ns'],
        'profile_outer_wall_ns': profile['complete_wall']['outer']['outer_wall_ns'],
        'paired_complete_frame_delta_ns': [b['whole_ns']-a['whole_ns'] for a, b in zip(control['tree']['samples'], profile['tree']['samples'])],
        'not_subtracted_from_any_source_cost': True}, independent_wall_s=time.monotonic()-start,
        source_clock_exclusions=['observation upstream', 'alignment', 'window/owner/NMPC', 'actual command adoption', 'plant/contact', '3850 online endpoint supports'])
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True, type=Path)
    parser.add_argument('--original-decoded', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    try:
        report = verify_run(args.run.resolve(), args.original_decoded.resolve())
    except (ValueError, KeyError, TypeError, AssertionError, OSError, json.JSONDecodeError) as error:
        report = dict(pass_diagnostic=False, reason=str(error), error_type=type(error).__name__,
                      H_s=0, source_gate_pass=False, full_offline_goal_pass=False)
    with args.output.open('x') as target:
        json.dump(report, target, indent=2, allow_nan=False)
        target.write('\n')
    print(json.dumps({k: report[k] for k in ('pass_diagnostic', 'source_gate_pass', 'full_offline_goal_pass')}), flush=True)
    raise SystemExit(0 if report['pass_diagnostic'] else 1)


if __name__ == '__main__':
    main()

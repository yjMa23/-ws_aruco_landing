"""Read-only full-row/certificate and paired literal audit; never invokes a solver."""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import importlib.util
import json
import lzma
import math
from pathlib import Path
import sys


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    value = importlib.util.module_from_spec(spec); original = list(sys.path)
    try:
        spec.loader.exec_module(value)
    finally:
        sys.path[:] = original
    return value


HERE = Path(__file__).resolve().parent
old = module('batch_original_physical_reader', HERE.parent/'contact_persistent_forest_offline/verify_stream.py')
KEYS = 'append_s backend_whole_s basis_s build_s cache_s certify_s continuous_s envelope_construct_s initialize_s input_tree_refinement_support_nominal_json_flush_s parse_s pivot_s predict_s prepare_s refined_build_s scan_s solve_s through_frame_json_flush_s total_s whole_s'.split()


def need(ok, why):
    if not ok:
        raise ValueError(why)


def number(x):
    need(type(x) in (int, float) and math.isfinite(x), 'FINITE_NUMBER'); return F(x)


def canonical(x):
    if isinstance(x, dict):
        return {k: canonical(v) for k, v in x.items() if k not in KEYS}
    if isinstance(x, list):
        return list(map(canonical, x))
    return x


def literal(x):
    return json.dumps(canonical(x), separators=(',', ':'), sort_keys=True, allow_nan=False).encode()


def same(a, b):
    need(literal(a) == literal(b), 'LITERAL_IDENTITY')


def timing(summary, process):
    need(summary['models'] == summary['bulk_append_calls'] == 275 and summary['samples_pending'] == 78 and summary['new_physical_rows'] == 42900, 'TIMING_FULL_COVERAGE')
    for key in ('initialization_s', 'append_s', 'prediction_s', 'continuous_s'):
        need(len(summary[key]) == 2 and all(number(v) >= 0 for v in summary[key]), 'ALL_PAIRED_TIMINGS')
    need(number(process['full_parent_s']) >= number(summary['before_summary_s']) >= sum((number(v) for v in summary['append_s']), F(0)), 'WHOLE_PARENT_NOT_KERNEL')
    need(summary['H_s'] == 0 and summary['source_gate_pass'] is summary['adoptable'] is summary['full_offline_goal_pass'] is False, 'NO_TIMING_ADOPTION')
    append_ms = [float(number(x)*1000) for x in summary['append_s']]
    return dict(pass_bulk_append_25ms=append_ms[1] <= 25., stop_fixed_serial_batch=append_ms[1] > 25., append_ms=append_ms)


def intervals(cells):
    runs = []
    for c in cells:
        if c['inside_original_task'] and c['ideal_cell_sufficient']:
            if runs and runs[-1][1] == c['start']:
                runs[-1][1] = c['end']
            else:
                runs.append([c['start'], c['end']])
    return runs


def certificate(r, c, counts):
    for key in ('bound', 'sparse_bound'):
        number(r[key])
    need(len(r['q']) == len(c['spec']['scale']) and len(r['weights']) == len(r['rows']), 'CERTIFICATE_SHAPE')
    for x in r['q']+r['weights']:
        number(x)
    need(all(type(i) is int and i in c['pool'] for i in r['rows']), 'CURRENT_ROWS')
    for k in ('backend_attempted', 'used_backend', 'cached'):
        need(type(r[k]) is bool, 'QUERY_FLAG')
    if r['backend_attempted']:
        b = r['backend']; need(type(b['valid']) is bool and type(b['status']) is int, 'BACKEND_STATUS')
        for x in b['dual']:
            number(x)
        need(len(b['dual']) == c['m0']+2*(len(c['row_caps'])-c['init']), 'COMPLETE_BACKEND_DUAL')
        if b['valid']:
            number(b['bound'])
    old.support(r, c, counts)


def full_rows(e, c, history, counts):
    n = len(c['spec']['scale']); p = e['problem']; N = e['samples']
    need(type(N) is int and N in (93, 171) and type(e['rhs_revision']) is int and e['rhs_revision'] == c['rhs_revision'], 'CURRENT_VERSION')
    need(type(p['columns']) is int and p['columns'] == n and len(p['a']) == n*len(p['b']) and len(p['b']) == c['m0']+2*n+2*(N-93), 'COMPLETE_MATRIX')
    need(type(e['coefficients']) is bool and type(e['queries_accepted']) is bool and e['queries_accepted'], 'ORIGINAL_QUERY_ACCEPTED')
    same(e['spec'], dict(c['spec'], amplitude=c['cap']))
    for v in p['a']+p['b']:
        number(v)
    # 旧读者逐行重建prior/观测/派生面/稳定box，使用独立80位Taylor余项。
    check = copy.deepcopy(c); check['pool'] = {}; check['pool_revision'] = {}
    fake = dict(episode=0, axis=e['axis'], leaf=e['leaf'], rhs_revision=c['rhs_revision'],
                initial_rows=c['m0'], samples=N, row_caps=c['row_caps']+[c['cap']]*(N-len(c['row_caps'])),
                extra_a=c['extra_a'], extra_b=c['extra_b'], spec=e['spec'],
                product_bounds=c.get('product_bounds'), row_pool=[dict(id=i, a=p['a'][i*n:(i+1)*n], b=b) for i, b in enumerate(p['b'])])
    old.check_pool(fake, check, history, counts)
    for r in e['results']:
        certificate(r, check, counts)
    need(len(e['results']) == (4 if e['coefficients'] else 6), 'ALL_SUPPORTS')


def verify(root, actual):
    source = actual/'frames.json'
    need(old.sha(source) == '1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade', 'ORIGINAL194')
    frames = json.loads(source.read_bytes()); hist, _ = old.histories(frames)
    battery = root/'build/contact_primal_stream_20261023/inputs/battery.jsonl'
    need(old.sha(battery) == '6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12', 'ORIGINAL_BATTERY')
    snapshots = {}
    with battery.open() as stream:
        for line in stream:
            e = json.loads(line)
            if e.get('kind') == 'state_100':
                snapshots[(e['key'][1], e['key'][3])] = e
    need(len(snapshots) == 275, 'ORIGINAL275')
    original = root/'build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'
    need(old.sha(original) == '7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971', 'ORIGINAL_CAPTURE')
    expected = [[] for _ in range(6)]; metadata = ('frame_id', 'tick', 'episode', 'axis_generation', 'observed_clock')
    with lzma.open(original, 'rt') as stream:
        for line in stream:
            e = json.loads(line)
            if e['record'] in ('setup', 'frame', 'frame_timing', 'summary'):
                continue
            if e['frame_id'] > 100:
                break
            if e['frame_id'] == 100:
                expected[e['axis']].append({k: v for k, v in e.items() if k not in metadata})
                if e['record'] == 'persistent_axis_initialized' and e['axis'] == 5:
                    break
    counts = {k: 0 for k in ('physical_rows', 'support_certificates', 'consumed_dense_backend_certificates', 'raw_invalid_backend_records', 'cap_updates', 'rhs_updates', 'rhs_updated_rows', 'rhs_refresh_rows', 'product_initializations', 'product_support_updates', 'product_only_updates', 'continuous_derivative_intervals', 'continuous_snapshots')}
    contexts = {}; initial_events = {(m, a): 0 for m in (0, 1) for a in range(6)}
    digests = {(m, a): hashlib.sha256() for m in (0, 1) for a in range(6)}; models = {}; axes = [{}, {}]; continuous = {}; summary = None
    with lzma.open(actual/'native_raw.jsonl.xz', 'rt') as stream:
        for line in stream:
            e = json.loads(line); kind = e['record']
            if kind == 'summary':
                need(summary is None, 'ONE_SUMMARY'); summary = e; continue
            need(summary is None, 'SUMMARY_LAST'); mode = e['mode']; need(type(mode) is int and mode in (0, 1), 'MODE')
            if kind == 'continuous':
                need(mode not in continuous, 'ONE_CONTINUOUS'); continuous[mode] = e['value']; continue
            axis = e['axis']; need(type(axis) is int and axis in range(6), 'AXIS')
            if kind == 'axis':
                need(axis not in axes[mode] and e['pending_samples'] == 78 and e['append_api_calls'] == (78 if mode == 0 else 1), 'ALL_PENDING_APPENDS')
                need(e['bulk_leaf_appends'] is None if mode == 0 else e['bulk_leaf_appends'] == len(e['result']['retained']), 'BULK_LEAF_CALLS')
                axes[mode][axis] = e['result']; continue
            if kind == 'model':
                key = (axis, e['leaf']); c = contexts[(mode, *key)]; stage = e['stage']; need(stage in ('snapshot', 'final'), 'STAGE')
                need(e['observed'] == (1005. if stage == 'snapshot' else 1009.65) and e['samples'] == (93 if stage == 'snapshot' else 171), 'OBSERVATION_CLOCK')
                full_rows(e, c, hist[(0, axis, 0)], counts); identity = (stage, *key, e['coefficients']); need((mode, *identity) not in models, 'UNIQUE_MODEL')
                value = {k: v for k, v in e.items() if k != 'mode'}; models[(mode, *identity)] = value
                if mode == 1:
                    same(models[(0, *identity)], value)
                if stage == 'snapshot':
                    old_case = snapshots[key]
                    for k in ('problem', 'spec', 'samples', 'rhs_revision'):
                        same(e[k], old_case[k])
                elif e['coefficients'] or not e['spec']['harmonic']:
                    snap = models[(mode, 'snapshot', *key, False)]; n = e['problem']['columns']; m = len(snap['problem']['b'])
                    same(e['problem']['a'][:m*n], snap['problem']['a']); same(e['problem']['b'][:m], snap['problem']['b'])
                continue
            need(kind == 'event', 'RECORD_KIND'); event = e['payload']; digests[(mode, axis)].update(literal(dict(stage=e['stage'], payload=event))+b'\n'); tag = event['record']
            pos = initial_events[(mode, axis)]
            if pos < len(expected[axis]):
                same(event, expected[axis][pos]); initial_events[(mode, axis)] += 1
            if tag == 'bootstrap_node':
                if event['kind'] == 'RETAINED':
                    s = dict(event['spec'], amplitude=event['cap']); key = (mode, axis, event['id']); need(key not in contexts, 'UNIQUE_LEAF')
                    contexts[key] = dict(spec=s, cap=event['cap'], init=93, m0=(12 if s['harmonic'] else 0)+186+len(event['extra_b']), extra_a=event['extra_a'], extra_b=event['extra_b'], row_caps=[event['cap']]*93,
                        pool={}, cache={}, versioned_rhs=True, rhs_revision=0, pool_revision={}, pending_rhs=False, product_expected=s['harmonic'], product_start=None, initial_ranges=event.get('ranges'))
            elif tag == 'product_bounds_initialized':
                old.initialize_products(event, contexts[(mode, axis, event['leaf'])], counts)
            elif tag == 'rhs_event':
                old.apply_rhs_event(event, contexts[(mode, axis, event['leaf'])], counts)
            elif tag in ('cap_event', 'product_support_event', 'current_query_proof', 'support_failure', 'phase_event'):
                c = contexts[(mode, axis, event['leaf'])]; old.check_pool(event, c, hist[(0, axis, 0)], counts)
                for r in event['supports']:
                    certificate(r, c, counts)
                if tag in ('cap_event', 'product_support_event'):
                    old.coefficient_event(event, c, counts)
                else:
                    need(tag == 'current_query_proof', 'NO_HIDDEN_FAILURE_OR_PRUNE')
    need(summary is not None and summary['models'] == summary['bulk_append_calls'] == 275 and summary['samples_initial'] == 93 and summary['samples_pending'] == 78 and summary['new_physical_rows'] == 42900, 'FULL_COVERAGE')
    need(summary['H_s'] == 0 and summary['source_gate_pass'] is summary['adoptable'] is summary['full_offline_goal_pass'] is False, 'NO_ADOPTION')
    expected_models = 2*(550+sum(c['spec']['harmonic'] for c in snapshots.values()))
    need(len(contexts) == 550 and len(models) == expected_models and all(initial_events[(m, a)] == len(expected[a]) for m in (0, 1) for a in range(6)), 'ALL_SNAPSHOT_AND_FINAL_MODELS')
    for axis in range(6):
        need(digests[(0, axis)].digest() == digests[(1, axis)].digest(), 'ALL_EVENT_IDENTITY'); same(axes[0][axis], axes[1][axis])
    need(len(continuous) == 2, 'BOTH_CONTINUOUS'); same(continuous[0], continuous[1])
    for mode in (0, 1):
        old.check_continuous(dict(axes=[axes[mode][a] for a in range(6)], origin=1009.65, continuous=continuous[mode]), counts)
    process = json.loads((actual/'process.json').read_bytes()); need(process['exit_code'] == 0 and not process['errors'] and process['summary'] == summary and process['raw_sha256'] == old.sha(actual/'native_raw.jsonl.xz'), 'REAL_PROCESS')
    runs = intervals(continuous[0]['cells'])
    return dict(pass_math=True, pass_literal_identity=True, **timing(summary, process),
        initialization_s=summary['initialization_s'], prediction_s=summary['prediction_s'], continuous_s=summary['continuous_s'], full_parent_s=process['full_parent_s'],
        models=275, captured_model_contexts=len(models), new_physical_rows=42900, native_leaf_append_calls=[275*78, 275], counts=counts, continuous=continuous[0],
        ideal_continuous_intervals_s=runs, longest_after_hypothetical_50ms_s=max((max(0., b-max(a, .05)) for a, b in runs), default=0.),
        timing_scope='paired offline benchmark; includes both actual initializations, all support/envelope/encoding/output/fsync/exit; no publication/handover/adoption clock',
        source_gate_pass=False, adoptable=False, full_offline_goal_pass=False)


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    for key in ('root', 'actual', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); result = verify(a.root.resolve(), a.actual.resolve())
    old.save(a.output, result); print(json.dumps({k: v for k, v in result.items() if k != 'continuous'}, sort_keys=True))

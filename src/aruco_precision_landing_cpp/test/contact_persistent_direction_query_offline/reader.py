"""Bind actual causal prefix/current P, map original duals, and audit all proofs."""
import argparse
import copy
import importlib.util
import json
import lzma
from pathlib import Path
import sys


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path); value = importlib.util.module_from_spec(spec); before = list(sys.path)
    try:
        spec.loader.exec_module(value)
    finally:
        sys.path[:] = before
    return value


HERE = Path(__file__).resolve().parent
paired = module('persistent_query_literal_helpers', HERE.parent/'contact_batch_observation_offline/reader.py')
old = module('persistent_query_original_fraction', HERE.parent/'contact_demand_witness_offline/reader.py')
integer = module('persistent_query_original_integer', HERE.parent/'contact_demand_witness_offline/integer_reader.py')
wire = module('persistent_query_diagnostic_wire', HERE/'diagnostic_wire.py')
need, number = paired.need, paired.number


def directions(source):
    groups = []
    for g in source['groups']:
        queries = [{k: copy.deepcopy(q[k]) for k in ('leaf', 'revision', 'q', 'constant_exact', 'constant_interval')} for q in g['queries']]
        groups.append(dict(axis=g['axis'], cohort=g['cohort'], context=g['context'], members=g['members'], queries=queries))
    return dict(generation=source['generation'], observed=source['observed'], now=source['now'], deadline=source['deadline'],
        models=[dict(id=m['id'], axis=m['axis'], leaf=m['key'][3], revision=m['revision']) for m in source['models']], groups=groups)


def normalize_upper(source, record):
    out = copy.deepcopy(record); m = source['models'][record['leaf']]; n = m['problem']['columns']; rows = len(m['problem']['b'])
    physical = record['physical_rows']; initial = record['initial_rows']; need(type(initial) is type(physical) is int and physical == rows-2*n and initial == physical-156, 'ACTUAL_PHYSICAL_ROW_IDENTITY')
    p = m['problem']
    for k in range(n):
        for sign, j in ((1, 0), (-1, 1)):
            i = initial+2*k+j
            need(p['a'][i*n:(i+1)*n] == [float(sign if t == k else 0) for t in range(n)] and p['b'][i] == 1., 'ACTUAL_STABLE_UNIT_BOX')
    raw = out['raw']; need(all(type(i) is int and 0 <= i < rows for i in raw['rows']), 'ORIGINAL_SPARSE_STABLE_INDICES')
    if raw['backend_attempted']:
        dual = raw['backend']['dual']; need(len(dual) == physical, 'ORIGINAL_NATIVE_PHYSICAL_DUAL')
        list(map(number, dual)); mapped = [0.]*rows
        for i, v in enumerate(dual):
            mapped[i if i < initial else i+2*n] = v
        raw['backend']['dual'] = mapped
    return out


def records(path):
    with (lzma.open(path, 'rb') if path.suffix == '.xz' else path.open('rb')) as stream:
        while True:
            size = stream.read(8)
            if not size:
                break
            need(len(size) == 8, 'CBOR_PREFIX'); n = int.from_bytes(size, 'little'); need(0 < n <= 16*1024*1024, 'CBOR_FRAME_SIZE'); data = stream.read(n); need(len(data) == n, 'CBOR_BODY'); yield wire.decode(data)


def timing_gate(summary):
    need(number(summary['math_ms']) >= number(summary['kernel_ms']) >= 0 and number(summary['prefix_s']) >= 0, 'FULL_TRANSACTION_COST')
    need(summary['source_gate_pass'] is summary['full_offline_goal_pass'] is False, 'NO_SOURCE_FROM_COMPONENT')
    return summary['math_ms'] <= 25.


def verify(root, actual):
    reference = root/'build/contact_row_cone_support_20261024/incremental_actual/input.json'
    need(paired.old.sha(reference) == '02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f', 'ORIGINAL_FULL_P_AND_FIXED_L'); source = json.loads(reference.read_bytes())
    need(paired.old.sha(actual/'frames.json') == '1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade', 'ORIGINAL_OBSERVATIONS')
    supplied = json.loads((actual/'directions.json').read_bytes()); need(paired.literal(supplied) == paired.literal(directions(source)), 'NO_ARCHIVED_PROBLEM_POINT_DUAL_OWNER_IN_PRODUCER')
    prefix = root/'build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'; need(paired.old.sha(prefix) == '7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971', 'ORIGINAL_PREFIX')
    def original_records():
        with lzma.open(prefix, 'rt') as stream:
            for line in stream:
                e = json.loads(line)
                if e['record'] not in ('setup', 'summary', 'frame_timing'):
                    yield e
    reference_records = original_records()
    event_count = frame_count = timing_count = 0; models = {}; transactions = []; timings = []; last_frame = -1
    for e in records(actual/'raw.cbor.xz'):
        tag = e['record']
        if tag == 'prefix_event':
            expected = next(reference_records, None); need(expected is not None and expected['record'] != 'frame', 'NO_EXTRA_OR_REORDERED_PREFIX_EVENT'); paired.same(e['value'], expected); event_count += 1
        elif tag == 'prefix_frame':
            need(e['id'] == frame_count and frame_count < 194, 'PREFIX_ALL_FRAMES'); r = next(reference_records, None); need(r is not None and r['record'] == 'frame', 'PREFIX_FRAME_ORDER')
            for k in ('origin', 'ready', 'continuous', 'H_s'):
                paired.same(e[k], r[k])
            axes = copy.deepcopy(e['axes'])
            if frame_count not in (100, 193):
                for a in axes:
                    a.pop('retained', None)
            paired.same(axes, r['axes']); last_frame = frame_count; frame_count += 1
        elif tag == 'prefix_timing':
            need(e['id'] == timing_count == last_frame and number(e['through_flush_s']) >= 0 and e['H_s'] == 0, 'ALL_PREFIX_COSTS'); timings.append(e); timing_count += 1
        elif tag == 'live_model':
            i = e['id']; need(type(i) is int and 0 <= i < 275 and i not in models, 'LIVE_MODEL_COVERAGE'); original = source['models'][i]
            need(e['axis'] == original['axis'] and e['leaf'] == original['key'][3] and e['samples'] == 171 and type(e['revision']) is int and e['revision'] == original['revision'] and e['observed'] == original['observed_time'], 'LIVE_MODEL_CONTEXT')
            paired.same(e['problem'], original['problem']); paired.same(e['spec'], original['original_spec']); models[i] = e
        else:
            need(tag in ('upper', 'lower', 'group', 'summary') and frame_count == timing_count == 194 and len(models) == 275, 'ONLY_AFTER_ALL_PAID_CAUSAL_MODELS'); transactions.append(e)
    need(next(reference_records, None) is None and frame_count == timing_count == 194 and len(models) == 275, 'COMPLETE_CAUSAL_PREFIX_AND_MODEL_IDENTITY')
    normalized = [normalize_upper(source, e) if e['record'] == 'upper' else e for e in transactions]
    result = old.audit(source, old.live_input(source), normalized); points = integer.audit(source, transactions)
    process = json.loads((actual/'process.json').read_bytes()); need(process['raw']['sha256'] == paired.old.sha(actual/'raw.cbor.xz'), 'ACTUAL_RAW_IDENTITY')
    result.update(independent_integer=points, original_prefix_events_identical=event_count, original_frames_identical=frame_count, original_current_models_identical=len(models),
        all_prefix_timing_samples=timings, prefix_over_50ms=[x['id'] for x in timings if x['through_flush_s'] > .05], full_parent_s=process['full_parent_s'], actual_controller_clock=False,
        source_gate_pass=False, adoptable=False, full_offline_goal_pass=False)
    if result['summary']:
        s = result['summary']; need(number(s['math_ms']) >= number(s['kernel_ms']) >= sum(number(x['math_ms']) for x in result['details']), 'FULL_NEW_TRANSACTION_COST')
        need(number(process['full_parent_s'])*1000 >= number(s['elapsed_before_summary_ms']) >= number(s['prefix_s'])*1000+number(s['math_ms']), 'PREFIX_AND_NEW_QUERIES_BOTH_PAID')
        result['pass_new_query_25ms'] = result['pass_math'] and timing_gate(s)
        result['stop_fixed_live_configuration'] = not result['pass_new_query_25ms']
    else:
        result.update(pass_new_query_25ms=False, stop_fixed_live_configuration=True)
    return result


if __name__ == '__main__':
    p = argparse.ArgumentParser()
    for k in ('root', 'actual', 'output'):
        p.add_argument('--'+k, type=Path, required=True)
    a = p.parse_args(); result = verify(a.root.resolve(), a.actual.resolve()); paired.old.save(a.output, result)
    print(json.dumps({k: v for k, v in result.items() if k not in ('details', 'all_prefix_timing_samples')}))

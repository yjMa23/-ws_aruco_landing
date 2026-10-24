"""Immutable input/provenance parsing only; no point-feasibility algorithm."""
import hashlib
import json
import lzma
import math
import struct

BATTERY = 'build/contact_primal_stream_20261023/inputs/battery.jsonl'
CAPTURE = 'build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'
MODELS = 'build/contact_direction_matched_support_20261023/models.jsonl.xz'
EXPECTED = {BATTERY: '6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12',
            CAPTURE: '7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971',
            MODELS: 'ee4cd459c6f692b8b72c403dd23d30aabe3b877bf3c57886d3bb4ef123b61da8'}


def need(ok, why):
    if not ok:
        raise ValueError(why)


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def bits(x):
    if type(x) is dict:
        return tuple((k, bits(v)) for k, v in sorted(x.items()))
    if type(x) is list:
        return tuple(map(bits, x))
    if type(x) is float:
        return ('float', struct.pack('<d', x))
    return (type(x).__name__, x)


def coordinates(case):
    return bits({k: v for k, v in case['spec'].items() if k != 'amplitude'})


def numbers(values):
    need(all(type(x) in (int, float) and math.isfinite(x) for x in values), 'FINITE_VALUES')
    return values


def matrix_sha(p):
    n = p['columns']; need(type(n) is int and n in (2, 7) and len(p['a']) == n*len(p['b']), 'FULL_MATRIX_SHAPE')
    values = numbers(p['a']+p['b']); return hashlib.sha256(struct.pack('<'+'d'*len(values), *values)).hexdigest()


def load(root):
    need(all(sha(root/k) == v for k, v in EXPECTED.items()), 'ORIGINAL_INPUT_SHA')
    cases = []; references = {}; counts = {}; models = {}
    with (root/BATTERY).open() as stream:
        records = list(map(json.loads, stream))
    footer = records.pop(); need(footer['record'] == 'battery_preparation_summary' and footer['cases'] == 2182 and footer['queries'] == 15340 and footer['phase_cases'] == 1088, 'ORIGINAL_FOOTER')
    for i, c in enumerate(records):
        need(c['record'] == 'joint_case' and type(c['id']) is int and c['id'] == i and matrix_sha(c['problem']) == c['matrix_sha256'], 'CASE_ORDER_MATRIX_IDENTITY')
        need(len(c['key']) == 4 and all(type(x) is int and x >= 0 for x in c['key']) and type(c['rhs_revision']) is int and c['rhs_revision'] >= 0, 'CONTEXT_VERSION_TYPES')
        p = c['provenance']; need(p['source_path'] == CAPTURE and type(p['source_line']) is int, 'SOURCE_PATH_LINE')
        references.setdefault(p['source_line'], []).append(c); counts[c['kind']] = counts.get(c['kind'], 0)+1; cases.append(c)
    need(counts == dict(bootstrap_base=544, bootstrap_refined=544, precontract_100=272, state_100=275, state_193=275, precontract_193=272) and len(cases) == 2182 and sum(len(c['queries']) for c in cases) == 15340, 'ALL_ORIGINAL_CASES')
    with lzma.open(root/MODELS, 'rt') as stream:
        for line in stream:
            m = json.loads(line)
            if m['record'] == 'model':
                models[m['index']] = m
    need(len(models) == 275, 'ALL_STATE193_MODELS')
    for c in cases:
        if c['kind'] == 'state_193':
            m = models[c['model_index']]
            need(all(bits(c[k]) == bits(m[k]) for k in ('key', 'spec', 'problem', 'matrix_sha256', 'samples', 'rhs_revision')), 'CURRENT_FULL_P_LINK')
    phases = {}; frames = {}; timing = {}; phase_events = {}; byte_counts = {}; summary = None; closed = 0
    with lzma.open(root/CAPTURE, 'rb') as stream:
        for line_no, raw in enumerate(stream, 1):
            line = raw[:-1] if raw.endswith(b'\n') else raw; e = json.loads(line); kind = e['record']
            need(summary is None, 'NO_TRAILING_CAPTURE_RECORD')
            if line_no in references:
                for c in references.pop(line_no):
                    p = c['provenance']; need(hashlib.sha256(line).hexdigest() == p['source_literal_sha256'] and p['source_record'] == kind, 'SOURCE_LITERAL')
                    leaf = e['id'] if kind == 'bootstrap_node' else e['leaf']; key = [e['episode'], e['axis'], e['axis_generation'], leaf]
                    need(key == c['key'] and e['frame_id'] == c['frame_id'] and bits(e['observed_clock']) == bits(c['origin']), 'SOURCE_CAUSAL_CONTEXT')
                    spec = dict(e['spec'])
                    if c['kind'] == 'bootstrap_refined':
                        spec['amplitude'] = e['cap']
                    need(bits(spec) == bits(c['spec']), 'SOURCE_COORDINATES_AND_CAP')
                    if c['kind'].startswith('bootstrap_'):
                        base = c['kind'] == 'bootstrap_base'; field = 'phase' if base else 'refined_phase'
                        need(e['base_matrix_sha256' if base else 'refined_matrix_sha256'] == c['matrix_sha256'], 'PHASE_ORIGINAL_P')
                        phase = e[field]; point = numbers(phase['primal']); need(len(point) == c['problem']['columns']+1, 'PHASE_PRIMAL_DIMENSION')
                        phases[c['id']] = dict(point=point[:-1], slack=point[-1], valid=phase['valid'], status=phase['status'], iterations=phase['iterations'],
                            total_s=phase['total_s'], source_line=line_no, original_failure_present='original_failure' in phase,
                            retry_present=phase.get('equilibrated_retry') is not None)
            frame_id = e.get('frame_id', e.get('id') if kind in ('frame', 'frame_timing') else None)
            if frame_id in (100, 193):
                byte_counts[frame_id] = byte_counts.get(frame_id, 0)+len(raw)
                if kind == 'phase_event':
                    phase_events[frame_id] = phase_events.get(frame_id, 0)+1
                if kind == 'frame':
                    frames[frame_id] = {k: e[k] for k in ('parse_s', 'append_s', 'initialize_s', 'predict_s', 'continuous_s')}
                if kind == 'frame_timing':
                    timing[frame_id] = e['through_frame_json_flush_s']
            if kind == 'frame':
                need(e['id'] == closed, 'ORIGINAL_FRAME_ORDER'); closed += 1
            if kind == 'summary':
                summary = e
    need(not references and len(phases) == 1088 and closed == 194 and summary and summary['frames'] == 194 and set(frames) == set(timing) == {100, 193}, 'COMPLETE_ORIGINAL_CAPTURE')
    metrics = dict(frames=frames, through_frame_json_flush_s=timing, explicit_phase_event_counts=phase_events, frame_record_bytes=byte_counts,
                   original_bootstrap_phase_transaction_s=sum(x['total_s'] for x in phases.values()),
                   transaction_times_already_inside_frame_times=True, encoded_bytes_not_source_IO_duration=True)
    return cases, phases, metrics

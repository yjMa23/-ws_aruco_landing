"""Independent binary64 history/row identity replay; no native code, LP or QR.

Original capture complete-matrix declarations anchor bootstrap inputs. Subsequent
rows, versioned RHS contractions and query directions are reproduced using the
pre-existing independent NumPy outward arithmetic, never the preparation program.
"""
import argparse
from collections import Counter
import copy
import hashlib
import json
import lzma
import math
import os
from pathlib import Path
import struct
import sys
import time

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
sys.path.insert(0, str(HERE.parent/'contact_joint_strip_offline'))
import independent_intervals as arithmetic
I = arithmetic.I

EXPECTED = {
    ROOT/'build/contact_primal_stream_20261023/inputs/battery.jsonl': '6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12',
    ROOT/'build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz': '7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971',
    ROOT/'build/contact_direction_matched_support_probe_20261019/inputs/frames194.json': '1f23b646c60963f7820860c1f98b6965b70458607e8eec6899a29d1236883ade',
    ROOT/'build/contact_direction_matched_support_20261023/models.jsonl.xz': 'ee4cd459c6f692b8b72c403dd23d30aabe3b877bf3c57886d3bb4ef123b61da8',
    Path(arithmetic.__file__).resolve(): '1414e297aebb39f4257505a34778cf996341dc365fd2eb58f8ab81e6ec5b80f8',
}
TAUS = (.13, .135, .14, .145, .15, .155, .16)
METHOD = dict(schema='contact_battery_identity_v1', cases=2182, phase_cases=1088,
    support_queries=15340, frames=194, final_models=275, inferred_contracts=24,
    bootstrap_anchor='original capture base/refined complete matrix SHA; independently checked measurement rows and QR inputs',
    replay='original observation clock, append, stable box/product faces, per-event nextafter RHS subtraction/min',
    comparison='finite binary64 exact bits including signed zero; first mismatch retained',
    current_time='I(query_time)-I(reference)', future_time='I(origin)+I(tau)-I(reference)',
    query_pad='sequential n-column outward sum including seventh zero g, remainder, original 2e-10',
    LP_calls=0, QR_calls=0, native_calls=0, GT_read=False,
    source_gate_pass=False, full_offline_goal_pass=False, H_s=0, adoptable=False)


class Mismatch(ValueError):
    def __init__(self, field, **details):
        self.details = dict(field=field, **details)
        super().__init__(field)


def need(condition, field, **details):
    if not condition:
        raise Mismatch(field, **details)


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as source:
        for block in iter(lambda: source.read(1048576), b''):
            digest.update(block)
    return digest.hexdigest()


def save(path, value):
    with path.open('x') as output:
        json.dump(value, output, indent=2, allow_nan=False)
        output.write('\n'); output.flush(); os.fsync(output.fileno())


def records(path):
    with (lzma.open(path, 'rb') if path.suffix == '.xz' else path.open('rb')) as source:
        for number, line in enumerate(source, 1):
            need(line.endswith(b'\n'), 'unterminated_record', path=str(path), line=number)
            literal = line[:-1]
            yield number, literal, json.loads(literal)


def equal_bits(actual, expected, field):
    a, b = np.asarray(actual, dtype=np.float64), np.asarray(expected, dtype=np.float64)
    need(a.shape == b.shape, field+'.shape', actual=list(a.shape), expected=list(b.shape))
    need(np.all(np.isfinite(a)) and np.all(np.isfinite(b)), field+'.nonfinite')
    different = a.view(np.uint64) != b.view(np.uint64)
    if np.any(different):
        at = tuple(int(v) for v in np.argwhere(different)[0])
        x, y = float(a[at]), float(b[at])
        raise Mismatch(field, index=list(at), actual=x, expected=y,
            actual_hex=x.hex(), expected_hex=y.hex(),
            actual_bits=struct.pack('>d', x).hex(), expected_bits=struct.pack('>d', y).hex())


def equal(actual, expected, field):
    if isinstance(expected, float):
        equal_bits(actual, expected, field)
    elif isinstance(expected, dict):
        need(isinstance(actual, dict) and set(actual) == set(expected), field+'.keys')
        for key, value in expected.items():
            equal(actual[key], value, field+'.'+key)
    elif isinstance(expected, list):
        need(isinstance(actual, list) and len(actual) == len(expected), field+'.length')
        for index, value in enumerate(expected):
            equal(actual[index], value, field+'.'+str(index))
    else:
        need(type(actual) is type(expected) and actual == expected, field,
             actual=actual, expected=expected)


def matrix(problem):
    n = problem['columns']
    need(type(n) is int and n in (2, 7), 'matrix.columns')
    a, b = np.asarray(problem['a'], dtype=np.float64), np.asarray(problem['b'], dtype=np.float64)
    need(a.size == b.size*n and a.ndim == b.ndim == 1 and b.size <= 2062, 'matrix.shape')
    need(np.all(np.isfinite(a)) and np.all(np.isfinite(b)), 'matrix.nonfinite')
    return a.reshape(-1, n), b


def matrix_sha(a, b):
    return hashlib.sha256(np.asarray(a, dtype='<f8').tobytes()+np.asarray(b, dtype='<f8').tobytes()).hexdigest()


def basis(spec, elapsed, derivative):
    """Preserve the original operation order, including the seventh zero g term."""
    n = len(spec['scale'])
    need(n in (2, 7) and type(spec['harmonic']) is bool and spec['harmonic'] == (n == 7), 'basis.coordinates')
    need(type(derivative) is int and derivative in (0, 1, 2), 'basis.derivative')
    need(all(np.all(np.isfinite(value)) for value in spec['scale']) and
         all(np.all(np.asarray(value) > 0) for value in spec['scale']), 'basis.scale')
    g = arithmetic.rows(elapsed, spec['frequency'], spec['harmonic'])[derivative]+[I()]
    coefficients = [g[j]*I(spec['scale'][j]) for j in range(n)]
    middle = [v.midpoint() for v in coefficients]
    rounding = I()
    for value, center in zip(coefficients, middle):
        rounding = rounding+I((value-I(center)).magnitude())
    remainder = arithmetic.remainder(elapsed, spec['radius'], spec['amplitude'], derivative) if spec['harmonic'] else 0.
    return np.stack(np.broadcast_arrays(*middle), axis=-1), (rounding+I(remainder)).hi


def measurements(spec, history):
    h = np.asarray(history, dtype=np.float64)
    q, pad = basis(spec, I(h[:, 0])-I(spec['reference']), 0)
    value, error = I(h[:, 1])-I(spec['offset']), I(h[:, 2])+I(pad)
    a = np.empty((2*len(h), len(spec['scale'])))
    a[::2], a[1::2] = q, -q
    b = np.empty(2*len(h)); b[::2], b[1::2] = (value+error).hi, (-value+error).hi
    return a, b


def box(a, b):
    n = a.shape[1]
    faces = np.zeros((2*n, n))
    for j in range(n):
        faces[2*j, j], faces[2*j+1, j] = 1., -1.
    return np.vstack((a, faces)), np.r_[b, np.ones(2*n)]


def product_bounds(spec, ranges):
    result = []
    for j, value in enumerate(ranges):
        need(len(value) == 2 and -1. <= value[0] <= value[1] <= 1., 'product.ranges')
        upper = float((I(spec['radius'])*I(spec['scale'][2+j])*I(max(map(abs, value)))/I(spec['scale'][4+j])).hi)
        result.append(min(1., upper))
    return result


def coordinate_sha(literal, spec):
    # Use the original declaration's literal spelling, rather than Python's dtoa.
    text = literal.decode(); start = text.index('"spec":')+len('"spec":')
    value, size = json.JSONDecoder().raw_decode(text[start:])
    equal(value, spec, 'coordinate.source_spec')
    spelling = text[start:start+size].encode()
    need(spelling.startswith(b'{"amplitude":'), 'coordinate.original_key_order')
    return hashlib.sha256(b'{'+spelling[spelling.index(b',')+1:]).hexdigest()


def coefficient_queries(n):
    result = []
    for j in (2, 3):
        for sign in (-1, 1):
            q = np.zeros(n); q[j] = sign
            result.append(dict(id=len(result), q=q.tolist(), pad=0.,
                context=dict(kind='coefficient', derivative=-1, sign=0, tau=0.)))
    return result


def original_coefficients(supports):
    need(len(supports) == 4, 'original.coefficient_count')
    for support, expected in zip(supports, coefficient_queries(7)):
        equal_bits(support['q'], expected['q'], 'original.coefficient_q')


def state_queries(spec, origin):
    result = []
    for sign in (1, -1):
        for kind, d, tau in [('current', 0, 0.)]+[('future', 0, t) for t in TAUS]+[('current', 1, 0.), ('current', 2, 0.)]:
            elapsed = I(origin)-I(spec['reference']) if kind == 'current' else I(origin)+I(tau)-I(spec['reference'])
            q, pad = basis(spec, elapsed, d)
            result.append(dict(id=len(result), q=(q*sign).tolist(),
                pad=float((I(pad)+I(2e-10)).hi), context=dict(kind=kind, derivative=d, sign=sign, tau=tau)))
    return result


def original_directions(event, spec, origin, current):
    supports = event['supports']
    need(len(supports) == (6 if current else 18), 'original.direction_count')
    seen = set()
    for support in supports:
        d, sign, tau = support['derivative'], support['sign'], support['tau']
        need(type(d) is int and d in (0, 1, 2) and type(sign) is int and sign in (-1, 1), 'original.direction_context')
        need(tau in ((0.,) if current else (.05, .25, 1.)), 'original.direction_tau')
        key = d, sign, tau; need(key not in seen, 'original.duplicate_direction'); seen.add(key)
        elapsed = I(origin)-I(spec['reference']) if current else I(origin)+I(tau)-I(spec['reference'])
        q, pad = basis(spec, elapsed, d)
        equal_bits(support['q'], q*sign, 'original.q')
        equal_bits(support['pad'], (I(pad)+I(2e-10)).hi, 'original.pad')


class Cases:
    def __init__(self, path):
        self.source = iter(records(path)); self.hashes = []; self.counts = Counter()
        self.phases = self.queries = self.inferred = 0
        self.context = None
        self.pending = None

    def peek(self):
        if self.pending is None:
            self.pending = next(self.source)
        return self.pending

    def pop(self):
        item = self.peek(); self.pending = None
        return item

    def take(self, event, history, literal, source_line, stage, a, b, spec, inferred=False, model_index=None):
        line, spelling, case = self.pop()
        self.context = dict(line=line, literal_sha256=hashlib.sha256(spelling).hexdigest(),
                            id=case.get('id'), kind=case.get('kind'))
        need(case['record'] == 'joint_case' and type(case['id']) is int and case['id'] == len(self.hashes), 'case.order', line=line)
        bootstrap = stage.startswith('bootstrap_')
        kind = stage if bootstrap else ('state_' if stage == 'current_query_proof' else 'precontract_')+str(event['frame_id'])
        key = [event['episode'], event['axis'], event['axis_generation'], event['id'] if bootstrap else event['leaf']]
        expected = dict(record='joint_case', id=len(self.hashes), kind=kind, key=key,
            frame_id=event['frame_id'], samples=len(history), rhs_revision=0 if bootstrap else event['rhs_revision'],
            row_count=len(b), origin=event['observed_clock'], current_time=history[-1][0],
            model_reference=spec['reference'], spec=spec,
            provenance=dict(source_line=source_line, source_literal_sha256=hashlib.sha256(literal).hexdigest(),
                source_stage=stage, source_record=event['record'], inferred_unpublished_contract=inferred,
                source_path='build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz'))
        if model_index is not None:
            expected['model_index'] = model_index
        for field, value in expected.items():
            equal(case[field], value, 'case.'+field)
        ca, cb = matrix(case['problem']); equal_bits(ca, a, 'case.A'); equal_bits(cb, b, 'case.b')
        equal(case['matrix_sha256'], matrix_sha(a, b), 'case.matrix_sha256')
        if bootstrap:
            count = len(history); prior = 12 if spec['harmonic'] else 0
            candidate = dict(node=key, coordinates_sha256=coordinate_sha(literal, event['spec']),
                observation_rows=list(range(prior, prior+2*count, 2)),
                targets=[float(x[1]-spec['offset']) for x in history])
            equal(case['candidate'], candidate, 'case.candidate'); self.phases += 1
        else:
            equal(case['candidate'], None, 'case.candidate')
        queries = state_queries(spec, event['query_time']) if stage == 'current_query_proof' else (
            coefficient_queries(a.shape[1]) if spec['harmonic'] and stage != 'bootstrap_refined' else [])
        equal(case['queries'], queries, 'case.queries')
        self.hashes.append(hashlib.sha256(spelling).hexdigest()); self.counts[kind] += 1
        self.queries += len(queries); self.inferred += int(inferred)
        if len(self.hashes) % 128 == 0:
            print(json.dumps(dict(checked_cases=len(self.hashes), checked_phase_cases=self.phases,
                                  checked_queries=self.queries, source_line=source_line)), flush=True)
        return ca.copy(), cb.copy()

    def finish(self):
        _, _, summary = self.pop()
        need(summary['record'] == 'battery_preparation_summary', 'case.missing_summary')
        for field, value in dict(cases=2182, phase_cases=1088, queries=15340, kinds=dict(self.counts), no_LP_or_QR_executed=True).items():
            equal(summary[field], value, 'summary.'+field)
        need(next(self.source, None) is None, 'case.trailing_record')
        need(len(self.hashes) == 2182 and self.phases == 1088 and self.queries == 15340 and self.inferred == 24,
             'case.complete_counts', actual=dict(cases=len(self.hashes), phases=self.phases, queries=self.queries, inferred=self.inferred))


class Replay:
    def __init__(self, frames, cases):
        self.frames, self.cases = frames, cases
        self.frame = -1; self.closed = 0; self.generation = [0]*6
        self.histories, self.states = {}, {}
        self.seen_contract = set(); self.indices = Counter(); self.counts = Counter(); self.final = None
        self.source_line = 0
        self.event_context = None

    def advance(self, target):
        need(type(target) is int and self.frame <= target < len(self.frames), 'clock.backward_or_future')
        while self.frame < target:
            self.frame += 1; f = self.frames[self.frame]
            equal([f['id'], f['episode'], f['tick']], [self.frame, 0, self.frame], 'observation.identity')
            need(math.isfinite(f['time']) and 1000. <= f['time'] <= 1030., 'observation.clock')
            if self.frame:
                need(f['time'] > self.frames[self.frame-1]['time'], 'observation.order')
            need(type(f['available']) is int and type(f['recapture']) is int and f['available'] in (0, 1) and f['recapture'] in (0, 1) and (not f['recapture'] or f['available']), 'observation.flags')
            need(len(f['values']) == len(f['errors']) == 6, 'observation.shape')
            if f['recapture']:
                self.generation[3] += 1
            if not f['available']:
                continue
            for axis in range(6):
                value, error = f['values'][axis], f['errors'][axis]
                need(math.isfinite(value) and math.isfinite(error) and error > 0, 'observation.value')
                hk = (0, axis, self.generation[axis]); history = self.histories.setdefault(hk, [])
                history.append([f['time'], value, error])
                group = [s for key, s in self.states.items() if key[:3] == hk and s['active']]
                if not group:
                    continue
                need(all(s['boxed'] and not s['pending'] for s in group), 'append.unstable_version')
                # Pure vectorized formulas share arithmetic, not a native/candidate replay.
                specs = dict(harmonic=group[0]['spec']['harmonic'])
                for name in ('frequency', 'radius', 'amplitude', 'reference', 'offset'):
                    specs[name] = np.array([s['spec'][name] for s in group])
                specs['scale'] = np.array([s['spec']['scale'] for s in group]).T
                q, pad = basis(specs, I(f['time'])-I(specs['reference']), 0)
                centered, epsilon = I(value)-I(specs['offset']), I(error)+I(pad)
                positive, negative = (centered+epsilon).hi, (-centered+epsilon).hi
                for i, s in enumerate(group):
                    s['a'] = np.vstack((s['a'], q[i], -q[i]))
                    s['b'] = np.r_[s['b'], positive[i], negative[i]]
                    s['caps'].append(s['spec']['amplitude']); self.counts['appended_measurement_pairs'] += 1

    def pool(self, rows, a, b, published=None, revision=None):
        seen = set()
        for row in rows:
            index = row['id']
            need(type(index) is int and 0 <= index < len(b) and index not in seen, 'pool.row_id', row=index)
            seen.add(index)
            try:
                equal_bits(row['b'], b[index], 'pool.b')
                if 'a' in row:
                    equal_bits(row['a'], a[index], 'pool.A')
            except Mismatch as error:
                error.details['row'] = index
                raise
            if published is not None:
                need(('a' in row and index not in published) or
                     ('a' not in row and index in published and published[index] < revision), 'pool.publication_version', row=index)
                published[index] = revision
            self.counts['checked_pool_rows'] += 1

    def bootstrap(self, e, literal):
        history = self.histories[e['episode'], e['axis'], e['axis_generation']]
        spec = copy.deepcopy(e['spec'])
        equal_bits([spec['first'], spec['reference'], spec['offset']], [history[0][0], history[0][0], history[0][1]], 'bootstrap.coordinates')
        equal_bits(spec['scale'][:2], [history[0][2], 8. if e['axis'] < 3 else 4. if e['axis'] == 3 else 3.], 'bootstrap.scale')
        for stage, prefix, cap, extra_a, extra_b in [
            ('bootstrap_base', 'base', spec['amplitude'], e['base_extra_a'], e['base_extra_b']),
            ('bootstrap_refined', 'refined', e.get('cap'), e.get('extra_a'), e.get('extra_b'))]:
            if stage == 'bootstrap_refined' and e['kind'] == 'PRUNED':
                break
            current = copy.deepcopy(spec); current['amplitude'] = cap
            # Anchor to original capture's complete SHA, not a self-produced preparation SHA.
            case = self.cases.peek()[2]
            a, b = matrix(case['problem'])
            need(len(b) == e[prefix+'_rows'] and matrix_sha(a, b) == e[prefix+'_matrix_sha256'], 'bootstrap.original_complete_SHA')
            measured_a, measured_b = measurements(current, history)
            prior = 12 if current['harmonic'] else 0
            equal_bits(a[prior:prior+len(measured_b)], measured_a, 'bootstrap.measurement_A')
            equal_bits(b[prior:prior+len(measured_b)], measured_b, 'bootstrap.measurement_b')
            equal_bits(a[prior+len(measured_b):].ravel(), extra_a, 'bootstrap.extra_A')
            equal_bits(b[prior+len(measured_b):], extra_b, 'bootstrap.extra_b')
            self.cases.take(e, history, literal, self.source_line, stage, a, b, current)
            pa, pb = box(a, b); self.pool(e[prefix+'_pool'], pa, pb)
            self.counts['bootstrap_complete_SHA_anchors'] += 1
            if stage == 'bootstrap_refined' and e['kind'] == 'RETAINED':
                if current['harmonic']:
                    original_coefficients(e['coefficients'])
                original_directions(e, current, e['observed_clock'], False)
                key = (e['episode'], e['axis'], e['axis_generation'], e['id'])
                need(key not in self.states, 'bootstrap.duplicate_leaf')
                if not current['harmonic']:
                    a, b = box(a, b)
                self.states[key] = dict(spec=current, interval=e['interval'], a=a.copy(), b=b.copy(),
                    initial_rows=e['refined_rows'], initial_samples=len(history), extra_a=extra_a, extra_b=extra_b,
                    ranges=e['ranges'], caps=[cap]*len(history), revision=0, boxed=not current['harmonic'],
                    pending=False, product_start=None, products=None, pending_products=None, published={}, active=True)

    def initialized_products(self, e, s):
        need(not s['boxed'] and not s['pending'] and s['spec']['harmonic'], 'product.initialization_order')
        equal(e['old_initial_rows'], s['initial_rows'], 'product.old_rows')
        equal(e['initial_rows'], s['initial_rows']+4, 'product.new_rows')
        equal(e['initial_samples'], s['initial_samples'], 'product.initial_samples')
        equal(e['ranges'], s['ranges'], 'product.initial_ranges')
        products = product_bounds(s['spec'], e['ranges'])
        equal_bits(e['product_bounds'], products, 'product.initial_bounds')
        n = s['a'].shape[1]; faces = np.zeros((4, n))
        for j in range(2):
            faces[2*j, j+4], faces[2*j+1, j+4] = 1., -1.
        upper = np.repeat(products, 2)
        equal_bits(e['extra_a'], np.r_[s['extra_a'], faces.ravel()], 'product.extra_A')
        equal_bits(e['extra_b'], np.r_[s['extra_b'], upper], 'product.extra_b')
        s['product_start'] = s['initial_rows']; s['initial_rows'] += 4
        s['a'], s['b'] = box(np.vstack((s['a'], faces)), np.r_[s['b'], upper])
        s.update(extra_a=e['extra_a'], extra_b=e['extra_b'], products=products, boxed=True)

    def tighten(self, e, s, history):
        need(s['pending'] and e['previous_revision'] == s['revision'] and e['rhs_revision'] == s['revision']+1,
             'rhs.revision')
        equal(e['samples'], len(s['caps']), 'rhs.samples'); equal_bits(e['new_cap'], s['spec']['amplitude'], 'rhs.cap')
        old = np.asarray(s['caps']); need(np.all(old >= s['spec']['amplitude']), 'rhs.cap_nonmonotone')
        difference = (I(old)-I(s['spec']['amplitude']))*I(s['spec']['radius']).square()*\
            (I(np.asarray(history)[:, 0])-I(s['spec']['reference'])).square()/I(2.)
        prior = s['initial_rows']-2*s['initial_samples']-len(s['extra_b'])
        ids = [prior+2*k if k < s['initial_samples'] else s['initial_rows']+2*s['a'].shape[1]+2*(k-s['initial_samples']) for k in range(len(history))]
        changed = 0
        for sign in (0, 1):
            rows = np.asarray(ids)+sign; before = s['b'][rows]
            candidate = (I(before)-difference).hi
            # C++ min keeps its first operand at equality, including signed zero.
            update = candidate < before; s['b'][rows] = np.where(update, candidate, before)
            changed += int(np.count_nonzero(update))
        s['caps'] = [s['spec']['amplitude']]*len(history)
        if s['product_start'] is not None:
            equal(e['product_bounds'], s['pending_products'], 'rhs.pending_products')
            for j, next_value in enumerate(s['pending_products']):
                for sign in (0, 1):
                    row = s['product_start']+2*j+sign
                    need(next_value <= s['b'][row], 'rhs.product_nonmonotone')
                    if next_value < s['b'][row]:
                        s['b'][row] = next_value; changed += 1
            s['products'] = s['pending_products']; s['pending_products'] = None
        equal(e['changed_rows'], changed, 'rhs.changed_rows'); s['revision'] += 1; s['pending'] = False
        self.counts['rhs_versions'] += 1; self.counts['changed_rows'] += changed

    def check_pool_event(self, e, s):
        need(s['boxed'] and not s['pending'] and e['row_pool_incremental'] is True, 'pool.stable_state')
        for field, value in dict(rhs_revision=s['revision'], spec=s['spec'], interval=s['interval'],
            initial_rows=s['initial_rows'], initial_samples=s['initial_samples'], samples=len(s['caps']),
            extra_a=s['extra_a'], extra_b=s['extra_b'], row_caps=s['caps']).items():
            equal(e[field], value, 'pool.'+field)
        if s['product_start'] is not None:
            equal(e['product_bounds'], s['products'], 'pool.product_version')
        self.pool(e['row_pool'], s['a'], s['b'], s['published'], s['revision'])
        used = [support['rows'] for support in e['supports']]
        if 'phase' in e and e['phase']['certificate'] is not None:
            used.append(e['phase']['certificate']['rows'])
        for ids in used:
            for row in ids:
                need(type(row) is int and s['published'].get(row) == s['revision'], 'pool.missing_or_stale_consumed_row', row=row)

    def timing(self, e):
        equal(e['id'], self.closed-1, 'timing.frame')
        equal(e['id'], self.counts['timing_records'], 'timing.order')
        equal(e['ready'], self.final['ready'], 'timing.ready')
        equal(e['H_s'], 0, 'timing.H_s')
        need(type(e['includes_initialization']) is bool, 'timing.initialization_type')
        duration = e['through_frame_json_flush_s']
        need(type(duration) in (int, float) and math.isfinite(duration) and duration >= 0, 'timing.duration')
        self.counts['timing_records'] += 1

    def run(self, capture):
        summary = False
        for line, literal, e in records(capture):
            self.source_line = line; kind = e['record']; need(not summary, 'capture.trailing_record')
            self.event_context = dict(line=line, literal_sha256=hashlib.sha256(literal).hexdigest(),
                **{k:e[k] for k in ('record','frame_id','axis','leaf','id','rhs_revision') if k in e})
            self.counts['capture_records'] += 1
            if 'frame_id' in e:
                equal(e['frame_id'], self.closed, 'event.open_frame'); self.advance(e['frame_id'])
                equal([e['episode'], e['tick']], [0, self.frame], 'event.identity')
                equal_bits(e['observed_clock'], self.frames[self.frame]['time'], 'event.observed_clock')
                equal(e['axis_generation'], self.generation[e['axis']], 'event.generation')
            if kind == 'setup':
                for field in ('current_state_taylor', 'observation_rhs_contraction', 'posterior_product_bounds'):
                    equal(e[field], True, 'capture.setup.'+field)
                equal(e['H_s'], 0, 'capture.setup.H_s')
                need(line == 1, 'capture.setup_order')
            elif kind == 'bootstrap_node':
                self.bootstrap(e, literal)
            elif kind in ('product_bounds_initialized', 'rhs_event') or 'row_pool' in e:
                key = (e['episode'], e['axis'], e['axis_generation'], e['leaf'])
                need(key in self.states, 'event.unknown_leaf'); s = self.states[key]; history = self.histories[key[:3]]
                if kind == 'product_bounds_initialized':
                    self.initialized_products(e, s)
                elif kind == 'rhs_event':
                    self.tighten(e, s, history)
                else:
                    self.check_pool_event(e, s)
                    selected = e['frame_id'] in (100, 193)
                    token = (e['frame_id'], key)
                    if selected and kind in ('cap_event', 'product_support_event'):
                        need(token not in self.seen_contract, 'case.duplicate_contract')
                        self.seen_contract.add(token)
                        self.cases.take(e, history, literal, line, kind, s['a'], s['b'], s['spec'])
                    if selected and kind == 'current_query_proof':
                        equal_bits(e['query_time'], history[-1][0], 'current.query_time')
                        equal_bits(e['time'], e['observed_clock'], 'current.origin')
                        original_directions(e, s['spec'], e['query_time'], True)
                        if s['spec']['harmonic'] and token not in self.seen_contract:
                            self.seen_contract.add(token)
                            self.cases.take(e, history, literal, line, 'cap_event', s['a'], s['b'], s['spec'], inferred=True)
                        index = self.indices[e['frame_id']]; self.indices[e['frame_id']] += 1
                        self.cases.take(e, history, literal, line, kind, s['a'], s['b'], s['spec'], model_index=index)
                        if e['frame_id'] == 193:
                            need('final_index' not in s, 'final.duplicate_model')
                            s['final_index'] = index
                    if kind in ('cap_event', 'product_support_event'):
                        original_coefficients(e['supports'])
                        equal_bits(e['old_cap'], s['spec']['amplitude'], 'contract.old_cap')
                        ranges = e['ranges']; c, d = [I(max(map(abs, r))) for r in ranges]
                        cap = min(s['spec']['amplitude'], float((I(s['spec']['scale'][2])*(c.square()+d.square()).root()).hi))
                        equal_bits(e['new_cap'], cap, 'contract.new_cap')
                        products = [min(old, new) for old, new in zip(s['products'], product_bounds(s['spec'], ranges))]
                        equal_bits(e['new_product_bounds'], products, 'contract.new_products')
                        s['spec']['amplitude'] = cap; s['pending'] = True; s['pending_products'] = products
                    if kind == 'phase_event' and e.get('pruned'):
                        s['active'] = False
            elif kind == 'frame':
                equal(e['id'], self.closed, 'frame.close_order'); self.advance(e['id'])
                equal([e['episode'], e['tick']], [0, self.frame], 'frame.identity')
                equal(e['generation'], self.generation, 'frame.generation')
                equal_bits(e['origin'], self.frames[self.frame]['time'], 'frame.origin')
                equal(e['available'], bool(self.frames[self.frame]['available']), 'frame.available')
                equal(e['recapture'], bool(self.frames[self.frame]['recapture']), 'frame.recapture')
                equal(e['samples'], [len(self.histories.get((0, a, self.generation[a]), [])) for a in range(6)], 'frame.samples')
                self.final = e; self.closed += 1
            elif kind == 'frame_timing':
                self.timing(e)
            elif kind == 'summary':
                equal(e['frames'], 194, 'capture.summary'); need(self.closed == 194, 'capture.incomplete_frames'); summary = True
                equal(self.counts['timing_records'], 194, 'capture.complete_timings')
            else:
                need(kind in ('bootstrap_axis', 'persistent_axis_initialized'), 'capture.unknown_record', record=kind)
        need(summary and self.indices == {100: 275, 193: 275}, 'capture.complete_state_cases')
        need(self.final['ready'] is True and self.final['proof_snapshot'] is True, 'capture.final_readiness')
        self.cases.finish()


def inputs():
    result = {str(path): sha(path) for path in EXPECTED}
    for path, expected in EXPECTED.items():
        need(result[str(path)] == expected, 'input.frozen_SHA', path=str(path), actual=result[str(path)], expected=expected)
    for path in (Path(__file__).resolve(), HERE/'test_verify_battery_rows.py'):
        result[str(path)] = sha(path)
    for path in (Path(sys.executable).resolve(), Path(np.core._multiarray_umath.__file__).resolve()):
        result[str(path)] = sha(path)
    return result


def qualify(receipt_path, output):
    started = time.perf_counter(); before = inputs(); receipt = json.loads(receipt_path.read_text())
    equal(receipt['method'], METHOD, 'receipt.method'); equal(receipt['inputs_sha256'], before, 'receipt.inputs')
    equal(receipt['numpy'], np.__version__, 'receipt.numpy'); equal(receipt['python'], sys.version, 'receipt.python')
    paths = list(EXPECTED)
    case_reader = Cases(paths[0]); replay = Replay(json.loads(paths[2].read_text()), case_reader)
    report = dict(pass_identity=False, battery_sha256=EXPECTED[paths[0]], case_count=0, phase_cases=0,
                  support_queries=0, case_sha256=[], inputs_sha256_before=before, H_s=0,
                  source_gate_pass=False, full_offline_goal_pass=False, adoptable=False,
                  no_LP_QR_or_native_execution=True)
    try:
        replay.run(paths[1])
        original = {e['index']: e for _, _, e in records(paths[3]) if e['record'] == 'model'}
        need(len(original) == 275, 'final.original_model_count')
        final_states = [(key, s) for key, s in replay.states.items() if 'final_index' in s]
        need(len(final_states) == 275 and {s['final_index'] for _, s in final_states} == set(original), 'final.model_coverage')
        expected_keys = {(0, axis, replay.generation[axis], leaf['id'])
                         for axis, entry in enumerate(replay.final['axes']) for leaf in entry['retained']}
        need({key for key, _ in final_states} == expected_keys, 'final.retained_identity')
        for key, s in final_states:
            m = original[s['final_index']]
            a, b = matrix(m['problem']); equal_bits(s['a'], a, 'final.A'); equal_bits(s['b'], b, 'final.b')
            equal(s['spec'], m['spec'], 'final.spec'); equal(s['revision'], m['rhs_revision'], 'final.revision')
            equal(list(key), m['key'], 'final.key'); equal(s['initial_rows'], m['initial_rows'], 'final.initial_rows')
            equal(s['initial_samples'], m['initial_samples'], 'final.initial_samples')
            equal_bits(s['caps'], m['row_caps'], 'final.row_caps'); equal(len(s['caps']), m['samples'], 'final.samples')
            equal(matrix_sha(s['a'], s['b']), m['matrix_sha256'], 'final.matrix_SHA')
        report.update(pass_identity=True, frames=replay.closed, final_models=275,
                      query_direction_identity_pass=True)
    except (Mismatch, ValueError, KeyError, TypeError, IndexError, StopIteration, ArithmeticError, OSError, AssertionError, RuntimeError) as error:
        report.update(first_mismatch=getattr(error, 'details', dict(field=str(error))),
                      error_type=type(error).__name__, capture_source_line=replay.source_line,
                      last_case_count=len(case_reader.hashes), source_event=replay.event_context,
                      last_observed_prepared_record=case_reader.context)
    after = inputs()
    report.update(case_count=len(case_reader.hashes), phase_cases=case_reader.phases,
        support_queries=case_reader.queries, case_sha256=case_reader.hashes,
        case_kinds=dict(case_reader.counts), inferred_contracts=case_reader.inferred,
        checked_pool_rows=replay.counts['checked_pool_rows'], replay_counts=dict(replay.counts),
        inputs_sha256_after=after, inputs_unchanged=before == after,
        identity_wall_s=time.perf_counter()-started)
    report['pass_identity'] &= before == after
    save(output, report)
    return 0 if report['pass_identity'] else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    choice = parser.add_mutually_exclusive_group(required=True)
    choice.add_argument('--freeze', type=Path)
    choice.add_argument('--receipt', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args(argv)
    if args.freeze:
        save(args.freeze, dict(method=METHOD, inputs_sha256=inputs(), numpy=np.__version__,
                              python=sys.version, before_identity_execution=True))
        return 0
    need(args.output is not None, 'output.required')
    return qualify(args.receipt, args.output)


if __name__ == '__main__':
    raise SystemExit(main())

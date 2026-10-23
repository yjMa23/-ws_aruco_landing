"""Prepare the frozen six working-row requests; never run a solver."""
import argparse
from fractions import Fraction
import hashlib
from itertools import zip_longest
import json
import lzma
import math
import os
from pathlib import Path
import struct
import time

ROOT = Path(__file__).resolve().parents[4]
OLD = Path('build/contact_direction_matched_support_20261023')
POINT = Path('build/contact_direct_future_support_20261023')
RAW = Path('build/contact_current_state_capture_prefix_20261019/native_raw.jsonl.xz')
PROTOCOL_SHA = 'a59af7828e63ac07c34615ae54c23805045880b51f81daa4b8465d1a956669f9'
SOURCES = {
    OLD/'models.jsonl.xz': 'ee4cd459c6f692b8b72c403dd23d30aabe3b877bf3c57886d3bb4ef123b61da8',
    OLD/'matrices.json.xz': '9a2533fbad5818aa0a45ea00b6af08e2aef8a3c32394ab6c11ee094c50c91f46',
    POINT/'protocol_before_implementation.json': '79d65718bf5c6abaa8e05b11e74d71f2377660c7e7ae13c81fa11fd7fe047f15',
    POINT/'direction_requests.jsonl.xz': 'af74af46e49bc7553f7af19a2ba940a3da044f4503f38836e26ccc0db5fde5bc',
    POINT/'direction_native.jsonl.xz': 'a22474760ddd99c3fb069ccec56935b6d6bada33f003cca4840e926a823da046',
    POINT/'independent_report.json': '39263dfd2cf2899ce262844647a2e01fa2b6d68f1df2247375f253506edd27fe',
    RAW: '7c5186cec09751a647e7862073aac73345eaee1c33f5ab2c2f2e5f9fee44b971',
}


def require(value, message):
    if not value:
        raise ValueError(message)


def sha(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1048576), b''):
            value.update(block)
    return value.hexdigest()


def compact(value):
    return json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)


def decode(value):
    def invalid(token):
        raise ValueError('nonfinite JSON '+token)
    return json.loads(value, parse_constant=invalid)


def load(path):
    opener = lzma.open if path.suffix == '.xz' else open
    with opener(path, 'rt') as stream:
        return decode(stream.read())


def records(path):
    with lzma.open(path, 'rt') as stream:
        for line in stream:
            yield decode(line)


def matrix_sha(problem):
    n, a, b = problem['columns'], problem['a'], problem['b']
    require(type(n) is int and n in (2, 7) and len(a) == n*len(b), 'matrix shape')
    require(all(type(x) in (int, float) and math.isfinite(x) for x in a+b), 'matrix nonfinite')
    return hashlib.sha256(b''.join(struct.pack('<d', x) for x in a+b)).hexdigest()


def select(report, models):
    """Use only old exact gaps for the frozen development selection."""
    require(report['pass_math'] is True and report['queries'] == 1100, 'point proof incomplete')
    require(len(report['support_proofs']) == 1100, 'point proof count')
    candidates = [[] for _ in range(6)]
    for i, proof in enumerate(report['support_proofs']):
        require(type(proof['id']) is int and proof['id'] == i, 'point proof order')
        c = proof['context']
        if (c['tau'], c['derivative'], c['sign']) == (.16, 0, 1):
            require(c['tau_index'] == 1 and type(c['leaf']) is int, 'point context')
            model = models[c['leaf']]
            require(c['axis'] == model['key'][1], 'point axis')
            candidates[c['axis']].append((-Fraction(proof['gap_exact']), tuple(model['key']), i, model['index']))
    require(all(candidates), 'missing point axis')
    return [(min(c)[2], min(c)[3]) for c in candidates]


def current_rows(event, model, identity):
    """Discard every old numerical solve field; retain current row IDs only."""
    key = [event[k] for k in ('episode', 'axis', 'axis_generation', 'leaf')]
    require(event['record'] == 'current_query_proof' and key == model['key'], 'current key')
    for k in ('frame_id', 'rhs_revision', 'spec', 'initial_rows', 'initial_samples', 'samples', 'interval'):
        require(compact(event[k]) == compact(model[k]), 'current identity '+k)
    require(event['frame_id'] == 193 and event['query_time'] == event['time'] == event['observed_clock'] == 1009.65,
            'current clock')
    supports, seen = [], set()
    for support in event['supports']:
        d, s, tau, rows = (support[k] for k in ('derivative', 'sign', 'tau', 'rows'))
        require(type(d) is int and type(s) is int and d in range(3) and s in (-1, 1) and tau == 0., 'current support context')
        require((d, s) not in seen and len(set(rows)) == len(rows), 'duplicate current support/row')
        require(all(type(i) is int and 0 <= i < len(model['problem']['b']) for i in rows), 'current row ID')
        seen.add((d, s))
        supports.append(dict(derivative=d, sign=s, tau=tau, rows=rows))
    require(seen == {(d, s) for d in range(3) for s in (-1, 1)}, 'current six support coverage')
    out = {k: event[k] for k in ('frame_id', 'rhs_revision', 'observed_clock', 'query_time', 'time',
                               'spec', 'initial_rows', 'initial_samples', 'samples', 'interval')}
    return dict(out, id=identity, key=key, supports=supports)


def seed(model, provenance):
    n, m = model['problem']['columns'], len(model['problem']['b'])
    require(model['samples'] == 171 and model['initial_samples'] == 93, 'observation count')
    if n == 2:
        require(m == 346 and model['initial_rows'] == 186 and model['spec']['harmonic'] is False, 'affine layout')
        base = list(range(186, 190))+[344, 345]
    else:
        require(n == 7 and m == 384 and model['initial_rows'] == 214 and model['spec']['harmonic'] is True, 'harmonic layout')
        base = list(range(12))+list(range(198, 228))+[382, 383]
    current = sorted({i for support in provenance['supports'] for i in support['rows']})
    return sorted(set(base+current)), base, current


def request(identity, model, provenance, native, source):
    qin, direction = native['input'], native['output']
    require(qin['id'] == source['original_query_id'] and qin['op'] == 'direction', 'direction ID')
    require(qin['tau'] == .16 and qin['tau_index'] == 1 and qin['sign'] == 1, 'direction tau/sign')
    require(qin['origin'] == qin['current_time'] == 1009.65, 'direction clock')
    for k in ('index', 'key', 'frame_id', 'rhs_revision', 'spec', 'interval', 'initial_rows', 'initial_samples', 'samples'):
        require(compact(qin['model'][k]) == compact(model[k]), 'direction model '+k)
    q = direction['q']
    require(len(q) == model['problem']['columns'] and q == direction['basis_q'], 'direction shape/sign')
    compact(direction)  # Reject nonfinite direction/padding before any output.
    rows, base, current = seed(model, provenance)
    receipt = dict(source_record='current_query_proof', source_path=str(RAW), **source,
                   base_rows=base, current_support_rows=current, provenance_id=identity)
    receipt.pop('original_query_id')
    return dict(id=identity, matrix=model['index'], key=model['key'], frame_id=193,
                rhs_revision=model['rhs_revision'], observed_clock=provenance['observed_clock'],
                query_time=provenance['query_time'], time=provenance['time'], spec=model['spec'],
                matrix_sha256=model['matrix_sha256'], problem=model['problem'], seed_rows=rows, q=q,
                context=dict(leaf=model['index'], axis=identity, derivative=0, sign=1, tau_index=1, tau=.16),
                original_query_id=source['original_query_id'], origin=qin['origin'], current_time=qin['current_time'],
                curve=qin['curve'], direction=direction, controls=[[v, v] for v in q],
                objective_pad=0., additive=direction['additive'], seed_receipt=receipt)


def write(path, value):
    data = value.encode()
    with path.open('xb') as stream:
        stream.write(data)
        stream.flush()
        os.fsync(stream.fileno())
    require(path.read_bytes() == data, 'written bytes differ')
    return dict(sha256=sha(path), bytes=len(data))


def main(run):
    started = time.perf_counter()
    protocol_path = run/'protocol_before_implementation.json'
    require(sha(protocol_path) == PROTOCOL_SHA, 'new protocol SHA')
    protocol = load(protocol_path)
    for path, digest in protocol['contract_sha256'].items():
        require(sha(ROOT/path) == digest, 'contract SHA '+path)
    for path, digest in SOURCES.items():
        require(sha(ROOT/path) == digest, 'source SHA '+str(path))
    require(not (run/'inputs').exists() and not (run/'prepare_receipt.json').exists(), 'output already exists')
    models = {m['index']: m for m in records(ROOT/OLD/'models.jsonl.xz') if m['record'] == 'model'}
    matrices = load(ROOT/OLD/'matrices.json.xz')
    require(set(models) == set(range(275)) and len(matrices) == 275, 'complete model count')
    for i, model in models.items():
        matrix = matrices[i]
        require(matrix_sha(model['problem']) == model['matrix_sha256'], 'model matrix SHA')
        require(matrix_sha(dict(columns=model['problem']['columns'], a=matrix['a'], b=matrix['b'])) == model['matrix_sha256'], 'matrix copy SHA')
        require(matrix['index'] == i and matrix['key'] == model['key'] and matrix['rhs_revision'] == model['rhs_revision'], 'matrix version')
    selected = select(load(ROOT/POINT/'independent_report.json'), models)
    require([i for i, _ in selected] == protocol['original_query_ids'] and [m for _, m in selected] == protocol['model_indices'], 'selection changed')
    native = {}
    count = 0
    for count, (original, output) in enumerate(zip_longest(records(ROOT/POINT/'direction_requests.jsonl.xz'), records(ROOT/POINT/'direction_native.jsonl.xz')), 1):
        require(original is not None and output is not None and original['id'] == count-1, 'direction count/order')
        require(compact(original) == compact(output['input']), 'native input differs')
        if original['id'] in protocol['original_query_ids']:
            require(original['id'] not in native, 'duplicate direction')
            native[original['id']] = output
    require(count == 1100 and len(native) == 6, 'missing directions')
    wanted = {tuple(models[m]['key']): axis for axis, (_, m) in enumerate(selected)}
    sources, provenance = {}, {}
    with lzma.open(ROOT/RAW, 'rb') as stream:
        for line_number, literal in enumerate(stream, 1):
            if b'"current_query_proof"' not in literal:
                continue
            event = decode(literal)
            key = tuple(event[k] for k in ('episode', 'axis', 'axis_generation', 'leaf'))
            if event['frame_id'] == 193 and key in wanted:
                axis = wanted[key]
                require(axis not in provenance, 'duplicate current proof')
                provenance[axis] = current_rows(event, models[selected[axis][1]], axis)
                sources[axis] = dict(source_line=line_number, source_literal_sha256=hashlib.sha256(literal).hexdigest(), original_query_id=selected[axis][0])
    require(set(provenance) == set(range(6)), 'missing current proofs')
    requests = [request(axis, models[m], provenance[axis], native[qid], sources[axis]) for axis, (qid, m) in enumerate(selected)]
    output = run/'inputs'
    output.mkdir()
    files = {str(path.relative_to(run)): write(path, ''.join(compact(item)+'\n' for item in values))
             for path, values in ((output/'screen.jsonl', requests), (output/'current_rows.jsonl', [provenance[a] for a in range(6)]))}
    directory_fd = os.open(output, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory_fd)
    finally:
        os.close(directory_fd)
    receipt = dict(protocol_sha256=PROTOCOL_SHA, implementation_sha256=sha(Path(__file__)),
                   inputs_sha256={str(p): s for p, s in SOURCES.items()}, files=files,
                   selected=[dict(axis=a, original_query_id=i, matrix=m) for a, (i, m) in enumerate(selected)],
                   sources=[sources[a] for a in range(6)], all_275_complete_matrices_checked=True,
                   old_coefficient_rows_used=False, old_numerical_solve_fields_in_producer=False,
                   no_LP_or_GT_execution=True, written_fsync_reopen_verified=True,
                   extraction_wall_s=time.perf_counter()-started, H_s=0, source_gate_pass=False, full_offline_goal_pass=False)
    write(run/'prepare_receipt.json', json.dumps(receipt, ensure_ascii=False, indent=2, allow_nan=False)+'\n')
    return receipt


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True, type=Path)
    main(parser.parse_args().run.resolve())

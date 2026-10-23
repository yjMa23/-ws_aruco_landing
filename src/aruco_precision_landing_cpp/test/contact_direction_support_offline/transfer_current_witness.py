"""Transfer existing current-endpoint certificates; no LP and no clipping."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
from pathlib import Path
import time
from run_direction import ROOT, OLD, load, records, save, upward, matrix_sha


def sha(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1048576), b''):
            value.update(block)
    return value.hexdigest()


def finite(value):
    assert type(value) in (int, float) and math.isfinite(value), 'nonfinite certificate input'
    return F(value)


def certificate(problem, q, rows, weights):
    n, b = problem['columns'], problem['b']
    assert len(q) == n and len(problem['a']) == n*len(b)
    assert len(rows) == len(weights) and len(set(rows)) == len(rows)
    assert all(type(i) is int and 0 <= i < len(b) for i in rows)
    w = list(map(finite, weights))
    assert all(v >= 0 for v in w), 'negative existing certificate'
    rhs = sum((finite(b[i])*v for i, v in zip(rows, w)), F(0))
    residual = [finite(q[j])-sum((finite(problem['a'][i*n+j])*v
                                for i, v in zip(rows, w)), F(0)) for j in range(n)]
    exact = rhs+sum(map(abs, residual), F(0))
    dual = [0.]*len(b)
    for i, v in zip(rows, weights):
        dual[i] = v
    return dict(rows=rows, weights=weights, dual=dual, bound=upward(exact),
                rhs_exact=str(rhs), residual_exact=list(map(str, residual)), bound_exact=str(exact))


def transfer(record, model, source):
    started = time.monotonic()
    old, c = record['result'], record['context']
    p, n = model['problem'], model['problem']['columns']
    assert old['valid'] is False and old['status'] == 0 and old['highs_raw']['success'] is True
    assert (c['derivative'], c['branch'], c['control']) == (0, 0, 0), 'not the frozen current endpoint'
    assert len(old['dual']) == len(p['b']) and len(old['primal']) == n
    raw = list(map(finite, old['dual']))
    assert all(math.isfinite(v) for v in old['primal']) and any(v < 0 for v in raw)
    assert old['negative_dual_count'] == sum(v < 0 for v in raw)
    assert old['highs_raw']['status'] == 0 and old['bound'] is None and old['certified_bound'] is None
    marginals = list(map(finite, old['highs_raw']['ineqlin']['marginals']))
    assert len(marginals) == len(raw) and raw == [-v for v in marginals], 'raw marginal identity differs'
    key = [source[k] for k in ('episode', 'axis', 'axis_generation', 'leaf')]
    assert key == model['key'] and source['frame_id'] == 193 and source['record'] == 'current_query_proof'
    assert c['axis'] == key[1] and c['leaf'] == record['matrix'] == model['index']
    assert source['rhs_revision'] == model['rhs_revision'] and source['spec'] == model['spec']
    assert source['initial_rows'] == model['initial_rows'] and source['samples'] == model['samples']
    assert source['row_caps'] == model['row_caps'] and source['interval'] == model['interval']
    assert source['query_time'] <= source['time'] == source['observed_clock']
    assert record['matrix_sha256'] == model['matrix_sha256'] == matrix_sha(p)
    supports = [s for s in source['supports'] if s['derivative'] == 0 and s['sign'] == c['sign'] and s['tau'] == 0.]
    assert len(supports) == 1
    support = supports[0]
    candidates = [dict(source='ORIGINAL_SPARSE', **certificate(p, record['q'], support['rows'], support['weights']))]
    backend = support.get('backend')
    if backend and backend['valid'] is True and backend['status'] == 0:
        original = backend['dual']
        if len(original) == len(p['b'])-2*n and all(type(v) in (int, float) and math.isfinite(v) and v >= 0 for v in original):
            at = model['initial_rows']
            dual = original[:at]+[0.]*(2*n)+original[at:]
            ids = [i for i, v in enumerate(dual) if v != 0.]
            candidates.append(dict(source='ORIGINAL_NATIVE_BACKEND',
                                   **certificate(p, record['q'], ids, [dual[i] for i in ids])))
    chosen = min(candidates, key=lambda candidate: candidate['bound'])
    result = dict(valid=True, status=0, status_domain='SUPPORT_CERTIFICATE', iterations=0,
                  primal=old['primal'], dual=chosen['dual'], bound=chosen['bound'], certified_bound=chosen['bound'],
                  raw_dual_nonnegative=True, negative_dual_count=0, source='CURRENT_ENDPOINT_ORIGINAL_WITNESS_TRANSFER',
                  prepare_s=0., solve_s=0., certify_s=time.monotonic()-started, total_s=time.monotonic()-started,
                  discovery_result=old, transfer=dict(source_key=key, rhs_revision=source['rhs_revision'],
                  source_frame_id=source['frame_id'], source_spec=source['spec'], source_query_time=source['query_time'],
                  source_observed_clock=source['observed_clock'], source_time=source['time'], source_support=support,
                  selected_source=chosen['source'], candidates=candidates, selected_rows=chosen['rows'], selected_weights=chosen['weights']))
    out = dict(record, result=result)
    out['upper'] = upward(F(chosen['bound'])+finite(record['objective_pad'])+finite(record['additive'][1]))
    return out


def main(run):
    started = time.monotonic()
    protocol = load(run/'transfer_protocol_before_implementation.json')
    original = run/'highs_complete_raw.jsonl.xz'
    assert sha(original) == protocol['complete_discovery_raw_sha256']
    for name, digest in protocol['contract_sha256'].items():
        assert sha(ROOT/name) == digest, name
    frozen = load(OLD/'protocol_before_implementation.json')
    source_path = ROOT/frozen['input_raw']
    assert sha(source_path) == frozen['input_raw_sha256']
    models = {m['index']: m for m in records(run/'models.jsonl.xz') if m['record'] == 'model'}
    sources = {}
    for event in records(source_path):
        if event['record'] == 'current_query_proof' and event['frame_id'] == 193:
            key = tuple(event[k] for k in ('episode', 'axis', 'axis_generation', 'leaf'))
            assert key not in sources
            sources[key] = event
    assert len(models) == len(sources) == 275
    save(run/'certified_complete_before_execution.json', dict(source_sha256=sha(Path(__file__).resolve()),
         original_discovery_raw_sha256=sha(original), original_witness_raw=str(source_path),
         original_witness_raw_sha256=sha(source_path), models_sha256=sha(run/'models.jsonl.xz'),
         contract_sha256=protocol['contract_sha256'], no_new_LP=True, no_clip=True, H_s=0))
    count, transferred = 0, []
    target = run/'certified_complete_raw.jsonl.xz'
    with lzma.open(original, 'rt') as input_stream, lzma.open(target, 'xt', preset=1) as output:
        for count, line in enumerate(input_stream, 1):
            record = json.loads(line)
            assert record['id'] == count-1
            if record['result']['valid']:
                output.write(line)
                continue
            model = models[record['matrix']]
            out = transfer(record, model, sources[tuple(model['key'])])
            out['result']['transfer'].update(source_raw=str(source_path), source_raw_sha256=frozen['input_raw_sha256'])
            output.write(json.dumps(out, allow_nan=False)+'\n')
            transferred.append(record['id'])
    save(run/'certified_complete_execution.json', dict(records=count, transferred_ids=transferred,
         untouched_records=count-len(transferred), original_discovery_raw_sha256=sha(original),
         raw_sha256=sha(target), full_prepare_transfer_encoding_wall_s=time.monotonic()-started,
         no_new_LP=True, no_clip=True, H_s=0, full_source_gate_pass=False, full_offline_goal_pass=False))
    assert count == 39600 and len(transferred) == 17
    print(json.dumps(dict(records=count, transferred=len(transferred), no_new_LP=True)), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True, type=Path)
    main(parser.parse_args().run.resolve())

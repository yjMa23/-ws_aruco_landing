"""Prepare exactly twelve preregistered original groups, no new optimization."""
import argparse
from collections import defaultdict
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
from pathlib import Path
from verify_union import need, rows


def digest(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def outward(value):
    x = float(value)
    return [math.nextafter(x, -math.inf), math.nextafter(x, math.inf)]


def main():
    p = argparse.ArgumentParser(); p.add_argument('--root', type=Path, required=True); p.add_argument('--output', type=Path, required=True)
    a = p.parse_args(); root = a.root.resolve()
    names = dict(models='build/contact_direction_matched_support_20261023/models.jsonl.xz',
                 battery='build/contact_primal_stream_20261023/inputs/battery.jsonl',
                 raw='build/contact_direction_matched_support_20261023/certified_complete_raw.jsonl.xz',
                 report='build/contact_direction_matched_support_20261023/certified_complete_independent_report.json')
    expected = dict(models='ee4cd459c6f692b8b72c403dd23d30aabe3b877bf3c57886d3bb4ef123b61da8',
                    battery='6708c64e592f82a96d3e78199c5fdcea15a1257a75039c3710850fe1edce1b12',
                    raw='3c790f53ea767f981084d33df3dc2b4e2251210a9cb4c89f413de33048faa3c1',
                    report='15455e797d92b79eaf0d37eb2d6fa60a271ca8864181183e9b2f50a804f57431')
    need(all(digest(root/path) == expected[key] for key, path in names.items()), 'FROZEN_ORIGINAL_INPUTS')
    with lzma.open(root/names['models'], 'rt') as stream:
        old = {m['index']: m for m in map(json.loads, stream) if m.get('record') == 'model'}
    with (root/names['battery']).open() as stream:
        states = {m['model_index']: m for m in map(json.loads, stream) if m.get('kind') == 'state_193'}
    need(set(old) == set(states) == set(range(275)), 'ALL_275')
    models = []
    for i in range(275):
        m, state = old[i], states[i]
        need(all(m[k] == state[k] for k in ('problem', 'key', 'frame_id', 'rhs_revision', 'samples', 'matrix_sha256', 'spec')), 'FULL_ORIGINAL_IDENTITY')
        query = state['queries'][0]
        need(query['context'] == dict(derivative=0, kind='current', sign=1, tau=0.), 'ORIGINAL_Q0')
        models.append(dict(id=i, axis=m['key'][1], revision=m['rhs_revision'], problem=m['problem'], q0=query['q'],
                           scale=m['spec']['scale'], shift=state['current_time']-state['model_reference'], frequency=m['spec']['frequency'],
                           key=m['key'], frame_id=m['frame_id'], samples=m['samples'], matrix_sha256=m['matrix_sha256'], original_spec=m['spec'],
                           observed_time=state['current_time'], reference_time=state['model_reference']))
    report = json.loads((root/names['report']).read_bytes()); need(report['pass_math'] is True and report['queries'] == 39600, 'OLD_QUALIFIED_ORACLE')
    proofs = report['proofs']; groups = defaultdict(list); oracle_cost = 0.
    with lzma.open(root/names['raw'], 'rt') as stream:
        count = 0
        for record, proof in zip(map(json.loads, stream), proofs):
            count += 1; context = record['context']
            if (context['derivative'], context['branch'], context['control']) != (0, 0, 0):
                continue
            leaf = context['leaf']; model = models[leaf]; n = model['problem']['columns']; result = record['result']
            need(proof['id'] == record['id'] and proof['pass'] is True and record['matrix_sha256'] == model['matrix_sha256'], 'OLD_PROOF_IDENTITY')
            # 旧连续核λ对应原完整P（其中已有原盒行）；新显式追加的单位盒只补零权重。
            dual = result['dual']; need(len(dual) == len(model['problem']['b']) and all(x >= 0 and math.isfinite(x) for x in dual), 'ORIGINAL_NONNEGATIVE_DUAL')
            point = list(map(F, proof['lower_point_exact'])); matrix, bounds = rows(model)
            need(len(point) == n and all(sum((x*y for x, y in zip(row, point)), F(0)) <= b for row, b in zip(matrix, bounds)), 'STRICT_OLD_ORIGINAL_POINT')
            constant = F(record['objective_pad'])+F(record['additive'][1])
            lower = sum((F(x)*y for x, y in zip(record['q'], point)), F(0))+constant
            need(lower == F(proof['lower_exact'])+constant, 'SAME_OBJECTIVE')
            q = dict(leaf=leaf, revision=model['revision'], q=record['q'], dual=dual+[0.]*(2*n),
                     point_exact=list(map(str, point)), constant_exact=str(constant), constant_interval=outward(constant),
                     lower_interval=outward(lower), original_query_id=record['id'], original_context=context,
                     original_additive=record['additive'], original_objective_pad=record['objective_pad'], original_upper=record['upper'],
                     original_total_s=result['total_s'])
            groups[(context['axis'], context['derivative'], context['branch'], context['sign'], context['control'])].append(q)
            oracle_cost += result['total_s']
        need(count == len(proofs) == 39600 and next(stream, None) is None, 'FULL_OLD_STREAM')
    output_groups = []
    for context, queries in sorted(groups.items()):
        queries.sort(key=lambda q: q['leaf']); need({q['leaf'] for q in queries} == {m['id'] for m in models if m['axis'] == context[0]}, 'FULL_AXIS_COVERAGE')
        output_groups.append(dict(axis=context[0], context=list(context), queries=queries))
    need(len(output_groups) == 12 and sum(len(g['queries']) for g in output_groups) == 550, 'FIXED_12_GROUPS')
    data = dict(generation=1, observed=1009.65, now=1009.65, deadline=1009.70, models=models, groups=output_groups,
                original_inputs={names[k]: expected[k] for k in names}, old_oracle_discovery_total_s=oracle_cost,
                new_lp_calls=0, retrospective_only=True, source_gate_pass=False)
    with a.output.open('x') as stream:
        json.dump(data, stream, separators=(',', ':'), allow_nan=False); stream.write('\n')
    print(json.dumps(dict(models=275, groups=12, obligations=550, sha256=digest(a.output), old_oracle_discovery_total_s=oracle_cost, new_lp_calls=0)))


if __name__ == '__main__':
    main()

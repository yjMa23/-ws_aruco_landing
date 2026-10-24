"""Only original paid DS certificates; fixed evaluation L never enters producer."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
from pathlib import Path


def need(ok, why):
    if not ok:
        raise ValueError(why)


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1 << 20), b''):
            h.update(block)
    return h.hexdigest()


def enclosing(value):
    x = float(value); exact = F(x)
    if exact == value:
        return [x, x]
    return [x, math.nextafter(x, math.inf)] if exact < value else [math.nextafter(x, -math.inf), x]


def screen_records(records):
    need(len(records) == 7, 'SCREEN_CASES_PLUS_FOOTER')
    cases, summary = records[:-1], records[-1]
    need(all(x.get('record') == 'joint_case' and type(x.get('id')) is int and type(x.get('model_index')) is int for x in cases), 'SCREEN_CASE_TYPES')
    need([x['id'] for x in cases] == list(range(6)), 'SCREEN_CASE_ORDER')
    need(summary.get('record') == 'battery_preparation_summary' and all(type(summary.get(k)) is int for k in ('cases', 'queries', 'phase_cases')) and
         summary['cases'] == 6 and summary['queries'] == sum(len(x['queries']) for x in cases) == 120 and summary['phase_cases'] == 0, 'SCREEN_SUMMARY')
    return cases, summary


def strict(model, point):
    p = model['problem']; n = p['columns']; need(len(point) == n and all(abs(x) <= 1 for x in point), 'STRICT_UNITBOX')
    need(all(sum((F(p['a'][i*n+k])*point[k] for k in range(n)), F(0)) <= F(b) for i, b in enumerate(p['b'])), 'STRICT_ORIGINAL_P')


def oracle(model, target, constant, weights, point, source):
    p = model['problem']; n = p['columns']; point = list(map(F, point)); strict(model, point)
    need(len(weights) in (len(p['b']), len(p['b'])+2*n) and all(type(w) in (int, float) and math.isfinite(w) and w >= 0 for w in weights), 'ORACLE_NONNEGATIVE')
    weights = list(weights)+[0.]*(len(p['b'])+2*n-len(weights))
    return dict(leaf=model['id'], revision=model['revision'], q=target, constant_exact=str(constant), constant_interval=enclosing(constant),
                dual=weights, point_exact=list(map(str, point)), point_interval=[enclosing(x) for x in point], oracle_admitted=True, oracle_source=source)


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--root', type=Path, required=True); parser.add_argument('--output', type=Path, required=True)
    a = parser.parse_args(); root = a.root.resolve(); base = root/'build'; paths = {
        'current': base/'contact_union_enclosure_20261024/actual_screen/input.json',
        'screen': base/'contact_primal_stream_20261023/inputs/screen.jsonl',
        'continuous_raw': base/'contact_direction_matched_support_20261023/certified_complete_raw.jsonl.xz',
        'continuous_report': base/'contact_direction_matched_support_20261023/certified_complete_independent_report.json',
    }
    fixed = dict(current='ce222d1becd997ce62c59b15c8bcfc347cb136e72193f32ec9713113fcdb9479',
                 screen='52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec',
                 continuous_raw='3c790f53ea767f981084d33df3dc2b4e2251210a9cb4c89f413de33048faa3c1',
                 continuous_report='15455e797d92b79eaf0d37eb2d6fa60a271ca8864181183e9b2f50a804f57431')
    audit = json.loads((base/'contact_joint_workload_audit_20261024/before_execution.json').read_bytes())['files']
    for folder in ('contact_direct_future_support_20261023', 'contact_endpoint_curvature_envelope_20261023'):
        for name in ('support_raw.jsonl.xz', 'independent_report.json'):
            key = folder+'/'+name; paths[key] = base/key; fixed[key] = audit[str(paths[key].relative_to(root))]
    need(all(sha(path) == fixed[key] for key, path in paths.items()), 'ORIGINAL_FROZEN_FILES')
    original = json.loads(paths['current'].read_bytes()); models = original['models']; groups = []
    for g in original['groups']:
        queries = [oracle(models[q['leaf']], q['q'], F(q['constant_exact']), q['dual'], q['point_exact'], dict(kind='ORIGINAL_CURRENT_DS', query=q['original_query_id'])) for q in g['queries']]
        groups.append(dict(axis=g['axis'], cohort='current_control', context=g['context'], members=[q['leaf'] for q in queries], queries=queries))
    screen, screen_summary = screen_records([json.loads(line) for line in paths['screen'].read_bytes().splitlines()])
    selected = {x['model_index'] for x in screen}; need(selected == {0, 1, 78, 96, 107, 268}, 'SIX_ORIGINAL_MODELS')
    lookup = {}; report = json.loads(paths['continuous_report'].read_bytes()); need(report['pass_math'] is True, 'QUALIFIED_DS_CONTINUOUS')
    with lzma.open(paths['continuous_raw'], 'rt') as stream:
        count = 0
        for row, proof in zip(map(json.loads, stream), report['proofs']):
            count += 1; c = row['context']
            if c['leaf'] in selected and c['branch'] == c['control'] == 0 and c['derivative'] in (0, 1, 2):
                need(proof['pass'] is True and row['result']['valid'] is True and row['result']['status'] == 0, 'QUALIFIED_CURRENT_ORACLE')
                lookup[(c['leaf'], 'current', c['derivative'], c['sign'], 0.)] = (row, proof)
        need(count == 39600, 'ALL_OLD_CONTINUOUS')
    for folder in ('contact_direct_future_support_20261023', 'contact_endpoint_curvature_envelope_20261023'):
        report = json.loads(paths[folder+'/independent_report.json'].read_bytes()); need(report['pass_math'] is True, 'QUALIFIED_DS_ENDPOINT')
        with lzma.open(paths[folder+'/support_raw.jsonl.xz'], 'rt') as stream:
            count = 0
            for row, proof in zip(map(json.loads, stream), report['support_proofs']):
                count += 1; c = row['context']
                if c['leaf'] in selected:
                    need(proof['pass'] is True and row['result']['valid'] is True and row['result']['status'] == 0, 'QUALIFIED_ENDPOINT_ORACLE')
                    key = (c['leaf'], 'future', 0, c['sign'], c['tau']); need(key not in lookup, 'NO_DUPLICATE_ENDPOINT'); lookup[key] = (row, proof)
            need(count == report['queries'], 'FULL_ENDPOINT_FILE')
    for case in screen:
        leaf = case['model_index']; m = models[leaf]
        need(all(case[k] == m[k] for k in ('problem', 'matrix_sha256', 'frame_id', 'samples')) and case['rhs_revision'] == m['revision'], 'SCREEN_FULL_P_VERSION')
        for q in case['queries']:
            c = q['context']; row, proof = lookup[(leaf, c['kind'], c['derivative'], c['sign'], c['tau'])]
            need(row['matrix_sha256'] == m['matrix_sha256'] and row.get('rhs_revision', m['revision']) == m['revision'], 'ORACLE_CURRENT_P')
            x = oracle(m, q['q'], F(0), row['result']['dual'], proof['lower_point_exact'], dict(kind='QUALIFIED_DS', original_query=row['id'], original_q=row['q'], original_context=row['context']))
            x.update(fixed_case=case['id'], fixed_query=q['id'])
            groups.append(dict(axis=m['axis'], cohort='state_screen', context=[m['axis'], q['id'], c['derivative'], c['sign'], c['tau']], members=[leaf], queries=[x]))
    need(len(models) == 275 and len(groups) == 132 and sum(len(g['queries']) for g in groups) == 670, 'ALL_670')
    data = {k: original[k] for k in ('generation', 'observed', 'now', 'deadline')}
    data.update(models=models, groups=groups, original_screen_summary=screen_summary, original_inputs={str(p.relative_to(root)): fixed[k] for k, p in paths.items()},
                old_oracle_cost_is_prepaid=True, independent_fixed_L_not_in_producer=True, source_gate_pass=False)
    with a.output.open('x') as stream:
        json.dump(data, stream, separators=(',', ':'), allow_nan=False); stream.write('\n')
    print(json.dumps(dict(models=275, groups=132, obligations=670, input_sha256=sha(a.output), new_LP_source_calls=0)))


if __name__ == '__main__':
    main()

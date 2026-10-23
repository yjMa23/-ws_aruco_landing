"""Independent exact-rational expansion of original leaves and block proofs. No LP."""
import argparse
from collections import Counter
from fractions import Fraction as F
from functools import lru_cache
import hashlib
import json
import math
from pathlib import Path
from wire import frames


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def exact(x):
    need(type(x) in (int, float) and math.isfinite(x), 'FINITE_NUMBER')
    return F(x)


def pair(a):
    need(type(a) is list and len(a) == 2, 'INTERVAL_SHAPE')
    lo, hi = map(exact, a)
    need(lo <= hi, 'INTERVAL_ORDER')
    return lo, hi


def inside(a, value):
    lo, hi = pair(a)
    need(lo <= value <= hi, 'EXACT_CONTAINMENT')


def product(a, b):
    values = [x*y for x in a for y in b]
    return min(values), max(values)


def sigma(box, direction):
    return sum((product(b, d)[1] for b, d in zip(box, direction)), F(0))


def transform(m, output):
    """Build exact T/R by algebra on recorded binary64 coordinate parameters."""
    n = m['problem']['columns']
    q, scale = list(map(exact, m['q0'])), list(map(exact, m['scale']))
    c, s, t = exact(output['cosine']), exact(output['sine']), exact(m['shift'])
    need(n in (2, 7) and len(q) == len(scale) == n and q[0] > 0 and all(v > 0 for v in scale), 'COORDINATE_DOMAIN')
    def apply(x, inverse):
        z = [F(0)]*n
        if inverse:
            z[1] = x[1]/scale[1]
            if n == 7:
                d = c*c+s*s
                need(d > 0, 'COORDINATE_SINGULAR')
                z[2] = (c*(x[2]-t*x[5])+s*(x[3]-t*x[4]))/d/scale[2]
                z[3] = (-s*(x[2]-t*x[5])+c*(x[3]-t*x[4]))/d/scale[3]
                z[4] = (c*x[4]-s*x[5])/d/scale[4]
                z[5] = -(s*x[4]+c*x[5])/d/scale[5]
                z[6] = x[6]
            z[0] = (x[0]-sum((q[k]*z[k] for k in range(1, n)), F(0)))/q[0]
        else:
            z[0] = sum((a*b for a, b in zip(q, x)), F(0))
            z[1] = scale[1]*x[1]
            if n == 7:
                e, f = scale[4]*x[4], -scale[5]*x[5]
                z[4], z[5] = c*e+s*f, -s*e+c*f
                z[2] = c*scale[2]*x[2]-s*scale[3]*x[3]+t*z[5]
                z[3] = s*scale[2]*x[2]+c*scale[3]*x[3]+t*z[4]
                z[6] = x[6]
        return z
    matrices = []
    for inverse in (False, True):
        columns = [apply([F(int(i == k)) for i in range(n)], inverse) for k in range(n)]
        matrices.append([[columns[k][j] for k in range(n)] for j in range(n)])
    a, b = matrices
    need(all(sum((a[i][k]*b[k][j] for k in range(n)), F(0)) == int(i == j) for i in range(n) for j in range(n)), 'EXACT_INVERSE')
    for name, matrix in zip(('forward', 'inverse'), matrices):
        need(len(output[name]) == n and all(len(row) == n for row in output[name]), 'MATRIX_SHAPE')
        for i in range(n):
            for j in range(n):
                inside(output[name][i][j], matrix[i][j])
    return matrices


def rows(m):
    p = m['problem']; n = p['columns']
    need(type(n) is int and n in (2, 7) and len(p['a']) == n*len(p['b']), 'ORIGINAL_SHAPE')
    a = [list(map(exact, p['a'][i*n:(i+1)*n])) for i in range(len(p['b']))]
    b = list(map(exact, p['b']))
    for k in range(n):
        for sign in (1, -1):
            a.append([F(sign if i == k else 0) for i in range(n)]); b.append(F(1))
    return a, b


def check_contraction(output, input_box, row, rhs):
    n = len(input_box)
    need(all(len(output[k]) == n for k in ('box', 'lower', 'upper')), 'BOX_PROOF_SHAPE')
    for k, (out, original) in enumerate(zip(output['box'], input_box)):
        lo, hi = pair(out)
        need(original[0] <= lo <= hi <= original[1], 'BOX_INTERSECTION')
        for name, value, unchanged in (('lower', lo, original[0]), ('upper', hi, original[1])):
            index = output[name][k]
            need(type(index) is int and -1 <= index < len(rhs), 'BOUND_ROW_ID')
            if index == -1:
                need(value == unchanged, 'UNCHANGED_BOX_FACE'); continue
            a = row(index)
            need((a[k] < 0 if name == 'lower' else a[k] > 0), 'BOUND_ROW_SIGN')
            remainder = rhs[index]-sum((min(a[j]*input_box[j][0], a[j]*input_box[j][1]) for j in range(n) if j != k), F(0))
            bound = remainder/a[k]
            need(value <= bound if name == 'lower' else value >= bound, 'OUTWARD_CONTRACTION')
    return list(map(pair, output['box']))


def verify(data, records):
    models = data['models']; count = len(models)
    need(type(data['generation']) is int and data['generation'] > 0 and 0 <= data['now']-data['observed'] <= .05 and data['now'] <= data['deadline'], 'FRAME_CLOCK')
    need([m['id'] for m in models] == list(range(count)), 'LEAF_ORDER')
    need(all(type(m['revision']) is int and m['revision'] >= 0 for m in models), 'REVISION_TYPE')
    original = [rows(m) for m in models]
    leaf_records, nodes, shifted, inverses = {}, {}, {}, {}
    visits, certs, group_results = {}, {}, {}
    @lru_cache(maxsize=None)
    def shifted_row(leaf, row):
        n = models[leaf]['problem']['columns']; r = inverses[leaf]
        return [sum((original[leaf][0][row][j]*r[j][k] for j in range(n)), F(0)) for k in range(n)]
    groups = data['groups']; qmaps = [{q['leaf']: q for q in group['queries']} for group in groups]
    for group, qmap in zip(groups, qmaps):
        need(len(qmap) == len(group['queries']) and set(qmap) == {m['id'] for m in models if m['axis'] == group['axis']}, 'COMPLETE_AXIS_GROUP')
        for i, q in qmap.items():
            need(type(q['revision']) is int and q['revision'] == models[i]['revision'], 'QUERY_VERSION')
            need(len(q['q']) == models[i]['problem']['columns'], 'DIRECTION_DIMENSION')
            constant = F(q['constant_exact']); inside(q['constant_interval'], constant)
    for record in records:
        kind = record['record']
        if kind == 'leaf':
            i = record['id']; need(type(i) is int and i not in leaf_records and 0 <= i < count, 'UNIQUE_LEAF')
            m = models[i]; n = m['problem']['columns']; a, b = original[i]
            forward, inverses[i] = transform(m, record)
            old_box = check_contraction(record['original'], [(F(-1), F(1))]*n, lambda j: a[j], b[:len(m['problem']['b'])])
            projected = list(map(pair, record['projected']))
            for k in range(n):
                lo = sum((min(forward[k][j]*x for x in old_box[j]) for j in range(n)), F(0))
                hi = sum((max(forward[k][j]*x for x in old_box[j]) for j in range(n)), F(0))
                need(projected[k][0] <= lo <= hi <= projected[k][1], 'PROJECTED_BOX')
            shifted[i] = check_contraction(record['shifted'], projected, lambda j: shifted_row(i, j), b)
            leaf_records[i] = record
        elif kind == 'node':
            need(len(leaf_records) == count, 'LEAVES_BEFORE_TREE')
            i = record['id']; need(type(i) is int and i == len(nodes), 'NODE_ORDER')
            members = record['members']; need(members and len(set(members)) == len(members) and all(type(j) is int and 0 <= j < count for j in members), 'NODE_MEMBERS')
            partition = {(models[j]['axis'], models[j]['problem']['columns'], len(models[j]['problem']['b'])) for j in members}
            need(len(partition) == 1, 'NODE_ROW_NAMESPACE'); n = models[members[0]]['problem']['columns']
            need(len(record['box']) == n, 'NODE_BOX_SHAPE')
            for j in members:
                for big, small in zip(map(pair, record['box']), shifted[j]):
                    need(big[0] <= small[0] <= small[1] <= big[1], 'NODE_BOX_COVERAGE')
            nodes[i] = record
        elif kind == 'visit':
            g, leaf = record['group'], record['leaf']; need(type(g) is int and 0 <= g < len(groups), 'GROUP_ID')
            bank = visits.setdefault(g, []); need(leaf not in bank and leaf in qmaps[g], 'ORACLE_SINGLE_VISIT')
            q = qmaps[g][leaf]; a, b = original[leaf]; n = models[leaf]['problem']['columns']
            point = list(map(F, q['point_exact'])); need(len(point) == n, 'STRICT_POINT_DIMENSION')
            need(all(sum((x*y for x, y in zip(row, point)), F(0)) <= bound for row, bound in zip(a, b)), 'STRICT_ORIGINAL_LEAF_POINT')
            low = sum((exact(x)*y for x, y in zip(q['q'], point)), F(0))+F(q['constant_exact'])
            inside(q['lower_interval'], low); need(exact(record['lower']) == pair(q['lower_interval'])[0], 'ORIGINAL_LEAF_LOWER')
            w = list(map(exact, q['dual'])); need(len(w) == len(b) and all(x >= 0 for x in w), 'NONNEGATIVE_ORIGINAL_DUAL')
            residual = [exact(q['q'][k])-sum((row[k]*x for row, x in zip(a, w)), F(0)) for k in range(n)]
            upper = sum((x*y for x, y in zip(w, b)), F(0))+sum(map(abs, residual), F(0))+F(q['constant_exact'])
            need(exact(record['upper']) >= upper >= low, 'LEAF_SUPPORT_CERTIFICATE'); bank.append(leaf)
        elif kind == 'bound':
            g, serial = record['group'], record['certificate']; bank = certs.setdefault(g, {})
            need(serial == len(bank), 'CERTIFICATE_ORDER'); node = nodes[record['node']]; source = record['source']
            need(source in visits.get(g, []), 'VISITED_ORACLE_ONLY'); qmap = qmaps[g]
            need(set(node['members']) <= set(qmap), 'NODE_QUERY_CONTEXT')
            if record['kind'] == 'leaf':
                need(node['members'] == [source], 'LEAF_CERTIFICATE_NAMESPACE')
                v = next(x for x in records if x['record'] == 'visit' and x['group'] == g and x['leaf'] == source)
                need(record['upper'] == v['upper'], 'LEAF_BOUND_IDENTITY')
            else:
                need(record['kind'] == 'block', 'BOUND_KIND'); w = list(map(exact, qmap[source]['dual']))
                need(len(w) == len(original[node['members'][0]][1]) and all(x >= 0 for x in w), 'BLOCK_NONNEGATIVE')
                touched = {r['row']: r for r in record['rows']}
                need(len(touched) == len(record['rows']) and set(touched) == {k for k, x in enumerate(w) if x != 0}, 'ALL_NONZERO_ROWS')
                n = len(node['box']); qstar = []
                for value in record['direction']:
                    lo, hi = pair(value); need(lo == hi, 'POINT_NODE_DIRECTION'); qstar.append(lo)
                need(len(qstar) == n, 'NODE_DIRECTION_SHAPE')
                for row, r in touched.items():
                    need(len(r['coefficients']) == n, 'NODE_ROW_SHAPE')
                    for leaf in node['members']:
                        need(exact(r['rhs']) >= original[leaf][1][row], 'NODE_RHS_COVERAGE')
                        for interval, value in zip(r['coefficients'], shifted_row(leaf, row)):
                            inside(interval, value)
                for leaf in node['members']:
                    q = qmap[leaf]
                    diff = [sum((inverses[leaf][j][k]*exact(q['q'][j]) for j in range(n)), F(0))-qstar[k] for k in range(n)]
                    spread = F(q['constant_exact'])+sigma(shifted[leaf], [(x, x) for x in diff])
                    need(exact(record['constant']) >= spread, 'DIRECTION_CONSTANT_SPREAD')
                residual = []
                for k in range(n):
                    lo = qstar[k]-sum((w[i]*pair(r['coefficients'][k])[1] for i, r in touched.items()), F(0))
                    hi = qstar[k]-sum((w[i]*pair(r['coefficients'][k])[0] for i, r in touched.items()), F(0))
                    out = pair(record['residual'][k]); need(out[0] <= lo <= hi <= out[1], 'BLOCK_RESIDUAL'); residual.append(out)
                rhs = sum((w[i]*exact(r['rhs']) for i, r in touched.items()), F(0))
                need(exact(record['rhs']) >= rhs, 'BLOCK_RHS')
                need(exact(record['upper']) >= rhs+sigma(list(map(pair, node['box'])), residual)+exact(record['constant']), 'BLOCK_UPPER')
            bank[serial] = record
        elif kind == 'group':
            g = record['id']; need(g not in group_results and record['visited'] == visits[g], 'GROUP_VISITS')
            qmap = qmaps[g]; coverage = Counter(); upper = None
            low_records = [r for r in records if r['record'] == 'visit' and r['group'] == g]
            lower = max(exact(r['lower']) for r in low_records)
            need(exact(record['lower']) == lower and record['lower_leaf'] in [r['leaf'] for r in low_records if exact(r['lower']) == lower], 'GLOBAL_LOWER')
            for entry in record['frontier']:
                cert = certs[g][entry['certificate']]; need(cert['node'] == entry['node'], 'FRONTIER_CERTIFICATE')
                coverage.update(nodes[entry['node']]['members']); u = exact(cert['upper']); upper = u if upper is None else max(upper, u)
                need(type(entry['pruned']) is bool and (not entry['pruned'] or u < lower), 'STRICT_DOMINANCE')
            need(set(coverage) == set(qmap) and all(v == 1 for v in coverage.values()), 'DISJOINT_COMPLETE_FRONTIER')
            need(exact(record['upper']) == upper and upper >= lower, 'GLOBAL_UPPER')
            tight = upper-lower <= F(1e-7)*max(F(1), abs(lower))
            need(record['tight'] is tight, 'GLOBAL_TIGHTNESS'); group_results[g] = record
        elif kind != 'summary':
            raise ValueError('UNKNOWN_RECORD')
    need(set(leaf_records) == set(range(count)) and set(group_results) == set(range(len(groups))), 'COMPLETE_OUTPUT')
    for node in nodes.values():
        if len(node['members']) == 1:
            need(node['left'] == node['right'] == -1, 'LEAF_TREE')
        else:
            members = node['members']; middle = len(members)//2
            need(nodes[node['left']]['members'] == members[:middle] and nodes[node['right']]['members'] == members[middle:], 'FIXED_BINARY_SPLIT')
    summaries = [r for r in records if r['record'] == 'summary']; need(len(summaries) == 1 and records[-1] == summaries[0], 'FINAL_SUMMARY')
    summary = summaries[0]; obligations = sum(len(m) for m in qmaps); access = sum(len(v) for v in visits.values())
    need(summary['models'] == count and summary['groups'] == len(groups) and summary['obligations'] == obligations and summary['visits'] == access, 'SUMMARY_COUNTS')
    reduction = access*5 <= obligations; tight = all(r['tight'] for r in group_results.values())
    need(summary['pass_reduction'] is reduction and summary['tight'] is tight and summary['new_lp_calls'] == 0 and summary['source_gate_pass'] is False, 'SUMMARY_GATES')
    return dict(pass_math=True, models=count, groups=len(groups), obligations=obligations, visits=access,
                pass_tightness=tight, pass_reduction=reduction, source_gate_pass=False,
                exact_shifted_rows=shifted_row.cache_info().currsize,
                group_results=list(group_results.values()))


def main():
    p = argparse.ArgumentParser()
    for key in ('input', 'raw', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); raw = a.raw.read_bytes(); result = verify(json.loads(a.input.read_bytes()), frames(raw))
    result['raw_sha256'] = hashlib.sha256(raw).hexdigest()
    result['input_sha256'] = hashlib.sha256(a.input.read_bytes()).hexdigest()
    with a.output.open('x') as out:
        json.dump(result, out, indent=2); out.write('\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'group_results'}))


if __name__ == '__main__':
    main()

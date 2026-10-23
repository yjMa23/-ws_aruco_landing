"""Read-only universal-lambda lower floor for twelve already recorded roots."""
import argparse
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
from verify_union import need, exact, rows, transform, pair
from wire import frames


def main():
    p = argparse.ArgumentParser()
    for key in ('input', 'raw', 'qualified', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); input_raw = a.input.read_bytes(); raw = a.raw.read_bytes()
    sha = lambda b: hashlib.sha256(b).hexdigest()
    qualified = json.loads(a.qualified.read_bytes())
    need(qualified['pass_math'] is True and qualified['input_sha256'] == sha(input_raw) and qualified['raw_sha256'] == sha(raw), 'QUALIFIED_SAME_RAW')
    data = json.loads(input_raw); records = frames(raw)
    leaves = {r['id']: r for r in records if r['record'] == 'leaf'}
    nodes = {r['id']: r for r in records if r['record'] == 'node'}
    forward = {i: transform(m, leaves[i])[0] for i, m in enumerate(data['models'])}
    original = {i: rows(m) for i, m in enumerate(data['models'])}
    result = []; checked = 0
    for g, group in enumerate(data['groups']):
        members = {q['leaf'] for q in group['queries']}
        root = next(r for r in records if r['record'] == 'bound' and r['group'] == g and set(nodes[r['node']]['members']) == members)
        need(root['kind'] in ('leaf', 'block'), 'ROOT_KIND')
        direction = [pair(x)[0] for x in root['direction']] if root['kind'] == 'block' else None
        floor, witness, old_lower, old_upper = None, None, None, None
        for q in group['queries']:
            i = q['leaf']; matrix, rhs = original[i]; n = len(q['q'])
            point = list(map(F, q['point_exact'])); w = list(map(exact, q['dual']))
            need(len(point) == n and len(w) == len(rhs) and all(x >= 0 for x in w), 'ORIGINAL_DIMENSION_NONNEGATIVE')
            need(all(sum((x*y for x, y in zip(row, point)), F(0)) <= b for row, b in zip(matrix, rhs)), 'STRICT_ORIGINAL_POINT')
            residual = [exact(q['q'][k])-sum((row[k]*weight for row, weight in zip(matrix, w)), F(0)) for k in range(n)]
            upper = sum((weight*b for weight, b in zip(w, rhs)), F(0))+sum(map(abs, residual), F(0))+F(q['constant_exact'])
            lower = sum((exact(x)*y for x, y in zip(q['q'], point)), F(0))+F(q['constant_exact'])
            need(lower <= upper <= exact(q['original_upper']), 'ORIGINAL_CERTIFICATE')
            old_lower = lower if old_lower is None else max(old_lower, lower)
            old_upper = upper if old_upper is None else max(old_upper, upper)
            z = [sum((x*y for x, y in zip(row, point)), F(0)) for row in forward[i]]
            for value, box in zip(z, nodes[root['node']]['box']):
                lo, hi = pair(box); need(lo <= value <= hi, 'EXACT_ROOT_POINT')
            # 单叶根输出原坐标证书，没有聚合q_N/c_N；其原点下界也适用于任意原λ。
            candidate = (sum((x*y for x, y in zip(direction, z)), F(0))+exact(root['constant'])
                         if direction is not None else lower)
            if floor is None or candidate > floor:
                floor, witness = candidate, i
            checked += 1
        excess = floor-old_upper; tolerance = F(1e-7)*max(F(1), abs(old_upper))
        result.append(dict(group=g, context=group['context'], root=root['node'], kind=root['kind'], witness_leaf=witness,
                           universal_lambda_floor_exact=str(floor), original_lower_exact=str(old_lower), original_upper_exact=str(old_upper),
                           excess_exact=str(excess), excess=float(excess), threshold_exact=str(tolerance),
                           representation_obstruction=excess > tolerance, chosen_upper=root['upper']))
    need(a.input.read_bytes() == input_raw and a.raw.read_bytes() == raw, 'INPUTS_UNCHANGED')
    report = dict(pass_diagnosis=True, strict_points_and_nonnegative_certificates_checked=checked, roots=len(result),
                  obstructions=sum(r['representation_obstruction'] for r in result), details=result,
                  input_sha256=sha(input_raw), raw_sha256=sha(raw), new_lp_qr_source_calls=0,
                  source_gate_pass=False, physical_impossibility_proven=False)
    with a.output.open('x') as out:
        json.dump(report, out, indent=2); out.write('\n')
    print(json.dumps({k: v for k, v in report.items() if k != 'details'}))


if __name__ == '__main__':
    main()

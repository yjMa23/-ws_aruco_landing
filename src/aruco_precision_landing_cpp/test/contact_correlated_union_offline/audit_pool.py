"""Read-only exact finite-pool limitations and original row-family census."""
import argparse
from collections import Counter
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
from verify_correlated import need, problem, finite
from wire import frames


def rank(rows):
    a = [row[:] for row in rows]
    if not a:
        return 0
    pivot = 0
    for column in range(len(a[0])):
        source = next((i for i in range(pivot, len(a)) if a[i][column]), None)
        if source is None:
            continue
        a[pivot], a[source] = a[source], a[pivot]; value = a[pivot][column]
        a[pivot] = [x/value for x in a[pivot]]
        for i in range(pivot+1, len(a)):
            value = a[i][column]
            a[i] = [x-value*y for x, y in zip(a[i], a[pivot])]
        pivot += 1
        if pivot == len(a):
            break
    return pivot


def analyze(data, records):
    original = list(map(problem, data['models'])); details = []; counterexample = None
    for index, group in enumerate(data['groups']):
        record = records[index]; need(record['record'] == 'group' and record['tight'] is True, 'QUALIFIED_GROUP')
        qmap = {q['leaf']: q for q in group['queries']}; pools = record['pools']; families = Counter(); weights = set(); ranks = Counter()
        for pool in pools:
            if pool['source'] < 0:
                continue
            source = pool['source']; ids = tuple(row for row, value in pool['weights']); families[ids] += 1
            weights.add(tuple((row, F(value)) for row, value in pool['weights']))
            ranks[rank([original[source][0][row] for row in ids])] += 1
        excesses = []; own_needed = []
        for leaf, q in sorted(qmap.items()):
            a, b = original[leaf]; values = []
            for pool in pools:
                sparse = [(row, finite(w)) for row, w in pool['weights']]; need(all(w > 0 for row, w in sparse), 'POOL_NONNEGATIVE')
                residual = [finite(v)-sum((w*a[row][k] for row, w in sparse), F(0)) for k, v in enumerate(q['q'])]
                upper = F(q['constant_exact'])+sum((w*b[row] for row, w in sparse), F(0))+sum(map(abs, residual), F(0))
                values.append(upper)
            remaining = [v for p, v in zip(pools, values) if p['source'] != leaf]
            upper = finite(record['upper']); excess = min(remaining)-upper
            if excess > F(1e-7)*max(F(1), abs(upper)):
                own_needed.append(leaf); excesses.append(excess)
                if counterexample is None:
                    counterexample = dict(group=index, leaf=leaf, model=data['models'][leaf], query=q, pools=pools,
                                          original_group_upper=record['upper'], exact_bounds=list(map(str, values)),
                                          without_own_gap_exact=str(excess))
        details.append(dict(group=index, context=group['context'], visits=len(record['visits']), families=len(families),
                            family_occurrences=[dict(rows=list(rows), count=count) for rows, count in sorted(families.items())],
                            unique_exact_weights=len(weights), exact_row_rank_counts={str(k): v for k, v in sorted(ranks.items())},
                            own_certificate_needed_in_this_finite_pool=own_needed,
                            max_without_own_excess=float(max(excesses)) if excesses else 0.))
    return dict(pass_readonly_audit=True, groups=details, counterexample=counterexample,
                total_visits=sum(r['visits'] for r in details), family_memberships=sum(r['families'] for r in details),
                own_needed_in_final_pool=sum(len(r['own_certificate_needed_in_this_finite_pool']) for r in details),
                new_LP_QR_source_calls=0, source_gate_pass=False, physical_impossibility_proven=False)


def main():
    p = argparse.ArgumentParser()
    for key in ('input', 'raw', 'qualified', 'output'):
        p.add_argument('--'+key, type=Path, required=True)
    a = p.parse_args(); input_raw, raw = a.input.read_bytes(), a.raw.read_bytes(); qualified = json.loads(a.qualified.read_bytes())
    sha = lambda b: hashlib.sha256(b).hexdigest()
    need(qualified['pass_math'] is True and qualified['input_sha256'] == sha(input_raw) and qualified['raw_sha256'] == sha(raw), 'SAME_QUALIFIED_RAW')
    report = analyze(json.loads(input_raw), frames(raw)); report.update(input_sha256=sha(input_raw), raw_sha256=sha(raw))
    need(a.input.read_bytes() == input_raw and a.raw.read_bytes() == raw, 'INPUTS_UNCHANGED')
    with a.output.open('x') as out:
        json.dump(report, out, indent=2); out.write('\n')
    print(json.dumps({k: v for k, v in report.items() if k not in ('groups', 'counterexample')}))


if __name__ == '__main__':
    main()

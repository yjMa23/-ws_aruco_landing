"""Independent proof of original row identities and every new continuous bound."""
import argparse
import collections
from fractions import Fraction as F
from functools import lru_cache
import hashlib
import importlib.util
import json
import lzma
import math
from pathlib import Path
import sys
import mpmath as mp
import independent_physics as physical


def require(condition, message):
    if not condition:
        raise ValueError(message)


def sha(path):
    digest = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1048576), b""):
            digest.update(block)
    return digest.hexdigest()


def load(path):
    with (lzma.open(path, "rt") if str(path).endswith(".xz") else path.open()) as source:
        return json.load(source)


def records(path):
    with lzma.open(path, "rt") as source:
        for line in source:
            yield json.loads(line)


def original_rows(raw, contexts, frame_id):
    """Separate stream reconstruction, not the constructor's RowPool implementation."""
    pools, revisions, proofs, snapshot = {}, {}, {}, None
    count = frames = refreshes = first_rows = rhs = 0
    for record in records(raw):
        count += 1
        if "row_pool" in record:
            key = tuple(record[k] for k in ("episode", "axis", "axis_generation", "leaf"))
            version = record["rhs_revision"]
            require(version == revisions.setdefault(key, 0), "independent row revision mismatch")
            pool = pools.setdefault(key, {})
            for item in record["row_pool"]:
                index = item["id"]
                if "a" in item:
                    require(index not in pool, "duplicate independent first A")
                    pool[index] = (list(item["a"]), item["b"], version)
                    first_rows += 1
                else:
                    require(index in pool and pool[index][2] < version and item["b"] <= pool[index][1],
                            "independent invalid RHS refresh")
                    pool[index] = (pool[index][0], item["b"], version)
                    refreshes += 1
        if record["record"] == "rhs_event":
            key = tuple(record[k] for k in ("episode", "axis", "axis_generation", "leaf"))
            require(revisions[key] == record["previous_revision"] and record["rhs_revision"] == revisions[key]+1,
                    "independent RHS discontinuity")
            revisions[key] += 1
            rhs += 1
        if record["record"] == "current_query_proof" and record["frame_id"] == frame_id:
            key = tuple(record[k] for k in ("episode", "axis", "axis_generation", "leaf"))
            require(key not in proofs, "duplicate original current proof")
            proofs[key] = record
        if record["record"] == "frame":
            require(record["id"] == frames and record["episode"] == 0, "independent frame order")
            frames += 1
            if record["id"] == frame_id:
                snapshot = record
    require(frames == frame_id+1 and len(contexts) == len(proofs), "original context count")
    for index, context in enumerate(contexts):
        key = (context["episode"], context["axis"], context["generation"], context["leaf"])
        event = proofs[key]
        require(context["index"] == index and context["spec"] == event["spec"]
                and context["rhs_revision"] == event["rhs_revision"] == revisions[key]
                and context["frequency_interval"] == event["interval"], "physical context differs from original proof")
        axis = snapshot["axes"][context["axis"]]
        require(context["current_time"] == event["query_time"] == axis["current_time"]
                and context["mean_pva"] == axis["curve"]["mean_pva"], "nominal/clock changed")
        omega = max(map(abs, event["interval"])) if event["interval"] is not None else 0.
        require(context["omega_max"] == omega, "changed physical derivative frequency cap")
        for selected in context["selected"]:
            source = next(x for x in event["supports"] if x["derivative"] == selected["derivative"] and x["sign"] == selected["sign"])
            require(selected["rows"] == source["rows"], "changed selected source rows")
            rows = [pools[key][i] for i in source["rows"]]
            require(all(row[2] == revisions[key] for row in rows), "independent selected stale row")
            p = dict(columns=len(event["spec"]["scale"]), a=[a for row in rows for a in row[0]], b=[row[1] for row in rows])
            require(p == selected["problem"] and len(selected["transform"]) == len(rows)*p["columns"]
                    and all(math.isfinite(x) for x in selected["transform"]), "native support uses different original S/b")
    expected = {(a, leaf["id"]) for a, axis in enumerate(snapshot["axes"]) for leaf in axis["retained"]}
    require({(c["axis"], c["leaf"]) for c in contexts} == expected, "physical leaf omitted")
    return snapshot, dict(original_records=count, frames=frames, physical_contexts=len(contexts),
                         row_first=first_rows, row_refreshes=refreshes, rhs_versions=rhs)


def paired(run, op):
    receipt = load(run/(op+"_native_receipt.json"))
    request_path, raw_path = run/(op+"_requests.jsonl.xz"), run/(op+"_native.jsonl.xz")
    require(receipt["exit_code"] == 0 and sha(raw_path) == receipt["raw_sha256"], "native operation integrity/exit")
    construction = load(run/(op+"_construction_receipt.json"))
    require(sha(request_path) == construction["input_sha256"], "native input integrity")
    count = 0
    with lzma.open(request_path, "rt") as requests, lzma.open(raw_path, "rt") as raw:
        for line in requests:
            expected = json.loads(line)
            observed = raw.readline()
            require(bool(observed), "missing native output")
            record = json.loads(observed)
            require(expected["id"] == count and record["input"] == expected
                    and record["not_source_or_control"] is True, "actual native input/order/scope differs")
            yield expected, record["output"]
            count += 1
        require(not raw.readline() and count == receipt["records"] == construction["records"], "native complete count differs")


def verify(run, root):
    kernel_path = root/'build/contact_bernstein_support_kernel_20261019/frozen_source/repo/src/aruco_precision_landing_cpp/test/contact_bernstein_support_offline'
    sys.path.insert(0, str(kernel_path))
    import independent_kernel as kernel
    old_test = root/'build/contact_lossless_proof_source_20261019/frozen_source/repo/src/aruco_precision_landing_cpp/test'
    sys.path.insert(0, str(old_test/'contact_native_forest_offline'))
    import verify_forest as sparse
    sys.path.insert(0, str(old_test/'contact_joint_continuous_offline'))
    import verify_continuous as geometry
    mp.mp.dps = mp.iv.dps = 100
    protocol = load(run/'protocol_before_implementation.json')
    raw = root/protocol['input_raw']
    require(sha(raw) == protocol['input_raw_sha256'], "original prefix hash differs")
    contexts = load(run/'leaf_contexts.json.xz')
    snapshot, counts = original_rows(raw, contexts, protocol['selected_frame'])
    require(snapshot == load(run/'snapshot.json.xz'), "copied original frame differs")
    for context in contexts:
        for key, value in physical.verify_polynomial(context).items():
            counts[key] = counts.get(key, 0)+value
    domains = protocol['analysis_domains']

    @lru_cache(None)
    def power_matrix(n, a, b):
        return kernel.power_matrix(n, a, b)

    power = {}
    for request, output in paired(run, 'power'):
        c = request['context']
        index, d, branch = c['leaf'], c['derivative'], c['branch']
        polynomial = contexts[index]['polynomial']
        coefficient = ([row[c['column']] for row in polynomial['directions'][d]] if 'column' in c
                       else polynomial['additive'][d][0 if c['sign'] == 1 else 1])
        require(request['coefficients'] == coefficient and [request['left'], request['right']] == domains[branch],
                "power input physical polynomial differs")
        exact = kernel.linear_intervals(power_matrix(7, F(request['left']), F(request['right'])), list(map(physical.pair, coefficient)))
        require(len(output) == 8, "Bernstein degree differs")
        for observed, (lo, hi) in zip(output, exact):
            a, b = physical.pair(observed)
            require(a <= lo <= hi <= b, "new Bernstein control underbound")
        identity = (index, d, branch, 'q' if 'column' in c else 'a', c.get('column', c.get('sign')))
        require(identity not in power, "duplicate checked power control")
        power[identity] = output
        counts['native_power_records'] = counts.get('native_power_records', 0)+1

    aggregate, owners, support_seen = {}, {}, set()
    for request, proofs in paired(run, 'support'):
        c = request['context']
        index, d, branch, sign = c['leaf'], c['derivative'], c['branch'], c['sign']
        context = contexts[index]
        selected = next(x for x in context['selected'] if x['derivative'] == d and x['sign'] == sign)
        require(request['problem'] == selected['problem'] and request['transform'] == selected['transform']
                and c['axis'] == context['axis'], "selected support physical row/candidate differs")
        columns = [power[(index, d, branch, 'q', j)] for j in range(len(context['spec']['scale']))]
        directions = [[column[k] if sign == 1 else [-column[k][1], -column[k][0]] for column in columns] for k in range(8)]
        require(request['controls'] == directions and request['additive'] == power[(index, d, branch, 'a', sign)],
                "support objective/reference differs")
        identity = (index, d, branch, sign)
        require(identity not in support_seen and len(proofs) == 8, "duplicate/incomplete support")
        support_seen.add(identity)
        key = (c['axis'], d, branch, sign)
        aggregate.setdefault(key, [-math.inf]*8)
        owners.setdefault(key, [-1]*8)
        p = request['problem']
        n = p['columns']
        pool = {i: (list(map(F, p['a'][i*n:(i+1)*n])), F(rhs)) for i, rhs in enumerate(p['b'])}
        for k, (objective, additive, proof) in enumerate(zip(directions, request['additive'], proofs)):
            mid = proof['q_mid']
            require(len(mid) == n and len(proof['weights']) == len(p['b']), "sparse proof dimensions")
            required = sum(max(abs(F(pair[0])-F(x)), abs(F(pair[1])-F(x))) for pair, x in zip(objective, mid))
            require(F(proof['objective_pad']) >= required, "objective coefficient interval underbound")
            sparse.cert(dict(rows=list(range(len(p['b']))), weights=proof['weights'], bound=proof['support_bound']), pool, mid)
            require(F(proof['upper']) >= F(proof['support_bound'])+F(proof['objective_pad'])+F(additive[1]),
                    "final support coefficient underbound")
            if proof['upper'] > aggregate[key][k]:
                aggregate[key][k], owners[key][k] = proof['upper'], index
            counts['support_certificates'] = counts.get('support_certificates', 0)+1
    require(support_seen == {(c['index'], d, b, s) for c in contexts for d in range(3)
                             for b in range(3) for s in (1, -1)}, "leaf/sign/derivative/branch omitted")
    checked_aggregate = [dict(axis=k[0], derivative=k[1], branch=k[2], sign=k[3], controls=aggregate[k], owners=owners[k])
                         for k in sorted(aggregate)]
    require(checked_aggregate == load(run/'aggregate_controls.json.xz'), "union aggregation/witness differs")

    @lru_cache(None)
    def restriction_matrix(a, b):
        nodes = [F(j, 7) for j in range(8)]
        matrix = [kernel.basis(7, z) for z in nodes]
        columns = [kernel.solve(matrix, [kernel.basis(7, a+(b-a)*z)[i] for z in nodes]) for i in range(8)]
        return list(map(list, zip(*columns)))

    upper, actual_domains = {}, set()
    for request, output in paired(run, 'range'):
        c = request['context']
        cell, axis, d, branch, sign = c['cell'], c['axis'], c['derivative'], c['branch'], c['sign']
        key = (axis, d, branch, sign)
        require(request['controls'] == [[x, x] for x in aggregate[key]], "different range polynomial")
        require(c['start'] == float(cell/200) and c['end'] == float((cell+1)/200), "changed physical time grid")
        h0 = F(snapshot['origin'])+F(c['start'])-F(snapshot['axes'][axis]['current_time'])
        h1 = F(snapshot['origin'])+F(c['end'])-F(snapshot['axes'][axis]['current_time'])
        a, b = map(F, domains[branch])
        lo, hi = max(h0, a), min(h1, b)
        require(lo <= hi and c['exact_h'] == [str(h0), str(h1)], "wrong physical branch interval")
        z0, z1 = physical.pair(request['normalized'])
        require(z0 <= (lo-a)/(b-a) <= (hi-a)/(b-a) <= z1 and 0 <= z0 <= z1 <= 1,
                "normalized interval excludes physical times")
        exact = kernel.linear_intervals(restriction_matrix(z0, z1), list(map(physical.pair, request['controls'])))
        require(F(output[0]) <= min(x[0] for x in exact) and F(output[1]) >= max(x[1] for x in exact),
                "whole closed subinterval underbound")
        identity = (cell, axis, d, branch, sign)
        require(identity not in actual_domains, "duplicate range interval")
        actual_domains.add(identity)
        index = (cell, axis, d, sign)
        upper[index] = max(upper.get(index, -math.inf), output[1])
        counts['whole_subinterval_proofs'] = counts.get('whole_subinterval_proofs', 0)+1
    expected_domains = set()
    for cell in range(200):
        for axis in range(6):
            h0 = F(snapshot['origin'])+F(float(cell/200))-F(snapshot['axes'][axis]['current_time'])
            h1 = F(snapshot['origin'])+F(float((cell+1)/200))-F(snapshot['axes'][axis]['current_time'])
            for b, interval in enumerate(domains):
                if max(h0, F(interval[0])) <= min(h1, F(interval[1])):
                    expected_domains.update((cell, axis, d, b, s) for d in range(3) for s in (1, -1))
    require(actual_domains == expected_domains, "a closed cell/branch endpoint was omitted")
    raw, intersection = [], []
    for k in range(200):
        a, b = [], []
        for axis in range(6):
            left, right = [], []
            for d in range(3):
                lo, hi = -upper[(k, axis, d, -1)], upper[(k, axis, d, 1)]
                old_lo, old_hi = snapshot['continuous']['cells'][k]['axis_error'][axis][d]
                require(max(lo, old_lo) <= min(hi, old_hi), "empty intersection of certified enclosures")
                left.append([lo, hi])
                right.append([max(lo, old_lo), min(hi, old_hi)])
            a.append(left)
            b.append(right)
        raw.append(a)
        intersection.append(b)
    require(raw == load(run/'raw_joint_errors.json.xz') and intersection == load(run/'intersection_errors.json.xz'),
            "published raw/intersection error differs")
    results = list(records(run/'geometry_native.jsonl.xz'))
    require([x['variant'] for x in results] == ['original_taylor', 'raw_joint', 'certified_intersection'], "missing diagnostic variant")
    for result, expected in zip(results, [[x['axis_error'] for x in snapshot['continuous']['cells']], raw, intersection]):
        require(result['H_s'] == 0 and result['not_actual_source_or_control_or_plant'] is True
                and result['curves'] == [a['curve'] for a in snapshot['axes']] and result['rate'] == snapshot['continuous']['rate'],
                "changed source/nominal/scope")
        require(len(result['cells']) == 200, "incomplete geometry")
        inside = 0
        best, longest, beginning = None, F(0), None
        for k, cell in enumerate(result['cells']):
            require(cell['axis_error'] == expected[k] and cell['start'] == float(k/200) and cell['end'] == float((k+1)/200),
                    "geometry input/grid differs")
            error = [[tuple(map(F, pair)) for pair in axis] for axis in cell['axis_error']]
            radii = [[max(abs(a), abs(b))+F(2e-10) for a, b in axis] for axis in error]
            for d in [0, 1]:
                require(F(cell['balls'][d])**2 >= sum(radii[a][d]**2 for a in range(3)), "position/velocity ball underbound")
            angle = sum(radii[a][0] for a in range(3, 6))
            roll, pitch = map(F, result['rate'])
            rate = sum(radii[a][1] for a in range(3, 6))+(roll+pitch)*radii[3][0]+pitch*radii[4][0]+F(2e-10)
            require(F(cell['balls'][2]) >= angle and F(cell['balls'][3]) >= rate, "attitude/rate ball underbound")
            period = (F(cell['start']), F(cell['end']))
            required = geometry.gap(result['curves'], result['origin'], period, error)
            require(F(cell['ideal_gap_budget_m']) >= required, "four-foot geometry underbound")
            in_task = F(result['origin'])+period[1] <= 1030
            good = in_task and F(cell['ideal_gap_budget_m']) < F(.005)
            require(cell['inside_original_task'] == in_task and cell['ideal_cell_sufficient'] == good, "changed capture gate")
            if in_task:
                best = cell['ideal_gap_budget_m'] if best is None else min(best, cell['ideal_gap_budget_m'])
            if good:
                inside += 1
                if beginning is None:
                    beginning = period[0]
                longest = max(longest, period[1]-beginning)
            else:
                beginning = None
        require(result['ideal_inside_cells'] == inside and result['minimum_inside_ideal_gap_m'] == best
                and F(result['longest_ideal_run_s']) <= longest, "geometry summary overclaim")
    require(results[0]['cells'] == snapshot['continuous']['cells'], "original geometry regression differs")
    counts['complete_geometry_cells'] = 600
    return dict(pass_math=True, counts=counts, exact_original_rows_and_versions=True,
                formal_series_high_derivatives_and_symbolic_frequency_Hessian=True,
                all_supports_and_whole_subintervals_verified=True, GT_read=False,
                same_nominal_original_raw_and_intersection_kept=True,
                not_registered_source_or_actual_window_or_control=True, H_s=0)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = verify(args.run.resolve(), args.run.resolve().parents[1])
    with args.output.open('x') as target:
        json.dump(result, target, indent=2)
        target.write('\n')
    print(json.dumps(result), flush=True)

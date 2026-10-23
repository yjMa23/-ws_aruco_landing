"""Frozen HiGHS discovery only; exact original-row support proof is separate."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
from pathlib import Path
import sys
import time

IMPORT_BEGIN = time.monotonic()
import numpy as np
import scipy
from scipy.optimize import linprog
from run_direction import prepare, requests, save, upward, load, matrix_sha
IMPORT_WALL_S = time.monotonic() - IMPORT_BEGIN
OPTIONS = dict(presolve=False, maxiter=100, primal_feasibility_tolerance=1e-9,
               dual_feasibility_tolerance=1e-9)


def raw_json(value):
    """Keep unbounded residuals explicitly without nonstandard JSON numbers."""
    if isinstance(value, dict):
        return {k: raw_json(v) for k, v in value.items()}
    if isinstance(value, np.ndarray):
        return raw_json(value.tolist())
    if isinstance(value, (list, tuple)):
        return [raw_json(v) for v in value]
    if isinstance(value, np.generic):
        return raw_json(value.item())
    if isinstance(value, float) and not math.isfinite(value):
        return "NaN" if math.isnan(value) else ("+Infinity" if value > 0 else "-Infinity")
    return value


def discover(problem, q):
    started = time.monotonic()
    n, b = problem['columns'], problem['b']
    a = np.array(problem['a'], dtype=float).reshape(len(b), n)
    assert 1 <= n <= 7 and len(q) == n and len(b) <= 2062
    assert np.isfinite(a).all() and np.isfinite(b).all() and np.isfinite(q).all()
    before_solve = time.monotonic()
    raw = linprog(-np.array(q), A_ub=a, b_ub=b, bounds=[(None, None)]*n,
                  method='highs-ds', options=OPTIONS.copy())
    solved = time.monotonic()
    marginal = raw.ineqlin.marginals
    dual = [] if marginal is None else (-np.asarray(marginal)).tolist()
    primal = [] if raw.x is None else raw.x.tolist()
    valid = bool(raw.success and raw.status == 0 and len(dual) == len(b) and
                 all(math.isfinite(v) and v >= 0 for v in dual) and
                 len(primal) == n and all(math.isfinite(v) for v in primal))
    bound = None
    if valid:
        active = [(i, F(v)) for i, v in enumerate(dual) if v != 0.]
        rhs = sum((F(b[i])*v for i, v in active), F(0))
        residual = sum((abs(F(q[j])-sum((F(problem['a'][i*n+j])*v
                                        for i, v in active), F(0))) for j in range(n)), F(0))
        bound = upward(rhs + residual)
    return dict(valid=valid, status=int(raw.status), iterations=int(raw.nit), primal=primal,
                dual=dual, bound=bound, certified_bound=bound, highs_raw=raw_json(dict(raw)),
                raw_dual_nonnegative=len(dual) == len(b) and all(math.isfinite(v) and v >= 0 for v in dual),
                negative_dual_count=sum(v < 0 for v in dual), prepare_s=before_solve-started,
                solve_s=solved-before_solve, certify_s=time.monotonic()-solved,
                total_s=time.monotonic()-started, source='HIGHS_DS_DISCOVERY')


def check_contracts(run, protocol):
    for name, digest in protocol['contract_sha256'].items():
        frozen = run / 'highs_contracts' / Path(name).name
        assert hashlib.sha256(frozen.read_bytes()).hexdigest() == digest, name


def solve(run, screen):
    started = time.monotonic()
    protocol = load(run / 'highs_protocol_before_implementation.json')
    assert protocol['method'] == 'highs-ds' and protocol['options'] == OPTIONS and protocol['no_fallback']
    check_contracts(run, protocol)
    name = 'highs_' + ('screen' if screen else 'complete')
    save(run / (name+'_implementation.json'), dict(
        source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        python=sys.version, scipy=scipy.__version__, numpy=np.__version__, method='highs-ds',
        options=OPTIONS, import_wall_s=IMPORT_WALL_S, nonfinite_raw_encoding='NaN/+Infinity/-Infinity strings',
        contract_sha256=protocol['contract_sha256'], H_s=0))
    models, contexts, powers = prepare(run)
    matrices = {p['index']: p for p in load(run / 'matrices.json.xz')}
    assert len(matrices) == len(contexts) == 275
    count, invalid = 0, []
    with lzma.open(run / (name+'_raw.jsonl.xz'), 'xt', preset=1) as target:
        for count, request in enumerate(requests(models, contexts, powers, screen), 1):
            p = matrices[request['matrix']]
            assert p['matrix_sha256'] == request['matrix_sha256'] == matrix_sha(p)
            result = discover(p, request['q'])
            record = {k: v for k, v in request.items() if k != 'problem'}
            record.update(id=count-1, result=result, upper=None)
            if result['valid']:
                record['upper'] = upward(F(result['bound'])+F(request['objective_pad'])+F(request['additive'][1]))
            else:
                invalid.append(count-1)
            target.write(json.dumps(raw_json(record), allow_nan=False)+'\n')
            target.flush()
    report = dict(records=count, invalid_ids=invalid, exit_code=0, method='highs-ds',
                  full_input_prepare_solve_encoding_output_wall_s=time.monotonic()-started,
                  import_wall_s=IMPORT_WALL_S, H_s=0, full_source_gate_pass=False, full_offline_goal_pass=False)
    save(run / (name+'_execution.json'), report)
    print(json.dumps(report), flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--screen', action='store_true')
    args = parser.parse_args()
    solve(args.run.resolve(), args.screen)

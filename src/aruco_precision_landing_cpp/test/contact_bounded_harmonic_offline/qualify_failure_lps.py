"""Replay the unchanged captured LPs with one fixed numerical repair strategy."""
import argparse
import hashlib
import json
import os
from pathlib import Path
import time

import numpy as np
from scipy.optimize import linprog


OPTIONS = dict(presolve=False, primal_feasibility_tolerance=1e-9,
               dual_feasibility_tolerance=1e-9)


def solve(record, method, options):
    start = time.monotonic()
    result = linprog(record['c'], A_ub=record['A_ub'], b_ub=record['b_ub'],
                     bounds=record['bounds'], method=method, options=options)
    output = dict(status=int(result.status), message=result.message,
                  success=bool(result.success), elapsed_s=time.monotonic()-start)
    if result.x is not None:
        output.update(x=result.x.tolist(), fun=float(result.fun),
                      marginal=result.ineqlin.marginals.tolist(),
                      lower_marginal=result.lower.marginals.tolist(),
                      upper_marginal=result.upper.marginals.tolist(),
                      max_primal_violation=float(max(np.array(record['A_ub'])@result.x-np.array(record['b_ub']))))
    return output


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--reproduction', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    paths = sorted(args.reproduction.glob('*/failure_lp.json')); assert len(paths) == 20
    rows = []
    for path in paths:
        record = json.loads(path.read_text())
        original = solve(record, 'highs', {})
        repaired = solve(record, 'highs-ds', OPTIONS)
        assert original['status'] == record['status'] == 4
        rows.append(dict(case=path.parent.name, stage=record['stage'], channel=record['channel'],
                         interval=record['interval'], matrix_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                         original=original, repaired=repaired))
    with args.output.open('x') as stream:
        json.dump(dict(method='highs-ds', options=OPTIONS, cases=rows), stream, allow_nan=False)
        stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
    assert all(row['repaired']['success'] for row in rows)
    assert all(row['repaired']['max_primal_violation'] <= 1e-9 for row in rows)
    print(json.dumps(dict(original_notset=20, repaired_success=20,
                          maximum_repaired_primal_violation=max(row['repaired']['max_primal_violation'] for row in rows))), flush=True)


if __name__ == '__main__':
    main()

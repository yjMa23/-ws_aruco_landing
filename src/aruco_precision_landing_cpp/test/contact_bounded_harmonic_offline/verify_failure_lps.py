"""Independent reconstruction and rational dual qualification of the 20 repaired LPs."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import os
from pathlib import Path

import numpy as np
from independent_replay import BOX, TAUS, check_basis, design, exact


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    report = json.loads((args.run/'failure_lp_qualification.json').read_text())
    assert len(report['cases']) == 20
    maximum = 0.; rows = []
    for entry in report['cases']:
        directory = args.run/'reproduction'/entry['case']
        raw = (directory/'failure_lp.json').read_bytes()
        assert hashlib.sha256(raw).hexdigest() == entry['matrix_sha256']
        lp = json.loads(raw); job = json.loads((directory/'input.json').read_text())
        channel = lp['channel']; box = BOX[channel]; lo, hi = lp['interval']
        frequency = (lo+hi)/2; half = (hi-lo)/2
        reference = (job['times'][0]+job['times'][-1])/2
        times = np.array(job['times'])-reference
        x = design(times, frequency); maximum = check_basis(times, frequency, x, 0, maximum)
        a = np.concatenate((x, -x))
        tolerance = job['noise'][channel]+box[-1]*half*np.abs(times)+2e-10
        values = np.array(job['values'][channel]); b = np.r_[values+tolerance, -values+tolerance]
        if lp['stage'] == 'phase1':
            expected_a = np.column_stack((a, -np.ones(len(b))))
            np.testing.assert_array_equal(lp['c'], np.r_[np.zeros(len(box)), 1.])
            assert lp['bounds'] == [[-v, v] for v in box]+[[None, None]]
        else:
            expected_a = a
            objectives = [sign*design(job['origin']+tau-reference, frequency, derivative)
                          for derivative in range(3) for tau in TAUS for sign in [-1., 1.]]
            assert any(np.array_equal(lp['c'], objective) for objective in objectives)
            assert lp['bounds'] == [[-v, v] for v in box]
        np.testing.assert_array_equal(expected_a, lp['A_ub']); np.testing.assert_array_equal(b, lp['b_ub'])
        result = entry['repaired']; assert result['success'] and result['status'] == 0
        dual = [[i, -v] for i, v in enumerate(result['marginal']) if v < 0.]
        # 对偶和原始矩阵均按 binary64 精确有理数读取；box 明确覆盖 stationarity 残差。
        certificate = exact(a, b, box, dual, None if lp['stage']=='phase1' else -np.array(lp['c']))
        residual = max(sum((F(v)*F(z) for v,z in zip(row, result['x'])), F(0))-F(rhs)
                       for row,rhs in zip(expected_a,b))
        assert residual <= F(1e-9)
        rows.append(dict(case=entry['case'], stage=lp['stage'], certificate=str(certificate),
                         exact_max_primal_violation=str(residual),
                         bound_sense='phase1_lower' if lp['stage']=='phase1' else 'support_upper'))
    with args.output.open('x') as stream:
        json.dump(dict(pass_=True, matrices=20, maximum_basis_error=maximum, cases=rows,
                       H_s=0, complete_frequency_tree_claimed=False), stream, indent=2, allow_nan=False)
        stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
    print(json.dumps(dict(pass_=True, matrices=20, maximum_basis_error=maximum)), flush=True)


if __name__ == '__main__':
    main()

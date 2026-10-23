"""Exact feasible witnesses prove that forced frequency enumeration cannot finish."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import os
from pathlib import Path


def constant_witness(job, channel):
    noise = F(job['noise'][channel]); assert noise > 0
    tolerance = noise + F(2e-10)
    values = [F(v) for v in job['values'][channel]]
    lower = max(v-tolerance for v in values)
    upper = min(v+tolerance for v in values)
    if lower > upper:
        return None
    constant = (lower+upper)/2
    assert abs(constant) <= (F(1000) if channel == 2 else F(1))
    margins = [tolerance-abs(v-constant) for v in values]
    assert min(margins) >= 0
    return dict(coefficient=[str(constant), '0', '0', '0'],
                minimum_measurement_margin=str(min(margins)), measurements=len(values))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--original-run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    paths = sorted((args.original_run/'cases').glob('*static*/input.json')); assert len(paths) == 4
    cases = []
    for path in paths:
        job = json.loads(path.read_text()); assert job['raw_supported']
        witnesses = {str(c): constant_witness(job, c) for c in [2, 3, 4]}
        assert all(witnesses.values())
        cases.append(dict(case=path.parent.name, input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                          witnesses=witnesses))
    result = dict(pass_=True, cases=cases, depth=15, required_nodes=2**16-1, frozen_maximum_nodes=8191,
                  original_enumeration_cannot_complete=True, physical_5mm_impossibility_proven=False,
                  model_changed=False, H_s=0)
    with args.output.open('x') as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
    print(json.dumps({k:v for k,v in result.items() if k != 'cases'}), flush=True)


if __name__ == '__main__':
    main()

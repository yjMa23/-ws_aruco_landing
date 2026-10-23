"""Verify all fixed support queries in four independent processes; retain failures."""
import argparse
import hashlib
import json
import lzma
import multiprocessing
import os
from pathlib import Path
import time
from verify_direction import verify_support

MATRICES = None


def initialize(matrices):
    global MATRICES
    MATRICES = matrices


def check(record):
    try:
        proof = verify_support(MATRICES[record['matrix']], record)
    except (ValueError, KeyError, AssertionError) as error:
        proof = dict(pass_=False, reason=str(error), error_type=type(error).__name__)
        proof['pass'] = proof.pop('pass_')
    return dict(id=record['id'], **proof)


def records(path):
    with lzma.open(path, 'rt') as stream:
        for expected, line in enumerate(stream):
            record = json.loads(line)
            if record['id'] != expected:
                raise ValueError('query order differs')
            yield record


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', type=Path, required=True)
    args = parser.parse_args()
    run = args.run.resolve()
    raw, matrices_path = run/'certified_complete_raw.jsonl.xz', run/'matrices.json.xz'
    reader = Path(__file__).with_name('verify_direction.py')
    before = {str(p): sha(p) for p in [raw, matrices_path, reader, Path(__file__)]}
    with lzma.open(matrices_path, 'rt') as stream:
        matrices = json.load(stream)
    started, proofs = time.monotonic(), []
    with (run/'certified_complete_independent_progress.jsonl').open('x') as progress:
        with multiprocessing.Pool(4, initializer=initialize, initargs=(matrices,)) as workers:
            for proof in workers.imap(check, records(raw), chunksize=16):
                if proof['id'] != len(proofs):
                    raise ValueError('worker result order differs')
                proofs.append(proof)
                if len(proofs) % 250 == 0:
                    progress.write(json.dumps(dict(queries=len(proofs), failures=sum(not x['pass'] for x in proofs),
                                                  wall_s=time.monotonic()-started))+'\n')
                    progress.flush()
        progress.flush()
        os.fsync(progress.fileno())
    assert len(proofs) == 39600 and all(sha(Path(p)) == digest for p, digest in before.items())
    report = dict(pass_math=all(x['pass'] for x in proofs), queries=len(proofs), proofs=proofs,
                  inputs_sha256={'raw': before[str(raw)], 'matrices': before[str(matrices_path)]},
                  implementation_sha256={str(reader): before[str(reader)], str(Path(__file__)): before[str(Path(__file__))]},
                  processes=4, all_queries_retained=True, wall_s=time.monotonic()-started,
                  GT_read=False, source_gate_pass=False, full_offline_goal_pass=False, H_s=0)
    with (run/'certified_complete_independent_report.json').open('x') as target:
        json.dump(report, target, separators=(',', ':'), allow_nan=False)
        target.write('\n')
        target.flush()
        os.fsync(target.fileno())
    print(json.dumps({k:v for k,v in report.items() if k != 'proofs'}), flush=True)
    if not report['pass_math']:
        raise SystemExit(1)


if __name__ == '__main__':
    main()

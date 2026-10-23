"""Capture the original first failing LP without changing its inputs or result."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import hashlib
import importlib.util
import inspect
import json
import multiprocessing
import os
from pathlib import Path
import shutil
import time

import numpy as np


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, allow_nan=False)
        stream.write('\n'); stream.flush(); os.fsync(stream.fileno())


def reproduce(task):
    source, original, output = map(Path, task)
    output.mkdir()
    shutil.copy2(original / 'input.json', output / 'input.json')
    job = json.loads((output / 'input.json').read_text())
    spec = importlib.util.spec_from_file_location('original_harmonic', source)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    original_lp = module.linprog
    calls = 0

    def captured(c, **kwargs):
        nonlocal calls
        calls += 1
        result = original_lp(c, **kwargs)
        if not result.success:
            local = inspect.currentframe().f_back.f_locals
            save(output / 'failure_lp.json', dict(
                c=np.asarray(c).tolist(), A_ub=np.asarray(kwargs['A_ub']).tolist(),
                b_ub=np.asarray(kwargs['b_ub']).tolist(), bounds=kwargs['bounds'],
                method=kwargs['method'], status=int(result.status), message=result.message,
                channel=local['channel'], interval=local['interval'], depth=local['depth'],
                nodes=local['nodes'], frontier=local['frontier'],
                stage='phase1' if len(c) == len(local['box']) + 1 else 'support',
                calls=calls))
        return result

    module.linprog = captured
    start = time.monotonic()
    try:
        for i, (values, noise) in enumerate(zip(job['values'], job['noise'])):
            module.solve_channel(job['times'], values, noise, i, job['origin'])
    except RuntimeError as error:
        original_result = json.loads((original / 'result.json').read_text())
        failure = json.loads((output / 'failure_lp.json').read_text())
        assert str(error) in original_result['traceback']
        receipt = dict(case=original.name, reproduced=True, input_sha256=sha(output / 'input.json'),
                       original_input_sha256=sha(original / 'input.json'),
                       failure_lp_sha256=sha(output / 'failure_lp.json'), stage=failure['stage'],
                       elapsed_s=time.monotonic()-start, calls=calls)
        assert receipt['input_sha256'] == receipt['original_input_sha256']
        save(output / 'receipt.json', receipt)
        return receipt
    raise AssertionError('original failure did not reproduce')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--original-run', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    original = args.original_run.resolve(); output = args.output.resolve(); output.mkdir()
    archive_source = original / 'pause_restored/repo/src/aruco_precision_landing_cpp/test/contact_bounded_harmonic_offline/bounded_harmonic.py'
    freeze = json.loads((original / 'implementation_freeze.json').read_text())
    assert sha(archive_source) == next(v for k, v in freeze['source_sha256'].items() if k.endswith('/bounded_harmonic.py'))
    source = output / 'original_bounded_harmonic.py'; shutil.copy2(archive_source, source)
    cases = sorted((original / 'cases').iterdir()); assert len(cases) == 20
    with ProcessPoolExecutor(max_workers=4, mp_context=multiprocessing.get_context('spawn')) as pool:
        receipts = list(pool.map(reproduce, [(str(source), str(c), str(output / c.name)) for c in cases]))
    save(output / 'summary.json', dict(cases=receipts, reproduced=len(receipts), original_source_sha256=sha(source)))
    print(json.dumps(dict(reproduced=len(receipts), support=sum(v['stage']=='support' for v in receipts),
                          phase1=sum(v['stage']=='phase1' for v in receipts))), flush=True)


if __name__ == '__main__':
    main()

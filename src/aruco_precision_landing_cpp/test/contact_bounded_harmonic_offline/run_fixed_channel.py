"""Run one unchanged original channel; retain complete partial proof on failure."""
import argparse
import hashlib
import inspect
import json
import lzma
import os
from pathlib import Path
import shutil
import time
import traceback

import numpy as np
import bounded_harmonic as model


def save(path, value):
    with lzma.open(path, 'xt', preset=1) as stream:
        json.dump(value, stream, allow_nan=False); stream.write('\n')
    with path.open('rb') as stream:
        os.fsync(stream.fileno())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--input', type=Path, required=True)
    parser.add_argument('--channel', type=int, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(); args.output.mkdir()
    shutil.copy2(args.input, args.output/'input.json')
    job = json.loads(args.input.read_text()); assert job['raw_supported']
    original_lp = model.linprog

    def captured(c, **kwargs):
        result = original_lp(c, **kwargs)
        if not result.success:
            context = inspect.currentframe().f_back.f_locals
            save(args.output/'failure_lp.json.xz', dict(
                c=np.asarray(c).tolist(), A_ub=np.asarray(kwargs['A_ub']).tolist(),
                b_ub=np.asarray(kwargs['b_ub']).tolist(), bounds=kwargs['bounds'],
                method=kwargs['method'], options=kwargs['options'],
                status=int(result.status), message=result.message,
                channel=context['channel'], interval=context['interval'], depth=context['depth'],
                nodes=context['nodes'], frontier=context['frontier']))
        return result

    model.linprog = captured
    start = time.monotonic(); passed = False
    try:
        result = model.solve_channel(job['times'], job['values'][args.channel], job['noise'][args.channel],
                                     args.channel, job['origin'])
        elapsed = time.monotonic()-start
        save(args.output/'channel.json.xz', result)
        passed = result['complete']
        summary = dict(operational_pass=True, complete=passed, reason=result.get('reason', 'COMPLETE'),
                       nodes=len(result['nodes']), frontier=len(result['frontier']), elapsed_s=elapsed)
    except Exception:
        summary = dict(operational_pass=False, complete=False, traceback=traceback.format_exc(),
                       elapsed_s=time.monotonic()-start)
    summary.update(input_sha256=hashlib.sha256(args.input.read_bytes()).hexdigest(), channel=args.channel,
                   source_sha256=hashlib.sha256(Path(model.__file__).read_bytes()).hexdigest(), H_s=0)
    with (args.output/'summary.json').open('x') as stream:
        json.dump(summary, stream, allow_nan=False)
        stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
    print(json.dumps(summary), flush=True)
    return 0 if passed else 1


if __name__ == '__main__':
    raise SystemExit(main())

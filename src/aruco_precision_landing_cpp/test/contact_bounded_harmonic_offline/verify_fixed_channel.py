"""Replay every recorded tree node, rational dual and 70-digit basis independently."""
import argparse
import json
import lzma
import os
from pathlib import Path
import time
from independent_replay import channel_replay


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--case', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    job = json.loads((args.case/'input.json').read_text())
    with lzma.open(args.case/'channel.json.xz', 'rt') as stream:
        result = json.load(stream)
    start = time.monotonic()
    maximum = channel_replay(job['times'], job['values'][result['channel']], job['origin'], result, 0.)
    report = dict(pass_=True, complete=result['complete'], reason=result.get('reason', 'COMPLETE'),
                  nodes=len(result['nodes']), frontier=len(result['frontier']), maximum_basis_error=maximum,
                  elapsed_s=time.monotonic()-start, H_s=0)
    with args.output.open('x') as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
        stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
    print(json.dumps(report), flush=True)


if __name__ == '__main__':
    main()

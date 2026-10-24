"""Prepare one cold pair with original P/q/c only, not the retained native points."""
import argparse
import os
from pathlib import Path
import time
from evidence import case,dump
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();start=time.perf_counter()
    a.output.mkdir(parents=True,exist_ok=False);dump(a.output/'input.json',case(a.root))
    with (a.output/'input.json').open('rb') as f:os.fsync(f.fileno())
    dump(a.output/'preparation.json',dict(elapsed_ms=(time.perf_counter()-start)*1000,scope='original source SHA read full extraction input encoding fsync, no native calls'))

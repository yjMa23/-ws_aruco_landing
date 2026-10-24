"""Prepare original94 full-P metadata and comparison reference, no old point/dual."""
import argparse
import os
from pathlib import Path
import time
from row_chord_data import prepared,dump
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();start=time.perf_counter();a.output.mkdir(parents=True,exist_ok=False)
    dump(a.output/'input.json',prepared(a.root))
    with (a.output/'input.json').open('rb') as f:os.fsync(f.fileno())
    dump(a.output/'preparation.json',dict(elapsed_ms=(time.perf_counter()-start)*1000,scope='original full SHA/model/spec/version/reference bind read selection encoding fsync, no LP'))

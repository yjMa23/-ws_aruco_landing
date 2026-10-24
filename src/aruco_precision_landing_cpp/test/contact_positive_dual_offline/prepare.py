"""Prepare the full paid native role, including prior independent reproof; no new solve."""
import argparse
import os
from pathlib import Path
import time
from dual_data import prepared,dump
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();start=time.perf_counter_ns();a.output.mkdir(parents=True,exist_ok=False)
    dump(a.output/'input.json',prepared(a.root))
    with (a.output/'input.json').open('rb')as f:os.fsync(f.fileno())
    dump(a.output/'preparation.json',dict(elapsed_ms=(time.perf_counter_ns()-start)/1e6,scope='original SHA/full independent physical proof recheck/full275/all83 bind and encoding fsync; no new LP'))

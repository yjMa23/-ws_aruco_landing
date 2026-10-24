"""Bind original275 P/spec/physical domains and old reference, preserving preparation cost."""
import argparse
import os
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent.parent/'contact_physical_interpolation_offline'))
from physical_data import prepared,dump
if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();start=time.perf_counter_ns();a.output.mkdir(parents=True,exist_ok=False)
    dump(a.output/'input.json',prepared(a.root))
    with (a.output/'input.json').open('rb')as f:os.fsync(f.fileno())
    dump(a.output/'preparation.json',dict(elapsed_ms=(time.perf_counter_ns()-start)/1e6,scope='original SHA full275 P/spec/physical domains/old reference bind read encoding fsync, no LP'))

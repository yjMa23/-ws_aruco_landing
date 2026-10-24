"""Prepare only six full physical Problems and all132 real requests, no points/dual."""
import argparse
import json
import time
import os
from pathlib import Path
from common import source,select,fixture

if __name__=='__main__':
    p=argparse.ArgumentParser()
    for k in ('root','output'):p.add_argument('--'+k,type=Path,required=True)
    a=p.parse_args();started=time.perf_counter();a.output.mkdir(parents=True,exist_ok=False);data=select(source(a.root))
    (a.output/'manifest.json').write_text(json.dumps(data,separators=(',',':'),allow_nan=False)+'\n')
    (a.output/'input.txt').write_bytes(fixture(data))
    for name in ('manifest.json','input.txt'):
        with (a.output/name).open('rb') as f:os.fsync(f.fileno())
    (a.output/'preparation.json').write_text(json.dumps(dict(elapsed_s=time.perf_counter()-started,scope='source read selection all input encoding write flush fsync; no LP'),indent=2)+'\n')

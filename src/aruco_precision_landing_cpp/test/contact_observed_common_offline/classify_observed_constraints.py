#!/usr/bin/env python3
"""Classify previously independently verified 39/42 margins without changing thresholds."""
import argparse
import collections
import json
from pathlib import Path
p=argparse.ArgumentParser(description=__doc__);p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
out={};total=collections.Counter()
for path in sorted(a.cases.glob('*_steps.jsonl')):
    pc=collections.Counter();tc=collections.Counter();samples=0
    for line in path.open():
        m=json.loads(line)['metrics'];samples+=1
        for j,v in enumerate(m['path']):
            if v<-1e-8:pc[str(j)]+=1;total[f'path{j}']+=1
        for j,v in enumerate(m['terminal']):
            if v<-1e-8:tc[str(j)]+=1;total[f'terminal{j}']+=1
    out[path.name]={'samples':samples,'path_negative_component_counts':dict(pc),'terminal_negative_component_counts':dict(tc)}
report={'scope':'Classification of previously independently verified actual 39/42 margins, preserves all failures','path_layout':'0..19 fourfoot gap/bbox;20..27 controlbounds;28..35 thrust/rate slew;36attitude;37..38qnorm','per_case':out,'aggregate_component_counts':dict(total),'protected_controller_thresholds_unchanged':True}
with a.output.open('x') as f:json.dump(report,f,indent=2);f.write('\n')
print(json.dumps({'path':{k:v for k,v in total.items() if k.startswith('path')}}))

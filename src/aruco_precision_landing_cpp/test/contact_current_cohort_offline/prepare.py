"""Read-only original193 extraction, runtime P/spec only; old q/points stay evaluation-only."""
import argparse
import json
import lzma
import os
import time
from fractions import Fraction as F
from pathlib import Path
from common import SOURCE,SOURCE_SHA,RAW,RAW_SHA,need,hashed,same,dump


def prepare(root,out):
    started=time.perf_counter();out.mkdir(parents=True,exist_ok=False)
    source=json.loads(hashed(root/SOURCE,SOURCE_SHA).read_bytes());reference=None;proofs={}
    with lzma.open(hashed(root/RAW,RAW_SHA),'rt') as f:
        for line in f:
            r=json.loads(line)
            if r['record']=='frame' and r['id']==193:reference=r
            if r['record']=='current_query_proof' and r['frame_id']==193:proofs[r['axis'],r['leaf']]=r
    need(reference is not None and reference['origin']==1009.65 and len(proofs)==275,'complete original193')
    expected=[];inputs=[]
    for axis in range(6):
        models=[];queries=[[] for _ in range(6)]
        for m in source['models']:
            if m['axis']!=axis:continue
            r=proofs[axis,m['key'][3]]
            need(m['frame_id']==193 and m['samples']==r['samples']==171 and m['revision']==r['rhs_revision'] and same(m['original_spec'],r['spec']) and r['query_time']==m['observed_time']==1009.65,'full current spec/version')
            local=len(models);models.append(dict(id=m['id'],axis=axis,revision=m['revision'],problem=m['problem'],spec=m['original_spec'],observed=m['observed_time'],interval=r['interval'],key=m['key'],samples=m['samples']))
            for g,q in enumerate(r['supports']):
                d,sgn=divmod(g,2);sgn=2*sgn-1
                need(q['derivative']==d and q['sign']==sgn and q['tau']==0.,'original six current directions')
                c=F(q['pad'])+sgn*F(m['original_spec']['offset'] if d==0 else 0.)
                queries[g].append(dict(leaf=local,id=m['id'],revision=m['revision'],q=q['q'],constant_exact=str(c),pad=q['pad']))
        need(models and len(queries)==6 and all(len(q)==len(models) for q in queries),'entire axis')
        item=dict(axis=axis,models=models,observed=1009.65,jerk=reference['axes'][axis]['physical_jerk_cap'])
        dump(out/f'axis{axis}.json',item);inputs.append(item);expected.append(queries)
    need(sum(len(x['models']) for x in inputs)==275 and sum(len(q) for g in expected for q in g)==1650,'275/36/1650')
    dump(out/'reference.json',dict(origin=reference['origin'],reference=reference['axes'],original_continuous=reference['continuous']))
    dump(out/'expected.json',dict(queries=expected,source_sha256=SOURCE_SHA,raw_sha256=RAW_SHA))
    for p in out.iterdir():
        with p.open('rb') as f:os.fsync(f.fileno())
    dump(out/'preparation.json',dict(elapsed_s=time.perf_counter()-started,scope='full original read SHA extraction encoding write fsync; no native calls; old q only expected.json not worker input'))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--root',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args();prepare(a.root,a.output)

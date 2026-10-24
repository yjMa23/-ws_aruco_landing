"""Shared read-only paths and original direction extraction; never a proposal/dual seed."""
import hashlib
import json
from pathlib import Path
import sys
HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE/'contact_current_cohort_offline'))
from common import SOURCE,SOURCE_SHA,RAW,RAW_SHA,module,need,same,dump,finite_tree,hashed
cpj=module('witness_cpj',HERE/'contact_prediction_journal_offline/independent_journal.py')
OLD_STREAM='build/contact_current_cohort_20261024/actual/axis5.cpj'
OLD_SHA='2cc2bb10c42a20671c84adbebf64736e660315a7736793c878c16ef69819e934'


def case(root):
    source=json.loads(hashed(root/SOURCE,SOURCE_SHA).read_bytes());m=source['models'][186]
    need(m['id']==186 and m['axis']==5 and m['revision']==34 and m['samples']==171 and m['observed_time']==1009.65,'original model identity')
    with hashed(root/OLD_STREAM,OLD_SHA).open('rb') as f:records=[v for _,_,v in cpj.records(f)]
    queries=[]
    for g in (0,1):
        record=next(r for r in records if r['record']=='directions' and r['group']==g)
        q=next(v for v in record['queries'] if v['id']==186)
        need(q['leaf']==0 and q['revision']==34,'original actual direction')
        queries.append(dict(q=q['q'],constant_interval=q['constant_interval']))
    model=dict(id=m['id'],axis=m['axis'],revision=m['revision'],problem=m['problem'],samples=m['samples'],observed=m['observed_time'],spec=m['original_spec'])
    return dict(model=model,queries=queries)

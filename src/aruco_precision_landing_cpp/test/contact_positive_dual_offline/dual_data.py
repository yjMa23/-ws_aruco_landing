"""Bind every paid original native return, never a live discovery oracle."""
import hashlib
import json
from pathlib import Path
import sys
HERE=Path(__file__).resolve().parent.parent
sys.path.insert(0,str(HERE/'contact_physical_interpolation_offline'))
from physical_data import module,need,same,dump,finite_tree,cpj
physical=module('positive_previous_physical',HERE/'contact_physical_interpolation_offline/verify_physical.py')
INPUT_SHA='407112a9d2a429ed17179c45ce7a34754bb25b77540d235d90e5ab58657ff0ca'
RAW_SHA='7226a74c98098c35e48d4f7095da9fb426608f193e66cf61bebc4f9109568cce'


def prepared(root):
    previous=(root/'build/contact_physical_interpolation_20261024').resolve().parent;path=previous/'frozen_execution/input.json';raw=previous/'actual/raw.cpj'
    need(hashlib.sha256(path.read_bytes()).hexdigest()==INPUT_SHA and hashlib.sha256(raw.read_bytes()).hexdigest()==RAW_SHA,'original paid input/raw SHA')
    old=physical.audit(root,path,previous/'actual');need(old['pass_math'] and old['complete'] and not old['development_pass'],'original certified but stopped transaction')
    data=json.loads(path.read_bytes());models=[];mapping={}
    for axis in range(6):
        for leaf,m in enumerate(data['axes'][axis]['models']):mapping[axis,leaf]=len(models);models.append(m)
    with raw.open('rb')as f:records=[r for _,_,r in cpj.records(f)]
    jobs=[]
    for owner,(part,clock)in enumerate(physical.streams(records)):
        directions={r['group']:r for r in part if r['record']=='directions'}
        for r in part:
            if r['record']!='upper' or not r['raw']['backend_attempted']:continue
            native=r['raw']['backend'];meta=directions[r['group']];query=meta['queries'][r['leaf']]
            jobs.append(dict(source=dict(owner=owner,axis=owner//2,sign=owner%2*2-1,group=r['group'],tau=meta['tau'],leaf=r['leaf'],revision=r['revision']),model=mapping[owner//2,r['leaf']],q=r['q'],dual=native['dual'],native_bound=native['bound'],native_status=native['status'],native_iterations=native['iterations'],old_sparse_bound=r['raw']['sparse_bound'],constant_interval=query['constant_interval']))
    need(len(models)==275 and len(jobs)==83,'all275 and all83 paid native returns')
    return dict(models=models,jobs=jobs,reference_axes=data['reference_axes'],source=dict(input_sha256=INPUT_SHA,raw_sha256=RAW_SHA,only_paid_dual_postprocessing=True,old_complete_window_s=old['old_complete_window_s']))

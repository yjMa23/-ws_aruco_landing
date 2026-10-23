"""Independently verify raw H0 parity and every derived source point, ball, and H gate."""
from pathlib import Path
import argparse
import csv
import hashlib
import importlib.util
import json
import struct
import numpy as np

MATH=Path(__file__).resolve().parents[1]/'contact_process_noise_envelope_offline/independent_replay.py'
spec=importlib.util.spec_from_file_location('selected_source_independent_math',MATH)
reference=importlib.util.module_from_spec(spec);spec.loader.exec_module(reference)


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb')as source:
        for part in iter(lambda:source.read(1024*1024),b''):h.update(part)
    return h.hexdigest()


def record(stream,tick,width,allowed):
    raw=stream.read(8)
    if len(raw)!=8:raise ValueError('truncated point header')
    actual,n=struct.unpack('<II',raw)
    if actual!=tick or n not in allowed:raise ValueError('point identity/count mismatch')
    raw=stream.read(n*width*8)
    if len(raw)!=n*width*8:raise ValueError('truncated point payload')
    data=np.frombuffer(raw,dtype='<f8').reshape(n,width)
    if not np.isfinite(data).all():raise ValueError('nonfinite point')
    return data


def replay(actual,golden,artifact):
    assert sha(artifact)=='da020f2b387ec39bfebaac7d4099ac5bc864f79dc43ca6589e073ecd375dc67a'
    expected = golden if isinstance(golden,dict) else {name:sha(golden/name)for name in ['coarse.bin','dense.bin','frame_meta.csv','summary.json']}
    for name in ['coarse.bin','dense.bin','frame_meta.csv','summary.json']:
        assert sha(actual/name)==expected[name],('raw model changed',name)
    meta=list(csv.DictReader((actual/'frame_meta.csv').open()))
    qualified=list(csv.DictReader((actual/'qualification.csv').open()));assert len(meta)==len(qualified)==3005
    bounds=np.array(json.loads(artifact.read_text())['global_bounds']);assert bounds.shape==(201,4)
    accepted=points=0;maximum=0.;reasons={};guard_states={}
    with (actual/'coarse.bin').open('rb')as coarse,(actual/'qualified_points.bin').open('rb')as published:
        assert coarse.readline()==b'SINGER_COARSE_V1\n'
        assert published.readline()==b'SELECTED_QUALIFIED_POINTS_V1\n'
        for index,(row,q)in enumerate(zip(meta,qualified)):
            tick=index%601;c=record(coarse,tick,20,{0,21});p=record(published,tick,24,{0,201})
            assert q['episode']==row['episode'] and int(q['tick'])==tick and float(q['raw_H'])==0.
            supported=bool(int(row['valid']) and int(row['supported']) and int(row['status'])==1 and
                           float(row['age'])==0. and int(row['accepted_count'])>=20)
            valid=False
            if supported:
                values,margins=reference.reference(c,bounds);valid=bool((margins>=0.).all())
            assert bool(int(q['accepted']))==valid and float(q['qualified_H'])==(1. if valid else 0.)
            assert len(p)==(201 if valid else 0)
            status=int(q['guard_status']);guard_states[status]=guard_states.get(status,0)+1
            if valid:
                maximum=max(maximum,reference.compare(p,values[:201]))
                assert np.array_equal(p[:,20:],bounds)
                assert status==0 and q['reason']=='ACCEPTED_OFFLINE_SELECTED_JOINT_CONTINUOUS'
                accepted+=1;points+=len(p)
            else:assert status!=0
            reasons[q['reason']]=reasons.get(q['reason'],0)+1
        assert coarse.read()==published.read()==b''
    times=list(csv.DictReader((actual/'timing.csv').open()));assert len(times)==3005
    for i,row in enumerate(times):
        assert int(row['frame'])==i
        values=[float(row[k])for k in ['input_parse_s','producer_s','through_output_s','through_cost_record_s']]
        assert np.isfinite(values).all() and min(values)>=0 and values[2]>=values[0]+values[1] and values[3]>=values[2]
    cost={key:reference.costs([float(row[key])for row in times])for key in ['input_parse_s','producer_s','through_output_s','through_cost_record_s']}
    return dict(pass_=True,frames=3005,raw_Producer_H_s=0,derived_offline_H_max_s=1,
        accepted_origins=accepted,qualified_points=points,maximum_independent_difference=maximum,
        exact_frozen_201_balls_preserved=True,reasons=reasons,actual_shared_guard_status_counts=guard_states,
        raw_files_equal_to_golden={name:sha(actual/name)for name in ['coarse.bin','dense.bin','frame_meta.csv','summary.json']},
        derived_workflow_timing_seconds=cost,producer_column_includes_derived_guard_and_qualified_output=True,
        runtime_or_execution_qualified=False,controller_or_plant=False,real_safety_probability=False,landing_success=None,
        reader_sha256=sha(__file__),math_reader_sha256=sha(MATH),GOAL='ACTIVE')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--actual',type=Path,required=True);p.add_argument('--golden',type=Path);p.add_argument('--golden-manifest',type=Path)
    p.add_argument('--artifact',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    assert (a.golden is None)!=(a.golden_manifest is None)
    golden=json.loads(a.golden_manifest.read_text())if a.golden_manifest else a.golden
    report=replay(a.actual,golden,a.artifact)
    with a.output.open('x')as out:json.dump(report,out,indent=2);out.write('\n')
    print(json.dumps({k:report[k]for k in ['pass_','frames','accepted_origins','qualified_points','maximum_independent_difference','GOAL']}))

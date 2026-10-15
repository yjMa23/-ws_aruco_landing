#!/usr/bin/env python3
"""Freeze explicit fixtures plus optional read-only actual TERMINAL state/cache."""
import argparse
import hashlib
import json
import math
import shutil
from pathlib import Path

parser = argparse.ArgumentParser()
parser.add_argument('--fixtures', type=Path, required=True)
parser.add_argument('--cases', type=Path)
parser.add_argument('--output', type=Path, required=True)
parser.add_argument('--manifest', type=Path, required=True)
args = parser.parse_args()
base = json.loads(args.fixtures.read_text())
assert base['schema'] == 'explicit-synthetic-postcapture-fixtures-v1'
inputs = []
frozen=args.output.parent/'frozen_fixture.json'
shutil.copy2(args.fixtures,frozen)
files = {str(frozen): hashlib.sha256(frozen.read_bytes()).hexdigest()}
for row in base['cases']:
    q = [math.cos(row['roll']/2), math.sin(row['roll']/2), 0., 0.]
    inputs.append(dict(row, x=row['p']+row['v']+q+row['u'][1:], old=row['u'],
                       start=0., end=1., epoch=20261012, adoption=1,
                       created=1000., adopted=1000., source='EXPLICIT_EXECUTED_OFFLINE_FIXTURE'))
actual = None
if args.cases:
    steps = args.cases/'method_3_scene_0_steps.jsonl'
    events = args.cases/'method_3_scene_0_events.jsonl'
    rows = [json.loads(x) for x in steps.read_text().splitlines()]
    row = next(x for x in reversed(rows) if x['producer']=='TERMINAL' and x['kind']=='NORMAL_ZOH')
    ad = next(x for x in map(json.loads, events.read_text().splitlines())
              if x.get('kind')=='ADOPT' and x.get('sequence')==row['adoption'])
    assert ad['producer']=='TERMINAL' and ad['u']==row['u'] and ad['previous']==row['old']
    cycle = int(round((row['cache_time']-1000)/.05))
    reqpath = args.cases/f'method_3_scene_0_tick_{cycle}_accepted_request.json'
    request = json.loads(reqpath.read_text())['request']
    assert abs(request['fixed_terminal_time_s']-row['b'])<1e-10
    assert request['evidence']=='SYNTHETIC_DEVELOPMENT'
    assert all(node[:13]==request['deck_nodes'][0][:13] for node in request['input_deck_nodes'])
    assert request['deck_nodes'][0][:13]==[0,0,0,0,0,0,0,1,0,0,0,0,0]
    source = args.cases/f'common_scene_0_tick_{int(round((row["b"]-1000)/.05))}.json'
    source_data=json.loads(source.read_text())
    assert source_data['physical']==request['physical33']
    assert min(row['metrics']['gap'])>0
    for path in (steps,events,reqpath,source):
        files[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
    actual={'executed_row':row,'adoption':ad,'request_identity':{
        k:v for k,v in request.items() if k not in ('deck_nodes','input_deck_nodes')},
        'source_first':source_data['points'][0], 'physical33':source_data['physical']}
    epoch=request['expected_epoch']
    inputs.append(dict(name='ACTUAL_TERMINAL_CACHE_CONTINUATION',x=row['next']+row['u'][1:],
                       u=row['u'],old=row['old'],window=[14.55,14.65],touch=False,
                       rebound=False,settle=False,start=row['b']-1000,end=row['b']-1000+1.,
                       epoch=epoch,adoption=row['adoption'],created=row['cache_time'],
                       adopted=ad['time'],source=request['provenance']))

def vec(v):
    return '{'+','.join(format(float(x),'.17g') for x in v)+'}'

code=['inline std::vector<Fixture> frozen_fixtures(){std::vector<Fixture> out;']
for row in inputs:
    code+=['{Fixture f;', 'f.name='+json.dumps(row['name'])+';',
           'f.initial=from_vector(V13'+vec(row['x'])+',false);',
           'f.u=control('+vec(row['u'])+');f.old=control('+vec(row['old'])+');',
           f'f.start={row["start"]:.17g};f.end={row["end"]:.17g};',
           f'f.window_lo={row["window"][0]:.17g};f.window_hi={row["window"][1]:.17g};',
           f'f.expect_touch={str(row["touch"]).lower()};f.expect_rebound={str(row["rebound"]).lower()};f.expect_settle={str(row["settle"]).lower()};',
           'f.expected_failure='+json.dumps(row.get('failure',''))+';',
           f'f.identity={{{row["epoch"]},{row["epoch"]},{row["adoption"]},'+json.dumps(row['source'])+
           f',{row["created"]:.17g},{row["adopted"]:.17g},{1000+row["start"]:.17g}'+'};']
    motion=row.get('motion',{})
    if motion:
        code+=['f.motion.motion=static_cast<TerminalSyntheticDeckMotion>('+str(motion['mode'])+');',
               'f.motion.translation_velocity_ned_mps=Eigen::Vector3d'+vec(motion['translation'])+';']
        for channel in ('heave','roll','pitch'):
            amplitude,frequency,phase=motion[channel]
            suffix='m' if channel=='heave' else 'rad'
            code+=[f'f.motion.{channel}_amplitude_{suffix}={amplitude};f.motion.{channel}_angular_frequency_radps={frequency};f.motion.{channel}_phase_rad={phase};']
    code+=['out.push_back(f);}']
code+=['return out;}']
args.output.write_text('\n'.join(code)+'\n')
args.manifest.write_text(json.dumps({'schema':base['schema'],'contact':base['contact'],
                                    'h_s':base['h_s'],'inputs':inputs,'actual_input':actual,
                                    'source_sha256':files},indent=2,sort_keys=True)+'\n')

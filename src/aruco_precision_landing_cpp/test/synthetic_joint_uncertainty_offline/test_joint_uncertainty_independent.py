#!/usr/bin/env python3
"""Read-only independent statistical audit; no imports from the tested qualifier."""
import argparse
from array import array
import csv
import gzip
import hashlib
import json
import math
from pathlib import Path
import time

SCENES=('static','constant','heave','rollpitch','combined')
CHANNELS=('position_m','velocity_mps','orientation_rad','angular_velocity_radps')


def digest(path):
    h=hashlib.sha256()
    with path.open('rb') as f:
        for b in iter(lambda:f.read(4*1024*1024),b''):h.update(b)
    return h.hexdigest()


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source',type=Path,required=True)
    parser.add_argument('--freeze',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();start=time.monotonic()
    assert not args.output.exists()
    freeze=json.loads(args.freeze.read_text())
    artifact=json.loads((args.source/'calibration_artifact.json').read_text())
    qualification=json.loads((args.source/'qualification.json').read_text())
    declared={e['episode']:e for e in json.loads((args.source/'episode_scores.json').read_text())}
    profiles={r['episode']:r for r in csv.DictReader((args.source/'episodes.csv').open())}
    assert len(profiles)==len(declared)==995 and len({v['seed'] for v in profiles.values()})==995
    config=json.loads((args.source/'config.json').read_text())
    assert config['duration_s']==30 and config['dt_s']==.05 and config['dropout_pattern_period_s']==15
    assert artifact['scope']=='SIMULATION_STATISTICAL_EPISODE_GRID'
    assert artifact['runtime_qualified'] is False and artifact['real_H_s']==0
    assert artifact['continuous_time_qualified'] is False and artifact['execution_residual_qualified'] is False
    assert artifact['development_freeze_sha256']==digest(args.freeze)
    assert qualification['calibration_artifact_sha256']==digest(args.source/'calibration_artifact.json')
    seed_sets={role:set() for role in ('calibration','test')}
    source_count={role:{s:0 for s in SCENES} for role in seed_sets}
    for e,p in profiles.items():
        role,scene=p['split'],p['scene'];assert role in seed_sets and scene in SCENES
        seed=int(p['seed']);base=210000000 if role=='calibration' else 310000000
        index=seed-base-SCENES.index(scene)*100000
        assert 1<=index<=(99 if role=='calibration' else 100)
        assert e==f'prospective_{role}_{scene}_{seed}'
        seed_sets[role].add(seed);source_count[role][scene]+=1
    assert not seed_sets['calibration'] & seed_sets['test']
    assert all(source_count['calibration'][s]==99 and source_count['test'][s]==100 for s in SCENES)
    supported={e:array('b',[-1])*601 for e in profiles}
    valid={e:array('b',[-1])*601 for e in profiles}
    points={e:array('I',[0])*601 for e in profiles}
    counters={e:0 for e in profiles};gate_origins=gate_supported=invalid_origins=0
    gate_identity=hashlib.sha256()
    with (args.source/'origin_gate.csv').open() as f:
        for row in csv.DictReader(f):
            e=row['episode'];tick=int(row['tick']);p=profiles[e]
            assert 0<=tick<=600 and supported[e][tick]==-1
            assert row['split']==p['split'] and row['scene']==p['scene'] and row['seed']==p['seed']
            assert abs(float(row['origin_time_s'])-(1000+tick*.05))<=1e-12
            status=int(row['update_status']);v=int(row['valid']);s=int(row['supported_origin'])
            if status==0 or status==2:counters[e]=1
            elif status==1:counters[e]+=1
            elif status>=3:counters[e]=0
            assert counters[e]==int(row['accepted_since_initialization'])
            assert s==int(v==1 and status==1 and counters[e]>=20)
            supported[e][tick]=s;valid[e][tick]=v
            gate_origins+=1;gate_supported+=s;invalid_origins+=1-v
            gate_identity.update(json.dumps(row,sort_keys=True,separators=(',',':')).encode()+b'\n')
    assert gate_origins==597995 and all(all(v in (0,1) for v in a) for a in valid.values())
    maxima={e:[[0.]*4 for _ in range(21)] for e in profiles}
    rows=0;selected_rows=0;score_identity=hashlib.sha256()
    with gzip.open(args.source/'residual_samples.csv.gz','rt',newline='') as f:
        reader=csv.reader(f);header=next(reader)
        assert header==['episode','split','scene','seed','tick','origin_time_s','tau_s','supported_origin']+list(CHANNELS)
        for row in reader:
            assert len(row)==12
            e,role,scene,seed=row[:4];p=profiles[e]
            assert role==p['split'] and scene==p['scene'] and seed==p['seed']
            tick=int(row[4]);tau=float(row[6]);j=round(tau/.05);s=int(row[7])
            assert 0<=tick<=600 and 0<=j<=20 and abs(tau-j*.05)<=1e-12
            assert abs(float(row[5])-(1000+tick*.05))<=1e-12
            assert valid[e][tick]==1 and s==supported[e][tick]
            bit=1<<j;assert not points[e][tick]&bit;points[e][tick]|=bit
            errors=[float(v) for v in row[8:]]
            assert all(math.isfinite(v) and v>=0 for v in errors)
            if s:
                selected_rows+=1
                for c,value in enumerate(errors):
                    if value>maxima[e][j][c]:maxima[e][j][c]=value
            rows+=1
            if rows%1000000==0:print('RESIDUAL_ROWS_CHECKED',rows,flush=True)
    full=(1<<21)-1
    for e in profiles:
        for tick in range(601):assert points[e][tick]==(full if valid[e][tick] else 0)
    assert rows==(gate_origins-invalid_origins)*21 and selected_rows==gate_supported*21
    score_max_error=0.;matrix_max_error=0.;scores={s:[] for s in SCENES};new_scores={}
    for e,p in profiles.items():
        scale=freeze['scales'][p['scene']]
        assert len(scale)==21 and all(len(v)==4 and all(a>0 and math.isfinite(a) for a in v) for v in scale)
        score=max(maxima[e][j][c]/scale[j][c] for j in range(21) for c in range(4))
        new_scores[e]=score
        score_max_error=max(score_max_error,abs(score-declared[e]['score']))
        matrix_max_error=max(matrix_max_error,max(abs(maxima[e][j][c]-declared[e]['maxima'][j][c]) for j in range(21) for c in range(4)))
        assert abs(sum(supported[e])/601-declared[e]['supported_fraction'])<=1e-15
        if p['split']=='calibration':scores[p['scene']].append(score)
        score_identity.update(json.dumps([e,score,maxima[e]],separators=(',',':')).encode()+b'\n')
    assert score_max_error<=1e-12 and matrix_max_error<=1e-12
    # n=99, alpha=1/100: integer ceiling is (100*99)/100=99, independent of tested function.
    rank=((99+1)*99+99)//100;assert rank==99
    q={s:sorted(scores[s])[rank-1] for s in SCENES}
    assert all(len(scores[s])==99 and abs(q[s]-artifact['q'][s])<=1e-12 for s in SCENES)
    global_bounds=[[max(q[s]*freeze['scales'][s][j][c] for s in SCENES) for c in range(4)] for j in range(21)]
    bound_error=max(abs(global_bounds[j][c]-artifact['global_bounds'][j][CHANNELS[c]]) for j in range(21) for c in range(4))
    assert bound_error<=1e-12
    test_coverage={s:{'episodes':0,'inside':0,'outside':[]} for s in SCENES}
    horizon_inside={s:[[0]*4 for _ in range(21)] for s in SCENES}
    for e,p in profiles.items():
        if p['split']!='test':continue
        scene=p['scene'];inside=True
        for j in range(21):
            for c in range(4):
                covered=maxima[e][j][c]<=global_bounds[j][c]
                horizon_inside[scene][j][c]+=covered;inside=inside and covered
        test_coverage[scene]['episodes']+=1;test_coverage[scene]['inside']+=inside
        if not inside:test_coverage[scene]['outside'].append(e)
    assert all(v['episodes']==100 for v in test_coverage.values())
    actual={s:test_coverage[s]['inside']/100 for s in SCENES}
    assert actual==qualification['joint_coverage_by_scene']
    minimum_fraction=min(sum(supported[e])/601 for e in profiles)
    gate_pass=min(actual.values())>=.95 and minimum_fraction>=.50
    assert qualification['pass']==gate_pass and qualification['sim_trusted_horizon_s']==(1. if gate_pass else 0.)
    report={'pass':True,'scope':'independent residual -> supported whole-episode max -> exact rank99 -> heldout event audit',
        'imports_tested_calibration_function':False,'episodes':len(profiles),'origins':gate_origins,
        'all_valid_residual_rows':rows,'supported_origins':gate_supported,'unsupported_origins_retained':gate_origins-gate_supported,
        'invalid_origins_retained':invalid_origins,'independent_rank':rank,'independent_q':q,
        'score_max_difference':score_max_error,'matrix_max_difference':matrix_max_error,'global_bound_max_difference':bound_error,
        'independent_test_coverage':test_coverage,'independent_horizon_channel_inside':horizon_inside,
        'joint_empirical_qualification_pass':gate_pass,'minimum_supported_fraction':minimum_fraction,
        'global_position_bounds_m':{str(j*.05):global_bounds[j][0] for j in range(21)},
        'original_terminal_foot_gap_m':[0.,.010],'does_not_claim_commit_feasibility':True,
        'scene_seed_identity_disjoint':True,'origin_gate_identity_sha256':gate_identity.hexdigest(),
        'episode_score_identity_sha256':score_identity.hexdigest(),'calibration_artifact_sha256':digest(args.source/'calibration_artifact.json'),
        'residual_sha256':digest(args.source/'residual_samples.csv.gz'),'freeze_sha256':digest(args.freeze),
        'real_H_s':0,'runtime_qualified':False,'continuous_time_qualified':False,'elapsed_s':time.monotonic()-start}
    with args.output.open('x') as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:report[k] for k in ['pass','episodes','origins','all_valid_residual_rows','score_max_difference','global_bound_max_difference','elapsed_s']}),flush=True)


if __name__=='__main__':main()

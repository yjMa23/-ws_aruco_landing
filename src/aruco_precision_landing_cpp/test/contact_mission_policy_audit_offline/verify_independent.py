"""Independent exact arithmetic and actual-event audit; no tested code imports."""
import argparse,csv,hashlib,json,math,os
from fractions import Fraction as F
from pathlib import Path
import yaml


def load(p):return json.loads(p.read_text())
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def lower_time(h,p,dt):
    h=F(h);dt=F(dt);target,fast,slow,vf,vm,vs=map(F,p[:6]);assert h>=fast and fast-vf*dt>slow and slow-vm*dt>target
    return (h-fast)/vf+(fast-vf*dt-slow)/vm+(slow-vm*dt-target)/vs
def sequence(height,p,dt):
    target,fast,slow,vf,vm,vs=p[:6];height=max(height,target);result=[height]
    for _ in range(600):
        if height<=target:break
        rate=vf if height>fast else vm if height>slow else vs
        height=max(target,float(F(height)-F(float(F(rate)*F(dt)))));result.append(height)
    assert result[-1]==target
    return result
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--reference',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();run=args.run.resolve();root=run.parents[1]
    for name,digest in load(run/'protocol_before_implementation.json')['sha256'].items():assert sha(root/name)==digest
    receipt=load(run/'extracted_inputs_manifest.json');assert len(receipt['members'])==15
    for entry in receipt['members']:assert sha(run/'inputs'/entry['name'])==entry['sha256']
    summary=load(run/'actual_policy_audit.json');cases=list(csv.DictReader((run/'cases.csv').open()));series={};source_records=[];transitions={};actual_cases={}
    fields=['minimum_test_height_m','fast_height_threshold_m','slow_height_threshold_m','fast_rate_mps','medium_rate_mps','slow_rate_mps','recovery_height_m','recovery_rate_mps','max_reference_tracking_error_m']
    config=next(iter(yaml.safe_load((root/'src/aruco_precision_landing_cpp/config/px4_aruco_landing.yaml').read_text()).values()))['ros__parameters'];parameters=[config['descent.'+key]for key in fields]
    for scene in range(5):
        with(run/'inputs'/f'scene_{scene}_coarse.jsonl').open()as f:coarse=[json.loads(line)for line in f]
        with(run/'inputs'/f'scene_{scene}_events.jsonl').open()as f:events=[json.loads(line)for line in f]
        metrics=load(run/'inputs'/f'scene_{scene}_metrics.json');assert len(events)==len(coarse)==600
        selected=[];phases=[];first=True;previous=0
        for tick,(c,e)in enumerate(zip(coarse,events)):
            assert c['tick']==e['tick']==tick and e['now']==c['now']and abs(e['now']-(1000+tick*.05))<=1e-10
            assert e['advance']and e['end']>e['now']and abs(e['end']-(1000+(tick+1)*.05))<=1e-10
            if tick==0 or c['mode']!=previous:phases.append(dict(tick=tick,time=e['now'],mode=c['mode'],kind=e['kind'],height_reference=e['height_reference'],entries=c['entries'],reentries=c['reentries']))
            previous=c['mode']
            if e['kind']=='QUALIFIED_APPROACH':
                selected.append(e['height_reference'])
                if first or c['released_visual']:
                    actual_cases[f'scene{scene}_tick{tick}']=(e['now'],e['height_reference'],scene);first=False
            if c['released_visual']:assert c['mode']==0 and e['kind']=='QUALIFIED_APPROACH'
        actual=summary['episodes'][scene];assert actual['phases']==phases and actual['actual_min_visual_reference']==min(selected)
        assert actual['initial']==metrics['initial']and actual['physical33']==metrics['physical33']and len(actual['physical33'])==33
        assert metrics['terminal_commands']==0 and metrics['end_time']==1030 and metrics['periods']==600 and metrics['stop']=='MISSION_BUDGET'
        assert actual['end_reference']==metrics['height_reference']and actual['end_state']==metrics['final'];transitions[scene]=phases
    for row in csv.DictReader(args.reference.open()):series.setdefault(row['case'],[]).append(row)
    assert set(series)==set(actual_cases)=={row['case']for row in cases}
    for row in cases:
        name=row['case'];start,initial,scene=actual_cases[name];assert float(row['start_time'])==start and float(row['initial_reference'])==initial
        assert [float(row[key])for key in fields]==parameters and float(row['dt'])==.05
        expected=sequence(initial,parameters,.05);actual=series[name];assert len(actual)==len(expected)
        for step,(reference,recorded)in enumerate(zip(expected,actual)):
            assert int(recorded['step'])==step and float(recorded['reference'])==reference and float(recorded['elapsed_s'])==float(F(step)*F(.05))
            assert int(recorded['reached'])==(reference<=parameters[0])and int(recorded['phase'])==(4 if reference<=parameters[0]else 1)
        duration=(len(expected)-1)*.05;lower=lower_time(initial,parameters,.05);assert F(duration)+F(1e-10)>=lower
        next_recovery=next((p['time']for p in transitions[scene]if p['time']>start and p['mode']==1),1030.)
        source_records.append(dict(case=name,start=start,initial_reference=initial,ideal_reference_duration_s=duration,exact_lower_time_s=str(lower),optimistic_arrival=start+duration,next_actual_recovery_or_budget=next_recovery,arrival_before_next_actual_recovery=(start+duration)<=next_recovery,scope='FIXED_REFERENCE_POLICY_RECORDED_SEGMENT_NOT_PHYSICAL_UNREACHABILITY'))
    result=dict(pass_=True,actual_periods=3000,actual_episodes=5,actual_first_touch=False,actual_terminal_commands=0,verified_reference_cases=len(cases),reference_rows=sum(map(len,series.values())),cases=source_records,new_controller_plant_run=False,physical_impossibility_proved=False,H_s=0,landing_success=None)
    with args.output.open('x')as f:json.dump(result,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps({k:v for k,v in result.items()if k!='cases'}),flush=True)


if __name__=='__main__':main()

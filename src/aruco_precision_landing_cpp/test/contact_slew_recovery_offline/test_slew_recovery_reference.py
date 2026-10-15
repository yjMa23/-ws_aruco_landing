"""Freeze original recovery failures and independently replay newly adopted recovery commands."""
import argparse
import csv
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import numpy as np


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec); spec.loader.exec_module(result)
    return result


def close(a, b, budget=1e-10):
    a, b = np.asarray(a, dtype=float), np.asarray(b, dtype=float)
    assert a.shape == b.shape and np.isfinite(a).all() and np.isfinite(b).all()
    error = float(np.max(np.abs(a-b))); assert error <= budget, (error, budget)
    return error


def records(path):
    return [json.loads(line) for line in path.open()]


def emit_fixture(args):
    assert not args.output.exists()
    manifest = json.loads(args.manifest.read_text())['members']
    hashes, cases, negative = {}, [], []
    for path in sorted(args.frozen.glob('method_*_events.jsonl')):
        events = records(path); requests = [e for e in events if e['kind'] == 'RECOVERY_REQUEST']
        if not requests: continue
        name = path.name[:-13]
        paths = [path, args.frozen/(name+'_steps.jsonl'), args.frozen/(name+'_native.csv')]
        for p in paths:
            digest = hashlib.sha256(p.read_bytes()).hexdigest()
            assert digest == manifest['common/cases/'+p.name], p
            hashes[p.name] = digest
        steps = records(paths[1]); recovery = [s for s in steps if s['kind'] == 'INDEPENDENT_POSITION_RECOVERY']
        feedback = next(e for e in events if e['kind'] == 'POSITION_FEEDBACK')
        assert feedback['confirmed'] and requests[0]['time'] < feedback['time'] < recovery[0]['a']
        fault_time = requests[0]['time']-.002
        fault = next(s for s in steps if abs(s['a']-fault_time) < 1e-10)
        rows = [r for r in csv.DictReader(paths[2].open()) if float(r['time']) >= recovery[0]['a']-1e-10]
        targets = [[float(r[k]) for k in 'time dt spx spy spz svx svy svz sax say saz yaw yawspeed'.split()] for r in rows]
        assert len(targets) >= 4 and abs(targets[0][1]-.03) < 1e-12
        case = dict(name=name, scene=int(name[-1]), fault_time=fault_time, fault_z=fault['x'][2],
                    start_time=recovery[0]['a'], initial=recovery[0]['x'], previous=recovery[0]['old'], targets=targets, raw_first=recovery[0]['u'])
        cases.append(case)
        negative += [dict(name=name, step=s) for s in recovery if min(s['metrics']['path']) < -1e-8]
    assert len(cases) == 19 and len(negative) == 42
    def literal(x):
        return 'std::numeric_limits<double>::quiet_NaN()' if math.isnan(x) else repr(x)
    def array(v): return '{'+','.join(literal(x) for x in v)+'}'
    body = ['#pragma once', '#include <array>', '#include <vector>', '#include <string>', '#include <limits>',
            'namespace frozen_recovery {',
            'struct Case { std::string name; int scene; double fault_time, fault_z, start_time; std::array<double,10> initial; std::array<double,4> previous, raw_first; std::vector<std::array<double,13>> targets; };',
            'inline const std::vector<Case> cases = {']
    for c in cases:
        body.append('{"'+c['name']+'",'+str(c['scene'])+','+','.join(repr(c[k]) for k in ('fault_time','fault_z','start_time'))+','+
                    array(c['initial'])+','+array(c['previous'])+','+array(c['raw_first'])+',{'+','.join(array(t) for t in c['targets'])+'}},')
    body += ['};','}']
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text('\n'.join(body)+'\n')
    payload = dict(source_manifest_sha=hashlib.sha256(args.manifest.read_bytes()).hexdigest(), source_hashes=hashes,
                   original_recovery_cases=19, original_path_violations=42, cases=cases, original_negative_samples=negative)
    (args.output.parent/'frozen_recovery_inputs.json').write_text(json.dumps(payload, indent=2)+'\n')
    print(json.dumps(dict(frozen_cases=19, original_violations=42, source_files=len(hashes))))


def replay(args):
    assert not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    common = module('slew_common_ref', tests/'contact_common_mission_offline/test_common_mission_reference.py')
    vertical = module('slew_vertical_ref', tests/'contact_baseline_vertical_offline/test_vertical_task_reference.py')
    point = module('slew_point_ref', tests/'contact_uncertainty_offline/test_contact_uncertainty_reference.py')
    native = module('slew_native_ref', tests/'contact_native_offline/test_native_float_reference.py')
    plant = module('slew_plant_ref', tests/'contact_approach_offline/test_contact_approach_reference.py')
    protocol = module('slew_protocol_ref', tests/'contact_window_offline/test_window_protocol_reference.py')
    physical = np.asarray(json.loads((args.build/'cases/physical.json').read_text()))
    parameters = json.loads((args.build/'native/native_headers/native_default_parameters.json').read_text())['parameters']
    frozen = json.loads(args.frozen.read_text()); cases = {c['name']:c for c in frozen['cases']}
    errors = dict(native_float=0., body_point=0., governor=0., plant=0., metrics=0., interval=0., exact_zoh=0.)
    lower, upper, slew = np.array([0.,-1.5,-1.5,-1.5]), np.array([30.,1.5,1.5,1.5]), np.array([3.,.15,.15,.15])
    count, controls, minima, intervals, durations, timings = 0, 0, [], [], [], []
    for name, case in cases.items():
        cfg = vertical.configuration(case['scene']); x = np.asarray(case['initial']); previous = np.asarray(case['previous']); time = case['start_time']
        rows = list(csv.DictReader((args.build/'cases'/f'{name}_native.csv').open())); steps = records(args.build/'cases'/f'{name}_steps.jsonl')
        index, integral = 0, np.zeros(3, dtype=np.float32)
        for k, row in enumerate(rows):
            target = np.asarray(case['targets'][k]); close(float(row['time']), target[0])
            close([float(row[n]) for n in 'spx spy spz'.split()], target[2:5], 0.)
            close([float(row[n]) for n in 'svx svy svz'.split()], target[5:8], 0.)
            rb = point.rotate(x[6:10]); arm = physical[8:11]
            acceleration = np.array([0.,0.,physical[1]])-previous[0]/physical[0]*rb[:,2]
            body = np.r_[x[:3]-rb@arm, x[3:6]-rb@np.cross(previous[1:],arm), acceleration-rb@np.cross(previous[1:],np.cross(previous[1:],arm))]
            errors['body_point'] = max(errors['body_point'], close(body,[float(row[n]) for n in 'px py pz vx vy vz ax ay az'.split()],1e-12))
            close(x[6:10],[float(row[n]) for n in 'qw qx qy qz'.split()],1e-12)
            expected = native.controller(row, integral, parameters)
            requested = np.r_[float(row['T']),[float(row[n]) for n in 'wx wy wz'.split()]]
            errors['native_float'] = max(errors['native_float'],close(np.r_[expected[5],expected[4]],requested,5e-5))
            actual = np.array([float(row[n]) for n in 'gT gwx gwy gwz'.split()])
            delta = slew*target[1]/.05
            governed = np.maximum(np.maximum(lower,previous-delta),np.minimum(requested,np.minimum(upper,previous+delta)))
            errors['governor'] = max(errors['governor'],close(governed,actual,1e-12))
            end = target[0]+target[1]
            while index < len(steps) and steps[index]['b'] <= end+1e-10:
                step = steps[index]; close(step['a'],time);close(step['x'],x);close(step['u'],actual);close(step['old'],previous)
                expected_next = plant.rk4(x,actual,physical,step['b']-step['a'])
                errors['plant'] = max(errors['plant'],close(expected_next,step['next']))
                errors['exact_zoh'] = max(errors['exact_zoh'],close(plant.exact(x,actual,physical,step['b']-step['a']),step['next']))
                interval=protocol.interval(x,np.asarray(step['next']),actual,physical,cfg,step['a']-1000.,step['b']-step['a'])
                errors['interval'] = max(errors['interval'],close(interval,step['interval']))
                assert min(interval)>0.;intervals.append(min(interval))
                errors['metrics'] = max(errors['metrics'],common.metric_reference(point,np.asarray(step['next']),actual,previous,cfg,step['b']-1000.,physical,step['metrics']))
                minimum = min(step['metrics']['path']); assert minimum >= -1e-8 and min(step['metrics']['gap'])>0.
                minima.append(minimum);count+=1;time=step['b'];x=np.asarray(step['next']);index+=1
            previous=actual;controls+=1
        assert index == len(steps)
        summary=json.loads((args.build/'cases'/f'{name}_summary.json').read_text())
        close(x,summary['final']);assert case['fault_z']-x[2]>=.05 and x[5]<0 and time-case['fault_time']<=.8
        assert summary['recovered'] and not summary['actual_touchdown'];durations.append(time-case['fault_time']);timings+=summary['controller_wall_s']
    assert count>800 and controls>=76
    result=dict(**{'pass':True},cases=19,actual_steps=count,adopted_governor_controls=controls,path_min=min(minima),geometry_interval_min=min(intervals),errors=errors,
                recovery_duration_max=max(durations),complete_controller_s=common.statistics(timings),original_path_violations_preserved=42,
                tested_binary_or_native_called=False,source_targets_frozen=True,full_common_task_qualified=False,
                actual_touchdown=False,landing_success=None,real_H_s=0)
    args.output.write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result))


def main():
    p=argparse.ArgumentParser();p.add_argument('--emit-fixture',action='store_true');p.add_argument('--frozen',type=Path,required=True)
    p.add_argument('--manifest',type=Path);p.add_argument('--build',type=Path);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    if a.emit_fixture:emit_fixture(a)
    else:replay(a)


if __name__=='__main__':main()

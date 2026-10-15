"""Independent task formulas and complete actual-control replay; no tested binary calls."""
import argparse, csv, importlib.util, json, math
from pathlib import Path
import numpy as np
import yaml


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec); spec.loader.exec_module(result)
    return result


def close(a, b, budget=1e-10):
    error = float(np.max(np.abs(np.asarray(a)-np.asarray(b))))
    assert error <= budget, error
    return error


def configuration(scene):
    amplitude = [0.]*9; velocity = [0.]*3
    if scene == 1: velocity = [.15, -.05, 0.]
    if scene == 2: amplitude[:3] = [.015, .6, .2]
    if scene == 3: amplitude[3:] = [2*math.pi/180, .5, .1, 1.5*math.pi/180, .4, -.2]
    if scene == 4:
        velocity = [.1, -.03, 0.]
        amplitude = [.01, .5, .15, 1.5*math.pi/180, .45, .1, math.pi/180, .35, -.15]
    return {'motion':scene, 'origin_ned_m':[0.]*3, 'translation_velocity_ned_mps':velocity,
            'heave_roll_pitch_amplitude_frequency_phase':amplitude}


class TaskReference:
    """Independent scalar original-window/descent/final state and vertical target oracle."""
    def __init__(self, parameters):
        self.p = parameters; self.state = 0; self.window = False; self.since = None
        self.ref = 0.; self.relative = False; self.started = False; self.final = False
        self.locked = False

    def update(self, t, body, deck, row, visual=True, short_loss=False):
        p = self.p; before = self.state; now = 1000.+t; height = deck[2]-body[2]
        rejection = 0; duration = 0.; dp = fp = -1; ref_velocity = None
        if before != 0:
            if not visual: rejection |= 1
            prefix = 'exit_' if self.window else 'enter_'
            if np.linalg.norm(deck[:2]-body[:2]) > p['landing_window.'+prefix+'horizontal_error_m']: rejection |= 16
            if np.linalg.norm(deck[3:5]-body[3:5]) > p['landing_window.'+prefix+'relative_speed_mps']: rejection |= 32
            # The upward normal's tilt equals acos(cos(roll)*cos(pitch)); no Euler branch ambiguity.
            normal = self.point.rotate(deck[6:10])[:, 2]
            if math.acos(np.clip(-normal[2], -1, 1)) > p['landing_window.'+prefix+'max_tilt_deg']*math.pi/180: rejection |= 64
            if not p['landing_window.minimum_relative_height_m'] <= height <= p['landing_window.maximum_relative_height_m']: rejection |= 128
            if rejection: self.window = False; self.since = None
            else:
                if self.since is None: self.since = now
                duration = max(0., now-self.since)
                self.window |= duration >= p['landing_window.required_duration_s']
        assert int(row['before']) == before and int(row['window']) == self.window
        if 'reject' in row: assert int(row['reject']) == rejection
        if 'duration' in row: close(float(row['duration']), duration)
        start = before == 1 and self.window and not self.locked
        z = -p['rendezvous_altitude_m']
        if before in (2, 3, 6) or start or (before == 1 and self.relative):
            old = self.ref
            if not self.relative:
                self.ref = max(height, p['descent.minimum_test_height_m']); self.relative = True
                dp = 1 if self.window else 0; old = self.ref
            elif before == 6 or (not visual and short_loss) or rejection & (4|8|128|256):
                if self.ref < p['descent.recovery_height_m']:
                    self.ref = min(p['descent.recovery_height_m'], self.ref+p['descent.recovery_rate_mps']*.05)
                    self.started = True; dp = 3
                else: dp = 2
            elif not self.window: dp = 2 if self.started else 0
            elif self.ref <= p['descent.minimum_test_height_m']: self.ref = p['descent.minimum_test_height_m']; dp = 4
            elif abs(height-self.ref) > p['descent.max_reference_tracking_error_m']: dp = 2
            else:
                band = 'fast' if self.ref > p['descent.fast_height_threshold_m'] else (
                    'medium' if self.ref > p['descent.slow_height_threshold_m'] else 'slow')
                self.ref = max(p['descent.minimum_test_height_m'], self.ref-p['descent.'+band+'_rate_mps']*.05)
                self.started = True; dp = 4 if self.ref <= p['descent.minimum_test_height_m'] else 1
            ref_velocity = (old-self.ref)/.05
            z = deck[2]+deck[5]*p['motion_predictor.additional_prediction_horizon_s']-self.ref
        elif before in (4, 5):
            old = self.ref
            if not self.final:
                self.ref = np.clip(self.ref, p['final_descent.minimum_command_height_m'], p['final_descent.entry_height_m'])
                old = self.ref; self.final = True; fp = 4
            elif abs(height-self.ref) > p['final_descent.max_reference_tracking_error_m']: fp = 4
            elif not self.window and not (rejection & ~128 == 0 and
                self.ref <= p['final_descent.terminal_descent_entry_height_m'] and height <= p['final_descent.contact_slowdown_height_m']): fp = 4
            elif self.ref <= p['final_descent.minimum_command_height_m']: self.ref = p['final_descent.minimum_command_height_m']; fp = 4
            else:
                contact = self.ref <= p['final_descent.contact_slowdown_height_m']
                floor = p['final_descent.minimum_command_height_m'] if contact else p['final_descent.contact_slowdown_height_m']
                rate = p['final_descent.contact_rate_mps'] if contact else p['final_descent.approach_rate_mps']
                self.ref = max(floor, self.ref-rate*.05); fp = 1
            ref_velocity = (old-self.ref)/.05
            z = deck[2]+deck[5]*p['motion_predictor.additional_prediction_horizon_s']-self.ref
        if before == 0: self.state = 1; self.window = False; self.since = None
        elif start: self.state = 2
        elif dp >= 0:
            if before == 6 and dp == 2 and self.ref >= p['descent.recovery_height_m']:
                self.state = 1; self.locked = True; self.window = False; self.since = None
            elif before == 3 and dp == 4 and self.window: self.state = 4; self.final = False
            elif dp == 3: self.state = 6
            elif before == 2 and dp == 4: self.state = 3
        elif fp == 1: self.state = 4
        assert int(row['after']) == self.state and int(row['descend_phase']) == dp and int(row['final_phase']) == fp
        close(float(row['ref']), self.ref)
        if 'locked' in row: assert int(row['locked']) == self.locked
        velocity = None if ref_velocity is None else np.clip(
            p['vertical_velocity_feedforward.deck_velocity_gain']*deck[5]+ref_velocity,
            -p['vertical_velocity_feedforward.max_abs_mps'], p['vertical_velocity_feedforward.max_abs_mps'])
        return float(np.float32(z)), None if velocity is None else float(np.float32(velocity))


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--build', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True); args = parser.parse_args()
    assert not args.output.exists()
    tests = Path(__file__).resolve().parents[1]
    bridge = module('vertical_bridge_reference', tests/'contact_baseline_offline/test_baseline_bridge_reference.py')
    protocol = module('vertical_point_reference', tests/'contact_window_offline/test_window_protocol_reference.py')
    point = protocol.point
    native = module('vertical_native_reference', tests/'contact_native_offline/test_native_float_reference.py')
    source = tests.parent/'config/px4_aruco_landing.yaml'
    parameters = next(iter(yaml.safe_load(source.read_text()).values()))['ros__parameters']
    generated = json.loads((args.build/'vertical_headers/frozen_vertical_profiles.json').read_text())
    assert all(parameters[k] == v for k, v in generated['source_parameters'].items())
    assert not generated['runtime_snapshot'] and not parameters['descent.enabled'] and not parameters['final_descent.enabled']
    native_parameters = json.loads((args.build/'baseline/native/native_headers/native_default_parameters.json').read_text())['parameters']
    cases = args.build/'vertical_cases'; controls = bridge.rows(cases/'controls.csv'); plant = bridge.rows(cases/'plant.csv')
    points = bridge.rows(cases/'points.csv'); logs = bridge.rows(cases/'task.csv'); margins = bridge.rows(cases/'margins.csv')
    trials = bridge.rows(cases/'boundary_trials.csv')
    physical = np.array([float(row['value']) for row in csv.DictReader((cases/'physical.csv').open())])
    episodes = []; point_error = native_error = plant_error = metric_error = 0.; times = []; solve_times = []
    counts = {'generated_commands':0, 'actual_steps':0, 'boundary_trials':0, 'path_violations':0, 'terminal_rejecting_samples':0}
    for summary in csv.DictReader((cases/'metrics.csv').open()):
        group = summary['group']; scene = int(summary['scene']); profile = int(summary['profile']); cfg = configuration(scene)
        rows = controls[group]; actual = plant[group]; assert len(rows) == len(points[group]) == len(logs[group]) == int(summary['commands'])
        assert len(actual)-1 == len(margins[group]) == int(summary['steps'])
        x = bridge.vec(actual[0], 'px py pz vx vy vz qw qx qy qz'); integral = np.zeros(3, dtype=np.float32)
        oracle = TaskReference(parameters); oracle.point = point; model_limit = False
        for k, command in enumerate(rows):
            pt = points[group][k]; task = logs[group][k]; body = bridge.vec(pt, 'px py pz vx vy vz')
            q = bridge.vec(pt, 'qw qx qy qz'); rate = bridge.vec(pt, 'pwx pwy pwz'); R = bridge.rotation(q); arm = -physical[8:11]
            expected_point = [x[:3]+R@arm, x[3:6]+R@np.cross(rate,arm),
                bridge.vec(pt,'gax gay gaz')+R@np.cross(rate,np.cross(rate,arm))]
            for expected, saved in zip(expected_point, [body[:3],body[3:6],bridge.vec(pt,'ax ay az')]):
                point_error = max(point_error, close(expected,saved,1e-12))
            close(x, bridge.vec(pt, 'gpx gpy gpz gvx gvy gvz qw qx qy qz'))
            t = k*.05; deck = point.synthetic_deck(cfg,t); z, vz = oracle.update(t,body,deck,task)
            close(z,float(command['spz']),0)
            if vz is None: assert math.isnan(float(command['svz']))
            else: close(vz,float(command['svz']),0)
            assert int(task['touchdown']) == (1 if k else 0) and int(task['detector_after']) == 1
            assert int(task['held']) == int(task['locked']) == 0
            if profile > 0:
                terminal = int(task['before']) in (4,5)
                assert int(task['called']) == int(not terminal)
                if terminal: assert int(task['success']) == 0 and int(task['used_rule']) == 1 and math.isnan(float(command['sax']))
            expected = native.controller(command, integral, native_parameters)
            saved = [native.vec(command,'ovx ovy ovz'), native.vec(command,'oax oay oaz'), native.vec(command,'tx ty tz'),
                native.vec(command,'dqw dqx dqy dqz'), native.vec(command,'wx wy wz'), float(command['T']), np.float32(command['body_tz'])]
            if np.dot(expected[3],saved[3]) < 0: saved[3] = -saved[3]
            for a,b in zip(expected,saved):
                a,b = np.asarray(a,dtype=float),np.asarray(b,dtype=float)
                assert np.array_equal(np.isnan(a),np.isnan(b)); mask = np.isfinite(a)
                if np.any(mask): native_error = max(native_error, close(a[mask],b[mask],5e-5))
            u = np.r_[float(command['T']),bridge.vec(command,'wx wy wz')]
            previous = np.r_[float(pt['prevT']),rate]
            for j in range(10):
                step = k*10+j+1; y = bridge.step(x,u,.005)
                path, terminal, data = point.nominal(np.r_[y,u,previous,point.synthetic_deck(cfg,step*.005),physical])
                if step == len(actual):
                    boundary = trials[group][0]; assert len(trials[group]) == 1
                    plant_error = max(plant_error, close(y,bridge.vec(boundary,'px py pz vx vy vz qw qx qy qz')))
                    metric_error = max(metric_error,close(data[0][:4,2].min(),float(boundary['min_gap'])))
                    assert data[0][:4,2].min() <= 0 and summary['stop_reason'] == 'PRECONTACT_MODEL_LIMIT'
                    counts['boundary_trials'] += 1; model_limit = True; break
                plant_error = max(plant_error,close(y,bridge.vec(actual[step],'px py pz vx vy vz qw qx qy qz')))
                m = margins[group][step-1]
                metric_error = max(metric_error,close(path,np.array([float(m['p'+str(i)]) for i in range(39)])),
                    close(terminal,np.array([float(m['t'+str(i)]) for i in range(42)])))
                assert data[0][:4,2].min() > 0
                x = y; counts['actual_steps'] += 1
            times.append(float(task['wall_s']))
            if int(task['called']): solve_times.append(float(task['api_s']))
            if model_limit: break
        counts['generated_commands'] += len(rows)
        pm = np.array([[float(row['p'+str(i)]) for i in range(39)] for row in margins[group]])
        tm = np.array([[float(row['t'+str(i)]) for i in range(42)] for row in margins[group]])
        pv = int(np.sum(pm.min(axis=1)<-1e-8)); tv = int(np.sum(tm.min(axis=1)<-1e-8))
        counts['path_violations'] += pv; counts['terminal_rejecting_samples'] += tv
        close(float(summary['min_path']),pm.min());close(float(summary['min_terminal']),tm.min())
        path, terminal, data = point.nominal(np.r_[x,u,u,point.synthetic_deck(cfg,float(summary['end_time'])),physical])
        rho,b,vel,arms,angle,angular,ep,h,mass,inverse = data; vn = vel[-1,2]
        approach = (math.hypot(vn,physical[32])-vn)/2; separating = (math.hypot(vn,physical[32])+vn)/2
        episodes.append({'group':group,'end_time_s':float(summary['end_time']),'stop_reason':summary['stop_reason'],
            'generated_commands':len(rows),'actual_steps':len(actual)-1,'last_state':int(logs[group][-1]['after']),
            'path_violating_samples':pv,'terminal_rejecting_samples':tv,'min_path':float(pm.min()),'min_terminal':float(tm.min()),
            'terminal_min_at_actual_stop':float(terminal.min()),
            'wait_command_periods':sum(int(row['before']) == 1 for row in logs[group]),
            'recover_command_periods':sum(int(row['before']) == 6 for row in logs[group]),
            'failed_mpc_calls':sum(int(row['called']) and not int(row['success']) for row in logs[group]),
            'state_transitions':[{'time_s':float(row['time']),'before':int(row['before']),'after':int(row['after'])}
                for row in logs[group] if row['before'] != row['after']],
            'actual_final_precontact':{'ep_deck_m':ep.tolist(),'ev_deck_mps':vel[-1].tolist(),'attitude_error_rad':float(angle),
                'relative_angular_speed_radps':float(angular),'foot_gaps_m':rho[:4,2].tolist(),
                'normal_speed_mps':vel[:4,2].tolist(),'tangential_speed_mps':np.linalg.norm(vel[:4,:2],axis=1).tolist(),
                'smooth_impulse_ns':float((1+physical[31])*mass*approach),'smooth_energy_j':float(.5*mass*approach**2),
                'smooth_separation_mps':float(separating+physical[31]*approach)},
            'actual_touchdown':False,'landing_success':None})
        print(group,summary['stop_reason'],summary['end_time'],flush=True)
    assert len(episodes) == 15 and counts['actual_steps'] == sum(e['actual_steps'] for e in episodes)
    audit = list(csv.DictReader((cases/'original_lock_audit.csv').open()))
    oracle = TaskReference(parameters); oracle.point = point; h = .6; first_locked_descent = None
    for k, raw in enumerate(audit):
        assert int(raw['step']) == k
        row = {'before':raw['before'],'after':raw['after'],'window':raw['window'],'locked':raw['locked'],
               'ref':raw['actual_ref'],'descend_phase':raw['original_phase'],'final_phase':-1}
        oracle.update(k*.05,np.array([0.,0.,-h,0.,0.,0.]),point.synthetic_deck(configuration(0),k*.05),
                      row,visual=k != 24,short_loss=k == 24)
        close(oracle.ref,float(raw['original_ref']),1e-9)
        if oracle.relative: h = oracle.ref
        if oracle.locked and int(raw['original_phase']) == 1 and first_locked_descent is None: first_locked_descent = k
    assert len(audit) == 240 and first_locked_descent == 140
    result = {'pass':True,'scope':'frozen primitives, visual handover boundary to precontact; not whole node or fair landing comparison',
        'episodes':episodes,'counts':counts,'max_point_error':point_error,'max_native_float_error':native_error,
        'max_actual_plant_error':plant_error,'max_contact_margin_error':metric_error,
        'source_to_task_to_native_s':bridge.stats(times),'full_api_50ms_misses':sum(t>.05 for t in times),
        'task_with_called_mpc_s':bridge.stats(solve_times),'real_H_s':0,'runtime_qualified':False,
        'original_reset_fresh_gate_preserved':True,'original_native_double_gate_preserved':True,
        'full_fair_task_comparison':False,'goal_achieved':False}
    result['original_reentry_safety_gate'] = {'pass':False,'independent_scalar_reproduction':True,
        'first_locked_descending_step':first_locked_descent,'last_locked_height_reference_m':oracle.ref,
        'reason':'original initialized-WAIT height update does not apply descent_reentry_locked'}
    with args.output.open('x') as f: json.dump(result,f,indent=2); f.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k != 'episodes'}))


if __name__ == '__main__': main()

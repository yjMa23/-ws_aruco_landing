"""Build-only independent proposed-trial audit; never call Source, native C++ or a plant."""
import argparse
import csv
import hashlib
import importlib.util
import json
import io
import math
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
DEFAULT_FIXTURE = HERE/'fixtures/proposed_approach_reference.json'
FIXTURE_SHA256 = 'ebb65289883611a891ed761b386017e2a445dfa2c00deb0af43ff1a3f4f3d5ea'


def tests_directory():
    candidates = [HERE.parent]+[parent/'src/aruco_precision_landing_cpp/test' for parent in HERE.parents]
    for directory in candidates:
        if (directory/'contact_native_offline/test_native_float_reference.py').is_file(): return directory
    raise FileNotFoundError('Repository test neighbours are required for the independent numerical references')


TESTS = tests_directory()


class Rejected(ValueError):
    pass


def need(condition, reason):
    if not condition: raise Rejected(reason)


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec); spec.loader.exec_module(result)
    return result


native = module('prototype_independent_native_float', TESTS/'contact_native_offline/test_native_float_reference.py')
actual = module('prototype_independent_actual_governor', TESTS/'contact_actual_contact_offline/test_actual_contact_reference.py')
roll = module('prototype_independent_rollout', TESTS/'contact_rollout_offline/test_contact_rollout_reference.py')


def sha(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for data in iter(lambda:stream.read(1024**2), b''): value.update(data)
    return value.hexdigest()


def close(got, expected, budget=1e-10):
    got, expected = np.asarray(got, float), np.asarray(expected, float)
    need(got.shape == expected.shape and np.isfinite(got).all() and np.isfinite(expected).all(), 'NONFINITE_OR_SHAPE')
    error = float(np.max(np.abs(got-expected)))
    need(error <= budget, 'VALUE_MISMATCH: '+str((error, budget)))
    return error


def load_fixture(path=DEFAULT_FIXTURE):
    """Pin embedded unit inputs; do not reopen historical provenance paths or rerun Source."""
    path = Path(path).resolve(strict=True)
    need(sha(path) == FIXTURE_SHA256, 'FIXTURE_SHA256')
    fixture = json.loads(path.read_text())
    need(fixture['schema'] == 'observed_static_proposed_approach_reference_v1', 'FIXTURE_SCHEMA')
    provenance = fixture['provenance']
    expected = {
        'original_receipt': '30f725b4ffa2e2ee6f1b611d35acef6d5e0c0298d05b872e56a4ad03ed4601d1',
        'original_source_frames': '66382c83e2e1b1edbad68eb4a445d54323732e80e927256ccf5c328edc00bfd7',
        'original_native_csv': 'a1f60a35344a647f45cb860db007aa0360e08021ca4350b1156bf1df769b0001',
        'original_native_parameters': '3f375867ff228f0f259f189a45794da91c7effcbb5ab0345a9b07069a4fc3815',
        'original_contact_input': 'a41a2c920969096a17f173aa6a494a711f198b3b336b5e4d15447d54ade56578'}
    need(all(provenance[key]['sha256'] == value for key,value in expected.items()), 'FIXTURE_ORIGINAL_PROVENANCE')
    need(provenance['original_case_identity'] == 'afdaae916be401d49e7403168ed87972738e56835d5d13de9aa13eb2d45ada42', 'FIXTURE_ORIGINAL_CASE')
    receipt, frame = fixture['receipt'], fixture['source_frame']
    fingerprint = dict(receipt); recorded = fingerprint.pop('artifact_sha256')
    encoded = json.dumps(fingerprint, sort_keys=True, separators=(',', ':'), allow_nan=False).encode()
    need(hashlib.sha256(encoded).hexdigest() == recorded == provenance['original_receipt_artifact_sha256'], 'SOURCE_ARTIFACT_DIGEST')
    need(all(receipt[key] is True for key in ['verified','validated','deterministic_source_verified']), 'SOURCE_NOT_SEALED_VERIFIED')
    prefix = receipt['actual_harness_prefix']; original_prefix = provenance['source_frame_prefix']
    need(all(prefix[key] == original_prefix[key] for key in ['records','bytes','sha256']), 'FIXTURE_ORIGINAL_PREFIX')
    observations = fixture['observation_prefix']
    need(len(observations) == prefix['records'] == receipt['sequence']+1 and
         [row['tick'] for row in observations] == list(range(len(observations))), 'FIXTURE_OBSERVATION_SEQUENCE')
    need(frame['tick'] == receipt['sequence'] and frame['origin'] == receipt['origin_s'] and frame['ready'] and
         observations[-1] == frame['observation'], 'SOURCE_FRAME_IDENTITY')
    csv_prefix = fixture['native_csv'].encode(); stored = provenance['native_csv_prefix']
    need(len(csv_prefix) == stored['bytes'] and hashlib.sha256(csv_prefix).hexdigest() == stored['sha256'], 'FIXTURE_NATIVE_PREFIX_SHA256')
    need(len(list(csv.DictReader(io.StringIO(fixture['native_csv'])))) == stored['data_rows'] == receipt['sequence']+1, 'FIXTURE_NATIVE_PREFIX_ROWS')
    need(len(fixture['physical']) == 33 and all(math.isfinite(x) for x in fixture['physical']), 'FIXTURE_PHYSICAL_PARAMETERS')
    members = [row for row in receipt['inputs'] if Path(row['path']).name == provenance['original_contact_input']['name']]
    need(len(members) == 1 and members[0]['sha256'] == expected['original_contact_input'], 'FIXTURE_RECEIPT_PHYSICAL_IDENTITY')
    return fixture, dict(status='PINNED_SELF_CONTAINED_NUMERICAL_FIXTURE', fixture_path=str(path),
        fixture_sha256=FIXTURE_SHA256, artifact_sha256=recorded, original_provenance_sha256=expected,
        source_math_rerun=False, original_members_reopened=0, observation_records=len(observations))


def instant_reasons(value):
    """Original enter checks on a new/closed temporary window; no one-second claim."""
    reasons = 0
    positive = lambda x: math.isfinite(x) and x >= 0.
    if not value['visual_fresh']: reasons |= 1
    if not positive(value['visual_age_s']) or value['visual_age_s'] > .2: reasons |= 2
    if not value['estimate_valid']: reasons |= 4
    if not value['prediction_valid']: reasons |= 8
    if not positive(value['horizontal_error_m']) or value['horizontal_error_m'] > .15: reasons |= 16
    if not positive(value['horizontal_relative_speed_mps']) or value['horizontal_relative_speed_mps'] > .15: reasons |= 32
    roll_angle, pitch = value['deck_roll_rad'], value['deck_pitch_rad']
    if not math.isfinite(roll_angle) or not math.isfinite(pitch): reasons |= 64
    elif math.acos(max(-1., min(1., math.cos(roll_angle)*math.cos(pitch)))) > 5.*math.pi/180.: reasons |= 64
    height = value['relative_height_m']
    if not math.isfinite(height) or not .08 <= height <= 6.: reasons |= 128
    if not positive(value['now_s']): reasons |= 256
    return reasons


def reference_trial(before, height, release_compatible=False):
    need(math.isfinite(height) and height >= 0., 'INVALID_REFERENCE_HEIGHT')
    if not before['initialized']:
        result = max(height, .5)
        return dict(height_reference_m=result, vertical_reference_velocity_ned_mps=0., phase=1,
                    reached_test_height=result <= .5)
    previous = before['height_reference_m']; need(math.isfinite(previous), 'INVALID_PREVIOUS_REFERENCE')
    if release_compatible and previous <= .5:
        need(.38 <= previous <= .5, 'INVALID_RELEASE_REFERENCE')
        result = max(.38, previous-.12*.05) if abs(height-previous) <= .5 else previous
        phase = 2 if abs(height-previous) > .5 else 1 if result < previous else 4
    elif previous <= .5:
        result, phase = .5, 4
    elif abs(height-previous) > .5:
        result, phase = previous, 2
    else:
        rate = .5 if previous > 2. else .3 if previous > .8 else .12
        result = max(.5, previous-rate*.05); phase = 4 if result <= .5 else 1
    return dict(height_reference_m=result, vertical_reference_velocity_ned_mps=(previous-result)/.05,
                phase=phase, reached_test_height=result <= .5)


def projected(previous, requested):
    previous, requested = np.asarray(previous, float), np.asarray(requested, float)
    lower, upper = np.array([0.,-1.5,-1.5,-1.5]), np.array([30.,1.5,1.5,1.5])
    delta, radius = np.array([3.,.15,.15,.15]), np.array([.001,.0001,.0001,.0001])
    reserve = 1e-6*np.array([30.,1.5,1.5,1.5])
    need(previous.shape == requested.shape == (4,) and np.isfinite(previous).all() and np.isfinite(requested).all(), 'INVALID_CONTROL')
    need(requested[0] > 0. and np.all(previous >= lower) and np.all(previous <= upper), 'INVALID_PREVIOUS_OR_REQUESTED_CONTROL')
    lo = np.maximum(lower+radius+reserve, previous-delta+2.*radius+reserve)
    hi = np.minimum(upper-radius-reserve, previous+delta-2.*radius-reserve)
    need(np.all(lo <= hi), 'EMPTY_PROJECTED_CONTROL_INTERVAL')
    return np.clip(requested, lo, hi)


def native_request(event, params, native_integral=None):
    cold = event['native_cold_start']
    if cold:
        need(native_integral is None, 'COLD_FIXTURE_CANNOT_OVERRIDE_CALLER_HISTORY')
        integral = np.zeros(3, dtype=np.float32)
    else:
        need(native_integral is not None, 'FULL_CALLER_NATIVE_HISTORY_REQUIRED')
        integral = np.asarray(native_integral, dtype=np.float32).copy()
        need(integral.shape == (3,) and np.isfinite(integral).all(), 'INVALID_CALLER_NATIVE_HISTORY')
    body, sp = event['body'], event['setpoint']
    row = dict(dt=.05, scale=29.43, yaw=sp['yaw'], yawspeed=float('nan') if sp.get('yawspeed') is None else sp['yawspeed'], reset=0)
    for keys, values in [('px py pz',body['position']),('vx vy vz',body['velocity']),
                         ('ax ay az',body['acceleration']),('qw qx qy qz',body['q_wxyz']),
                         ('spx spy spz',sp['position']),('svx svy svz',sp['velocity']),('sax say saz',sp['acceleration'])]:
        for key, value in zip(keys.split(), values): row[key] = float('nan') if value is None else value
    output = native.controller(row, integral, params)
    expected = np.r_[output[5], output[4]]
    error = close(event['requested'], expected, 5e-5)
    if 'native_output' in event:
        stored = event['native_output']
        for key, value in zip(['local_v','local_acceleration','local_thrust','attitude_q','rate','thrust'], output[:6]):
            got = np.asarray(stored[key], float)
            if key == 'attitude_q' and np.dot(got, value) < 0: got = -got
            error = max(error, close(got, value, 5e-5))
    return integral, error


def replay_native_prefix(prefix, params, fixture, fixture_path=DEFAULT_FIXTURE):
    """Replay the embedded adopted prefix in order; no archive file is opened."""
    fixture_path = Path(fixture_path).resolve(strict=True)
    need(Path(prefix['fixture_path']).is_absolute() and Path(prefix['fixture_path']).absolute() == fixture_path and
         prefix['field'] == 'native_csv', 'NATIVE_PREFIX_FIXTURE_IDENTITY')
    count = prefix['rows']; expected = fixture['source_frame']['tick']
    need(type(count) is int and count == expected and prefix['next_row'] == count, 'NATIVE_PREFIX_COUNT_OR_NEXT_ROW')
    raw = fixture['native_csv'].encode(); stored = fixture['provenance']['native_csv_prefix']
    need(len(raw) == stored['bytes'] and hashlib.sha256(raw).hexdigest() == stored['sha256'], 'FIXTURE_NATIVE_PREFIX_SHA256')
    rows = list(csv.DictReader(io.StringIO(fixture['native_csv'])))
    need(count < len(rows), 'NATIVE_PREFIX_SHORT')
    integral = np.zeros(3, dtype=np.float32); maximum = 0.
    for index, row in enumerate(rows[:count]):
        need(int(row['step']) == index and 0 < float(row['dt']) <= .05, 'NATIVE_PREFIX_ORDER_OR_DT')
        output = native.controller(row, integral, params)
        expected = [native.vec(row,key) for key in ['ovx ovy ovz','oax oay oaz','tx ty tz','dqw dqx dqy dqz','wx wy wz']]
        expected += [float(row['T']), float(row['body_tz'])]
        for component, (got, saved) in enumerate(zip(output, expected)):
            got, saved = np.asarray(got,float), np.asarray(saved,float)
            if component == 3 and np.dot(got,saved) < 0: saved = -saved
            need(got.shape == saved.shape and np.array_equal(np.isnan(got),np.isnan(saved)), 'NATIVE_PREFIX_OUTPUT_MASK')
            finite = np.isfinite(got)
            if np.any(finite): maximum = max(maximum, close(got[finite],saved[finite],5e-5))
    return integral, dict(status='REAL_ADOPTED_NATIVE_PREFIX_REPLAYED', rows=count, next_row=count,
        native_csv_sha256=fixture['provenance']['native_csv_prefix']['sha256'], maximum_float_error=maximum,
        integral_after=integral.tolist(), reset_each_trial=False)


def audit_trial(event, receipt, native_parameters, native_integral=None, source_frame=None, physical=None):
    """Audit one eligible trial; the full caller must separately chain every actual adoption."""
    need(event['schema'] == 'observed_static_proposed_approach_trial_v1', 'WRONG_PROPOSED_SCHEMA')
    identity = event['source_identity']
    for key in ['epoch','sequence','origin_s','observation_time_s','artifact_sha256','proof_prefix_sha256']:
        need(identity[key] == receipt[key], 'CURRENT_SOURCE_IDENTITY: '+key)
    now = event['now']; need(now == receipt['origin_s'] == receipt['observation_time_s'], 'SOURCE_NOT_CURRENT')
    need(receipt['trusted_horizon_s'] >= .05 and now+.05 <= receipt['origin_s']+receipt['trusted_horizon_s'], 'SOURCE_HOLD_HORIZON')
    need(len(receipt['forecast']) == 201 and all(receipt['forecast'][j]['tau'] == j/200. for j in range(11)), 'ORIGINAL_SOURCE_DENSE_GRID')
    instant = event['instant']; reasons = instant_reasons(instant['input'])
    need(instant['reject_reasons'] == reasons and instant['satisfied'] == (reasons == 0) and reasons == 0, 'INSTANT_ENTER_PERMISSION')
    close(instant['input']['now_s'], now, 0.)
    source_height = receipt['forecast'][0]['p'][2]-event['body']['position'][2]
    need(math.isfinite(source_height) and .08 <= source_height <= 6., 'SOURCE_HEIGHT_GATE')
    close(instant['source_height_m'], source_height, 0.)
    policy=event.get('reference_policy')
    need(policy in (None,'observed_release_compatible_approach_v1'),'UNKNOWN_REFERENCE_POLICY')
    release=policy=='observed_release_compatible_approach_v1'
    if release and event['reference_before']['initialized'] and event['reference_before']['height_reference_m']<=.5:
        need(receipt['trusted_horizon_s']==1.,'RELEASE_REFERENCE_SOURCE_HORIZON')
    trial = reference_trial(event['reference_before'], source_height,release)
    for key in ['height_reference_m','vertical_reference_velocity_ned_mps']: close(event['reference_trial'][key], trial[key], 1e-12)
    need(event['reference_trial']['phase'] == trial['phase'] and event['reference_trial']['reached_test_height'] == trial['reached_test_height'], 'REFERENCE_PHASE_OR_ENTRY')
    close(event['setpoint']['position'][2], float(np.float32(receipt['forecast'][0]['p'][2]-trial['height_reference_m'])), 0.)
    close(event['setpoint']['velocity'][2], float(np.float32(np.clip(receipt['forecast'][0]['v'][2]+trial['vertical_reference_velocity_ned_mps'], -.6, .6))), 0.)
    after_integral, native_error = native_request(event, native_parameters, native_integral)
    close(event['projected'], projected(event['previous'], event['requested']), 0.)
    final = actual.governed(event['previous'], event['projected'], .05)
    close(event['governed'], final, 0.)
    row = np.asarray(event['input90'], float)
    need(row.shape == (90,) and np.isfinite(row).all(), 'INVALID_PATH_INPUT90')
    close(row[10:14], final, 0.); close(row[14:18], event['previous'], 0.)
    close(row[70:74], [.0001]*4, 0.); close(row[78:81], [.001,.001,.0001], 0.)
    close(row[82:86], [5.,20.,3.,4.], 0.)
    caps = [receipt['deck_motion'][key] for key in ['speed_mps','acceleration_mps2','angular_speed_radps','angular_acceleration_radps2']]
    close(row[86:90], caps, 0.)
    need(physical is not None, 'FIXTURE_PHYSICAL_PARAMETERS_REQUIRED')
    close(row[37:70], physical, 0.)
    if source_frame is not None:
        close(row[:10], source_frame['plant_state'], 0.); close(event['previous'], source_frame['actual_previous'], 0.)
    rotation = roll.point.rotate(row[6:10]); arm = -row[45:48]
    body_position = row[:3]+rotation@arm
    body_velocity = row[3:6]+rotation@np.cross(row[14+1:18], arm)
    body_acceleration = np.array([0.,0.,row[38]])-row[14]/row[37]*rotation[:,2]+rotation@np.cross(row[15:18],np.cross(row[15:18],arm))
    close(event['body']['position'], body_position, 1e-10); close(event['body']['velocity'], body_velocity, 1e-10)
    close(event['body']['acceleration'], body_acceleration, 1e-10); close(event['body']['q_wxyz'], row[6:10], 0.)
    nodes = [np.r_[v['p'],v['v'],v['q_wxyz'],roll.point.rotate(v['q_wxyz']).T@v['omega_ned'],np.zeros(6)] for v in receipt['forecast']]
    mapping = roll.basis.case(row, nodes=nodes, index=0, origin=now, tau=[v['tau'] for v in receipt['forecast']])
    mapping['motion'] = caps
    for target, value in zip(mapping['points'], receipt['forecast']): target[20:24] = value['balls']
    initial = roll.basis.expected(dict(mapping,use=[0,now,now,now,now,0.,0.],row=row))
    close(initial, row, 1e-10)
    request = dict(packet=mapping, initial=roll.coverage.use(0,now,now,row),
        holds=[[now+.05,*final,.001,.0001]], points=[(now+j/200.,j) for j in range(11)], terminal_begin=now+.05)
    coverage = event['coverage']; need(coverage['valid'] and coverage['payload'] is not None, 'INCOMPLETE_PROPOSED_COVERAGE')
    path, terminal, cells = coverage['payload']
    need(len(path) == 39 and len(terminal) == 42 and len(cells) == 10 and all(len(cell) == 61 for cell in cells), 'ALL_TEN_CELLS_REQUIRED')
    flat = np.r_[0,1,coverage['path_feasible'],coverage['terminal_feasible'],0,0,10,path,terminal,np.asarray(cells).ravel()]
    plan, blocks = roll.compare(request, flat, event['case'])
    need(coverage['path_feasible'] and roll.coverage.resolution(np.asarray(path)), 'ORIGINAL_PATH39_REJECTED')
    for cell in blocks: need(roll.coverage.resolution(cell[:39]), 'ONE_OF_TEN_CELLS_REJECTED')
    need(event['admitted'], 'QUALIFIED_TRIAL_MUST_BE_ADMITTED')
    before, after = event['reference_before'], event['reference_after']
    if event['committed']:
        need(event['adoption']['accepted'], 'REFERENCE_COMMITTED_WITHOUT_ADOPTION')
        need(event['adoption']['sequence'] == event['adoption']['before_sequence']+1 and
             event['adoption']['actual_time'] == now, 'COMMIT_SEQUENCE_OR_ACTUAL_TIME')
        close(event['adoption']['control'], final, 0.)
        need(after['initialized'], 'COMMITTED_REFERENCE_NOT_INITIALIZED')
        close(after['height_reference_m'], trial['height_reference_m'], 0.)
    else:
        need(after == before, 'REJECTED_TRIAL_REFERENCE_CHANGED')
    return dict(pass_=True, scope='ONE_LOCAL_TRIAL_NOT_FULL_MISSION', native_cold_start=event['native_cold_start'],
        state_chain_audited=False, source_math_rerun=False, source_origin_s=now,
        cells=10, path_constraints=39, terminal_constraints=42, terminal_feasible_diagnostic=coverage['terminal_feasible'],
        native_float_error=native_error, trial_native_integral_after=after_integral.tolist(),
        minimum_path_margin=float(min(path)), reference_trial=trial, committed=event['committed'])


def audit_fixture_trial(event, fixture, fixture_path=DEFAULT_FIXTURE):
    fixture_path = Path(fixture_path).resolve(strict=True)
    need(event['source_receipt_path'] == str(fixture_path)+'#receipt', 'SOURCE_RECEIPT_FIXTURE_IDENTITY')
    parameters = fixture['native_parameters']['parameters']; integral = None; prefix_report = None
    if not event['native_cold_start']:
        integral, prefix_report = replay_native_prefix(event['native_prefix'], parameters, fixture, fixture_path)
    result = audit_trial(event, fixture['receipt'], parameters, native_integral=integral,
                         source_frame=fixture['source_frame'], physical=fixture['physical'])
    if prefix_report is not None: result['native_prefix_audit'] = prefix_report
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trials', required=True, type=Path)
    parser.add_argument('--fixture', type=Path, default=DEFAULT_FIXTURE)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args(); need(not args.output.exists(), 'REFUSE_OVERWRITE')
    fixture, identity = load_fixture(args.fixture)
    rows = [json.loads(line) for line in args.trials.read_text().splitlines()]; need(rows, 'NO_NATIVE_TRIALS')
    reports = [audit_fixture_trial(row, fixture, args.fixture) for row in rows]
    report = dict(status='PASS_PORTABLE_PROPOSED_UNIT_MATH_ONLY', trials=reports, source_identity=identity,
        input_sha256=sha(args.trials), auditor_sha256=sha(__file__), source_calls=0, optimizer_calls=0, plant_steps=0,
        full_offline_functional_pass=False, strict_qualification=False)
    with args.output.open('x') as stream: json.dump(report,stream,indent=2,allow_nan=False);stream.write('\n')
    print(json.dumps(dict(status=report['status'], trials=len(reports), output=str(args.output))))


if __name__ == '__main__': main()

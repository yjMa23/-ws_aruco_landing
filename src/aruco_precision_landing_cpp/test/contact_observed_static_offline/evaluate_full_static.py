"""本次observed STATIC完整独立评价；来源、控制、物理和连续数学必须全部实算。

原始case直接用真实同时存在的原始文件建立持久有序身份；不伪造common_scene
或旧restore凭据。旧reader及旧固定false证书保持不变。
"""
import argparse
import collections
import copy
import csv
from fractions import Fraction as F
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np

import continuous_trajectory_reference as continuous
import validated_defect_reference as defect
import evaluate_static as prefix
import verify_full_dwell as dwell
import proof_io
import proposed_approach_audit
import early_handover_audit
import source_usage_audit

HERE = Path(__file__).resolve().parent
TESTS = HERE.parent
ROOT = HERE.parents[3]
NAME = 'method_3_scene_0'
Rejected = continuous.Rejected
need = continuous.need
ref = continuous.original


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    value = importlib.util.module_from_spec(spec); spec.loader.exec_module(value)
    return value


actual = load('observed_full_original_actual_math', TESTS/'contact_actual_contact_offline/test_actual_contact_reference.py')
physical_window = load('observed_full_original_physical_window', TESTS/'contact_physical_contact_offline/test_physical_contract_reference.py')


def read(path):
    def invalid(value): raise Rejected('NONFINITE_JSON_'+value)
    def finite(value):
        if isinstance(value, float): need(math.isfinite(value), 'NONFINITE_JSON_NUMBER')
        elif isinstance(value, dict):
            for item in value.values(): finite(item)
        elif isinstance(value, list):
            for item in value: finite(item)
    try:
        value = proof_io.read_json(path, parse_constant=invalid)
        finite(value); return value
    except (OSError, json.JSONDecodeError) as error: raise Rejected('MISSING_OR_INVALID_JSON: '+str(path)) from error


def records(path):
    with Path(path).open() as stream:
        for line in stream:
            need(line.endswith('\n'), 'TRUNCATED_JSONL_MEMBER: '+str(path))
            try: yield json.loads(line, parse_constant=lambda v: (_ for _ in ()).throw(Rejected('NONFINITE_JSON_'+v)))
            except json.JSONDecodeError as error: raise Rejected('INVALID_JSONL_MEMBER: '+str(path)) from error


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1048576), b''): digest.update(block)
    return digest.hexdigest()


def close(a, b, budget=2e-9): return prefix.close(a, b, budget)


def request_result_pairs(case):
    case = Path(case)
    requests = sorted(case.glob(NAME+'_tick_*_request.json'))
    results = set(case.glob(NAME+'_tick_*_result.json'))
    pairs, outer = [], []
    for request in requests:
        result = request.with_name(request.name.replace('_request.json', '_result.json'))
        if '_outer_request.json' in request.name:
            need(not result.exists(), 'OUTER_REQUEST_HAS_UNDECLARED_SOLVE_RESULT')
            outer.append(request); continue
        need(result in results, 'MISSING_NMPC_REQUEST_RESULT_PAIR: '+request.name)
        pairs.append((request, result)); results.remove(result)
    need(not results, 'ORPHAN_NMPC_RESULT_WITHOUT_REQUEST')
    return pairs, outer


def case_identity(case, required=True):
    case = Path(case).resolve()
    base = ['command.json', 'runner_result.json', 'actual.log', 'actual.gtest.xml', 'native_parameters.json',
            'source_frames.jsonl', 'source_timing.jsonl', 'proof_results.jsonl'] + [NAME+s for s in (
            '_contact_input.json', '_contact_summary.json', '_contact_steps.jsonl', '_events.jsonl',
            '_summary.json', '_contact_cycle_timing.csv', '_dwell_points.csv', '_native.csv', '_steps.jsonl')]
    if required:
        need(all((case/name).is_file() for name in base), 'INCOMPLETE_SIMULTANEOUS_RAW_CASE_MEMBERS')
        need((case/'process_result.json').is_file() or (case/'run_summary.json').is_file(), 'MISSING_ORIGINAL_PROCESS_RESULT')
        command = read(case/'command.json')
        need(Path(command['cwd']).resolve() == case, 'RESTORED_CASE_REQUIRES_REAL_MEMBER_RESTORE_IDENTITY')
    paths = {case/name for name in base if (case/name).is_file()}
    if (case/'process_result.json').is_file(): paths.add(case/'process_result.json')
    paths.update(case.glob(NAME+'_tick_*'))
    paths.update(path for path in (case/'source').rglob('*') if path.is_file())
    rows = []
    for path in sorted(paths):
        continuous.check_deadline()
        need(path.is_file() and not path.is_symlink() and case in path.resolve().parents, 'NONLOCAL_OR_NONREGULAR_CASE_MEMBER')
        rows.append(dict(name=path.relative_to(case).as_posix(), bytes=path.stat().st_size, sha256=sha(path)))
    need(rows, 'EMPTY_RAW_CASE_IDENTITY')
    return dict(schema='observed_static_raw_case_identity_v1', case_identity=continuous.digest(rows),
                provenance='ORIGINAL_SIMULTANEOUS_RAW_CASE_FILES', members=rows, bytes=sum(v['bytes'] for v in rows))


def persist_identity(case, identity):
    path = Path(case)/'acceptance_case_identity.json'
    if path.exists(): need(read(path) == identity, 'ORIGINAL_RAW_CASE_CHANGED_AFTER_ACCEPTANCE_IDENTITY')
    else:
        with path.open('x') as stream:
            json.dump(identity, stream, indent=2, allow_nan=False); stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
        fd = os.open(path.parent, os.O_RDONLY)
        try: os.fsync(fd)
        finally: os.close(fd)
    return path


def require_same_identity(identity, *reports):
    need(all(report.get('case_identity') == identity for report in reports), 'CROSS_CASE_ACCEPTANCE_REPORT')


def combine(identity, stages):
    required = ['source', 'nmpc', 'capture', 'physical', 'continuous', 'upstream', 'proposed_approach', 'source_usage']
    passed = all(name in stages and stages[name].get('status') == 'PASS' and
                 stages[name].get('case_identity') == identity for name in required) and not any(
                     value.get('status') == 'FAIL' for value in stages.values())
    return dict(schema='observed_static_full_functional_acceptance_v1', case_identity=identity,
                stages=stages, offline_static_functional_pass=passed,
                capture_pass=stages.get('capture', {}).get('status') == 'PASS',
                first_contact_window_pass=stages.get('physical', {}).get('first_contact_window_pass', False),
                continuous_dwell_pass=stages.get('continuous', {}).get('continuous_dwell_pass', False),
                strict_timing_run_complete=False, static_realtime_gate_pass=None,
                source_gate_pass=False, qualified_adoption=False, full_offline_goal_pass=False,
                phase_goal_complete=False, landing_success=None,
                scope='SAME_CASE_FIXED_ACTUAL_COMMAND_MODEL_FUNCTIONAL_ACCEPTANCE_ONLY')


def bind_feedback(event, receipt, first=False, capture=None, source_use=None):
    need(event['confirmed'] and receipt['sequence']+1 == event['source_sequence'] and
         receipt['origin_s'] == event['source_origin'], 'POSTCAPTURE_SOURCE_IDENTITY_MISMATCH')
    point = event['source_point']
    need(type(point) is int and 0 <= point < len(receipt['forecast']), 'INVALID_POSTCAPTURE_SOURCE_POINT')
    if source_use is not None:
        need(source_use['phase'] == 'POSTCAPTURE' and source_use['initial_dense_index'] == point and
             source_use['packet_sequence'] == event['source_sequence'] and source_use['time'] == event['time'],
             'POSTCAPTURE_ACTUAL_SOURCE_USE_MISMATCH')
    forecast = receipt['forecast'][point]
    need(forecast['tau'] == point/200. and 0 <= forecast['tau'] <= receipt['trusted_horizon_s'], 'POSTCAPTURE_COVERAGE_OR_HORIZON')
    stamp = receipt['origin_s']+forecast['tau']
    close(stamp, event['source_time'], 1e-10); close(stamp, event['time'], 1e-10)
    if source_use is not None:
        need(event['source_time'] == stamp and source_usage_audit.time_covered(
            receipt['origin_s'],forecast['tau'],event['time'],receipt['trusted_horizon_s']),
            'POSTCAPTURE_ORIGINAL_CLOCK_COVERAGE')
    for key, target in [('deck_p', 'p'), ('deck_v', 'v'), ('deck_q', 'q_wxyz')]: close(event[key], forecast[target], 0.)
    rotation = ref.rotation(np.asarray(forecast['q_wxyz']))
    close(event['deck_omega'], rotation.T@forecast['omega_ned'], 2e-12)
    if first:
        if source_use is None:
            need(point == 4 and receipt['origin_s'] == capture, 'FIRST_ACK_MUST_USE_ORIGINAL_POINT_FOUR_SUFFIX')
        close(event['time']-capture, .020, 1e-10)
    return dict(original_origin=receipt['origin_s'], original_observed=receipt['observation_time_s'],
                point=point, source_sequence=event['source_sequence'], deck_v=forecast['v'],
                source_artifact_sha256=receipt['artifact_sha256'])


def verify_sources(case, data, frames):
    """全部原始帧逐条数学重建；receipt布尔值从不代替P/集合/连续cell检查。"""
    source_math = load('observed_full_actual_source_math', HERE/'verify_source.py')
    original_records = source_math.records
    def bounded_records(path):
        for record in original_records(path): continuous.check_deadline(); yield record
    source_math.records = bounded_records
    verifier = source_math.SourceVerifier(data['epoch']); publications = {}; frame_reports = []
    digest = hashlib.sha256(); total_bytes = 0
    with (Path(case)/'source_frames.jsonl').open('rb') as stream:
        raw_lines = stream.readlines()
    need(len(raw_lines) == len(frames), 'SOURCE_FRAME_COUNT_MISMATCH')
    keys = ['epoch', 'sequence', 'origin_s', 'observation_time_s', 'axis_generation', 'world_mean_pva',
            'cells', 'forecast', 'trusted_horizon_s', 'coverage_interval_s', 'deck_motion',
            'proof_prefix_sha256', 'counts']
    for index, (frame, line) in enumerate(zip(frames, raw_lines)):
        continuous.check_deadline()
        digest.update(line); total_bytes += len(line)
        need(frame['tick'] == index and frame['origin'] == data['time_origin']+.05*index, 'ALL_SOURCE_PREFIX_FRAMES_REQUIRED')
        directory = Path(case)/'source'/('frame_'+str(index))
        verified = verifier.verify_frame(directory, frame)
        if verified is None:
            need(not frame['ready'] and not frame['failed'], 'UNPUBLISHED_SOURCE_CANNOT_REUSE_OLD_FORECAST')
            frame_reports.append(dict(tick=index, publication=False)); continue
        need(frame['ready'] and not frame['failed'], 'SOURCE_FRAME_PUBLICATION_BINDING')
        receipt_path = Path(case)/frame['proof_receipt_path']
        need(receipt_path.resolve().parent == directory.resolve(), 'SOURCE_RECEIPT_NOT_IN_THIS_FRAME')
        saved = read(receipt_path)
        need(all(saved.get(key) == verified.get(key) for key in keys), 'SOURCE_RECEIPT_MATHEMATICS_MISMATCH')
        fingerprint = dict(saved); recorded = fingerprint.pop('artifact_sha256')
        need(continuous.digest(fingerprint) == recorded, 'SOURCE_RECEIPT_ARTIFACT_IDENTITY_MISMATCH')
        prefix_identity = saved['actual_harness_prefix']
        need(prefix_identity['bytes'] == total_bytes and prefix_identity['records'] == index+1 and
             prefix_identity['sha256'] == digest.hexdigest(), 'SOURCE_RECEIPT_NOT_BOUND_TO_ACTUAL_FULL_PREFIX')
        publications[index+1] = saved
        frame_reports.append(dict(tick=index, publication=True, receipt_sha256=sha(receipt_path),
                                  proof_prefix_sha256=saved['proof_prefix_sha256']))
    return publications, dict(status='PASS', frames=len(frames), publications=len(publications),
        counts=dict(verifier.counts), frame_evidence=frame_reports,
        verifier_sha256=sha(HERE/'verify_source.py'))


def at_state(states, stamp):
    entry = states.get(round(stamp, 9))
    need(entry is not None and abs(entry[0]-stamp) <= 1e-10, 'REQUEST_OR_SENSOR_STATE_NOT_IN_ACTUAL_PHYSICAL_CHAIN')
    return entry[1]


def actual_command_stages(data, events):
    stages, adopted = prefix.command_stages(events, data['initial_control'], data['initial_previous'],
                                            data['initial_adoption'], data['initial_cache_time'])
    producer = None
    for event in events:
        continuous.check_deadline()
        if event['kind'] == 'ADOPT': producer = event['producer']
        elif event['kind'] == 'ACTUAL_HOLD_BEGIN':
            need(producer is not None, 'ACTUAL_HOLD_WITHOUT_DECLARED_ADOPTION_PRODUCER')
            stages[event['stage']]['producer'] = producer
    return stages, adopted


def require_hold_identity(row, hold):
    for key in ['adoption', 'cache_time', 'producer']:
        need(row[key] == hold[key], 'ACTUAL_HOLD_CACHE_OR_PRODUCER_IDENTITY')


def replay_physics(case, data, summary, stages, measurements=None):
    """原独立13D全部公式/积分/冲量/守恒/quiet重放；兼容完整及未捕获前缀。"""
    measurements = dict(measurements or {})
    p, c = np.asarray(data['physical']), np.asarray(data['contact'])
    motion, origin = data['motion'], data['time_origin']
    x = np.asarray(data['initial'], float); initial = x.copy()
    maxima = dict(state=0., force=0., algebra=0., integral=0., event=0., energy=0., linear=0., angular=0., local_ratio=0.)
    cumulative = np.zeros(13); jump = np.zeros(3); work = 0.; first = -1.; contacted = False
    dwell_s = 0.; settled = -1.; rebound = False; count = post_count = path_negative = terminal_negative = 0
    minimum_gap = math.inf; stamp = origin; states = {round(origin, 9):(origin, x.copy())}
    points = [(0., False)]; controls = {}
    initial_energy = ref.evaluate(x, np.asarray(data['initial_control']), np.asarray(data['initial_previous']),
        p, c, motion, 0., False, False)['energy']
    def checkpoint(t, state):
        points.append((t, ref.quiet_sample(ref.evaluate(state, u, old, p, c, motion, t, True), True, p)))
    for row in records(Path(case)/(NAME+'_contact_steps.jsonl')):
        continuous.check_deadline()
        need(row['ok'] and not row['failure'], 'ORIGINAL_PHYSICAL_STEP_FAILED')
        close(row['a'], stamp, 1e-10); dt = row['b']-row['a']; need(0 < dt <= .001+1e-12, 'ORIGINAL_MACRO_STEP_CHANGED')
        hold = stages[row['hold_stage']]
        need(hold['a']-1e-10 <= row['a'] < row['b'] <= hold['b']+1e-10, 'ACTUAL_HOLD_STEP_COVERAGE')
        require_hold_identity(row, hold)
        u, old = np.asarray(row['u']), np.asarray(row['old'])
        close(u, hold['u'], 0.); close(old, hold['old'], 0.)
        need(row['cache_time'] <= row['a'] and row['pre_contacted'] == contacted, 'PHYSICAL_CONTACT_HISTORY_CHANGED')
        maxima['state'] = max(maxima['state'], close(row['before_rate_adoption'], x))
        if row['a'] in measurements: close(measurements.pop(row['a']), x)
        impulse = np.zeros(3); added_work = 0.
        if not contacted:
            impulse = ref.rotation(x[6:10])@ref.inertia(p)@(u[1:]-x[10:])
            added_work = .5*(u[1:]@ref.inertia(p)@u[1:]-x[10:]@ref.inertia(p)@x[10:]); x[10:] = u[1:]
        close(impulse, row['ideal_jump_impulse'], 1e-10); close(added_work, row['ideal_jump_work'], 1e-10)
        jump += impulse; work += added_work; close(x, row['x'])
        before_points = len(points); t = row['a']-origin
        if row['first']:
            need(not contacted, 'MULTIPLE_FIRST_CONTACT_EVENTS')
            tau, event = ref.first_event(x, u, old, p, c, motion, t, dt)
            need(tau is not None, 'RECORDED_FIRST_CONTACT_NOT_REPRODUCED')
            maxima['event'] = max(maxima['event'], close(t+tau, row['event_time'], 1e-10))
            close(event, row['event_x']); close(tau, row['pre_dt'], 1e-10)
            evaluation = ref.evaluate(event, u, old, p, c, motion, t+tau, True)
            foot = int(np.argmin(evaluation['rho'][:, 2]))
            need(foot == row['event_foot'] and abs(evaluation['rho'][foot, 2]) < 1e-10 and evaluation['vrel'][foot, 2] < 0,
                 'FIRST_CONTACT_GEOMETRY_OR_CLOSING_FAILED')
            before = ref.pre_integral(x, event, u, old, p, c, motion, t, tau)
            y, after, elapsed = ref.recorded_post(event, u, old, p, c, motion, t+tau, row['post_dt'], maxima, checkpoint)
            close(elapsed, dt-tau, 1e-10); integral = before+after; first = origin+t+tau; contacted = True
        elif contacted:
            y, integral, elapsed = ref.recorded_post(x, u, old, p, c, motion, t, row['post_dt'], maxima, checkpoint)
            close(elapsed, dt, 1e-12)
        else:
            need(not row['post_dt'], 'POSTCONTACT_SUBSTEPS_BEFORE_CONTACT')
            y = ref.free_step(x, u, p, dt); integral = ref.pre_integral(x, y, u, old, p, c, motion, t, dt)
            close(row['pre_dt'], dt, 1e-12)
            for fraction in [.25, .5, .75, 1.]:
                sample = ref.free_step(x, u, p, dt*fraction)
                need(ref.evaluate(sample, u, old, p, c, motion, t+dt*fraction, False, False)['rho'][:, 2].min() > 0,
                     'NUMERICAL_PREFIX_MISSED_CONTACT')
        need(bool(row['next_contacted']) == contacted, 'NEXT_CONTACT_HISTORY_CHANGED')
        maxima['state'] = max(maxima['state'], close(y, row['next']))
        maxima['integral'] = max(maxima['integral'], close(integral, row['integral'], 2e-8)); cumulative += integral
        evaluation = ref.evaluate(y, u, old, p, c, motion, row['b']-origin, contacted)
        for key, value in evaluation.items():
            error = close(value, row['eval'][key], 2e-6)
            group = 'force' if key in ['forces', 'fn'] else 'algebra'; maxima[group] = max(maxima[group], error)
        need(evaluation['fn'].min() >= 0 and evaluation['power'][12] >= -1e-10, 'CONTACT_FORCE_OR_DISSIPATION_SIGN')
        for foot in range(4):
            normal = ref.deck(motion, row['b']-origin)[2][:, 2]
            tangent = evaluation['forces'][foot]-normal*evaluation['fn'][foot]
            need(np.linalg.norm(tangent) <= c[2]*evaluation['fn'][foot]+1e-12, 'COULOMB_CONE_VIOLATION')
            need(tangent@(ref.deck(motion, row['b']-origin)[2]@np.r_[evaluation['vrel'][foot, :2], 0.]) <= 1e-12,
                 'FRICTION_ADDS_ENERGY')
        maxima['energy'] = max(maxima['energy'], abs(evaluation['energy']-initial_energy-cumulative[10]-cumulative[11]+cumulative[12]-work))
        maxima['linear'] = max(maxima['linear'], float(np.max(np.abs(p[0]*(y[3:6]-initial[3:6])-cumulative[4:7]))))
        maxima['angular'] = max(maxima['angular'], float(np.max(np.abs(ref.rotation(y[6:10])@ref.inertia(p)@y[10:]-
            ref.rotation(initial[6:10])@ref.inertia(p)@initial[10:]-cumulative[7:10]-jump))))
        quiet = ref.quiet_sample(evaluation, contacted, p); need(quiet is not None, 'INVALID_QUIET_METRIC')
        if len(points) == before_points: points.append((row['b']-origin, quiet))
        need(0 <= row['pre_dt'] <= dt and (not row['first'] or row['next_contacted']), 'INVALID_EVENT_STEP_SPLIT')
        need(row['first'] or row['pre_dt'] == (0. if contacted else dt), 'INVALID_ORIGINAL_CONTACT_DURATION')
        dwell_s = dwell_s+dt-row['pre_dt'] if quiet else 0.
        if settled < 0 and dwell_s >= .10-1e-12: settled = row['b']
        rebound |= contacted and evaluation['fn'].sum() == 0 and evaluation['rho'][:, 2].min() > 1e-7 and evaluation['vrel'][:, 2].max() > 0
        post_count += int(contacted); minimum_gap = min(minimum_gap, float(evaluation['rho'][:, 2].min()))
        path_negative += int(evaluation['path'].min() < 0); terminal_negative += int(evaluation['terminal'].min() < 0)
        controls[round(row['a'], 9)] = u.copy(); x = y; stamp = row['b']; count += 1
        states[round(stamp, 9)] = (stamp, x.copy())
    need(not measurements, 'POSTCAPTURE_MEASUREMENT_NOT_IN_ACTUAL_CHAIN')
    close(x, summary['final']); close(cumulative, summary['integral'], 2e-8)
    close(jump, summary['ideal_jump_impulse'], 1e-10); close(work, summary['ideal_jump_work'], 1e-10)
    need(count == summary['actual_steps'] and abs(first-summary['first_contact']) <= 1e-10 and
         bool(summary['rebound']) == bool(rebound) and bool(summary['settled']) == (settled >= 0) and
         abs(settled-summary['settled_at']) <= 1e-10, 'ORIGINAL_PHYSICAL_SUMMARY_MISMATCH')
    need(maxima['energy'] <= .001 and maxima['linear'] <= 2e-9 and maxima['angular'] <= 2e-5 and maxima['local_ratio'] <= 1.,
         'ORIGINAL_PHYSICAL_NUMERICAL_BUDGET_EXCEEDED')
    exclusion = ref.verify_dwell_points(Path(case)/(NAME+'_dwell_points.csv'), points, 0., summary['end_time']-origin, summary)
    sampled = physical_window.sampled_window_accepted(summary['capture_Tc'], first, settled, summary['end_time'])
    return dict(status='PASS', mathematical_replay_pass=True, actual_steps=count, postcontact_steps=post_count,
                first_contact=first, settled_at=settled, rebound=bool(rebound), sampled_physical_contract_accepted=sampled,
                minimum_foot_gap_m=minimum_gap, raw_path_negative_steps=path_negative,
                raw_terminal_negative_steps=terminal_negative, maxima=maxima, continuous_dwell_exclusion=exclusion,
                historical_first_equals_capture=bool(first == summary['capture_Tc'])), states, controls


_canonical_math = None


def canonical_math():
    """复用项目已安装且冻结的3.6.7表达式运行时；只构造求值函数，不实例化solver。"""
    global _canonical_math
    if _canonical_math is None:
        dependency = ROOT/'build/terminal_nmpc_readiness_20260918'
        paths = [dependency/'venv/lib/python3.10/site-packages',
                 dependency/'deps/acados/interfaces/acados_template', ROOT/'scripts']
        need(all(path.is_dir() for path in paths), 'PINNED_ORIGINAL_SYMBOLIC_RUNTIME_UNAVAILABLE')
        old_path = sys.path.copy()
        try:
            for path in reversed(paths): sys.path.insert(0, str(path))
            import casadi
            need(casadi.__version__ == '3.6.7', 'ORIGINAL_CASADI_VERSION_CHANGED')
            expression = load('observed_full_original_landing_contract', TESTS/'terminal_nmpc_offline/test_landing_contract.py')
            configuration = ROOT/'src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json'
            ocp = expression.landing.build_ocp(read(configuration), HERE)
            _canonical_math = expression.CanonicalStationarity(ocp)
        finally: sys.path[:] = old_path
    return _canonical_math


def audit_solver_mathematics(request, result):
    """用原canonical表达式重建原全部39/42、动力学和KKT；不信自报kkt_max。"""
    n = request['active_steps']; need(1 <= n <= 20, 'INVALID_ORIGINAL_NMPC_HORIZON')
    canonical = canonical_math(); maximum = 0.; summaries = []
    for attempt in result['attempts']:
        continuous.check_deadline()
        initial = attempt['initial']
        close(initial['z'][0][:10], request['x0']); close(initial['z'][0][10:], request['previous_control'], 0.)
        if attempt['raw'] != 0:
            summaries.append(dict(raw=attempt['raw'], original_failure_preserved=True,
                                  sqp_iterations=attempt['sqp_iterations'], residuals=attempt['residuals']))
            continue
        captured = attempt['final_iterate']
        z, u = np.asarray(captured['z'], float), np.asarray(captured['u'], float)
        pis = np.asarray(captured['pi'], float); lams = [np.asarray(row, float) for row in captured['lam']]
        parameters = np.asarray(captured['submitted_runtime_parameters'], float)
        need(z.shape == (n+1, 14) and u.shape == (n, 4) and pis.shape == (n, 14) and
             parameters.shape == (n+1, 54) and len(lams) == n+1, 'INCOMPLETE_ORIGINAL_NMPC_ITERATE')
        need(all(np.isfinite(value).all() for value in [z, u, pis, parameters]+lams), 'NONFINITE_ORIGINAL_NMPC_ITERATE')
        close(z[0, :10], request['x0']); close(z[0, 10:], request['previous_control'], 0.)
        lower_bounds = attempt.get('constraint_lower_bounds', dict(path=np.zeros((n, 39)), terminal=np.zeros(42)))
        path_lower, terminal_lower = np.asarray(lower_bounds['path']), np.asarray(lower_bounds['terminal'])
        need(path_lower.shape == (n, 39) and terminal_lower.shape == (42,) and
             np.isfinite(path_lower).all() and np.isfinite(terminal_lower).all() and
             path_lower.min() >= 0 and terminal_lower.min() >= 0, 'ORIGINAL_39_42_LOWER_BOUNDS_INVALID')
        stationarity = []; equality = float(np.max(np.abs(z[0]-np.r_[request['x0'], request['previous_control']])))
        inequality = 0.; complementarity = 0.; cost = 0.; min_path = math.inf; min_terminal = math.inf
        for k in range(n+1):
            continuous.check_deadline()
            close(parameters[k], np.r_[request['deck_nodes'][k], request['physical33'], 0., 0.], 0.)
            nb, nh = (14 if k == 0 else 0), (39 if k < n else 42)
            need(lams[k].shape == (2*(nb+nh),), 'ORIGINAL_NMPC_DUAL_LAYOUT_CHANGED')
            lower, upper = lams[k][:nb+nh], lams[k][nb+nh:]
            need(min(lower.min(), upper.min()) >= -1e-12, 'NEGATIVE_ORIGINAL_NMPC_DUAL')
            mu = upper[nb:]-lower[nb:]
            if k < n:
                values = [np.asarray(v) for v in canonical.stage(z[k], u[k], parameters[k], pis[k], mu)]
                objective, gradient, _, _, margins, jacobian, predicted, dynamics, _, _ = values
                dyn = dynamics.T@pis[k]
                if k: dyn[4:] -= pis[k-1]
                equality = max(equality, float(np.max(np.abs(predicted.reshape(-1)-z[k+1]))))
                minimum = path_lower[k]; min_path = min(min_path, float(margins.min()))
            else:
                objective, gradient, _, _, margins, jacobian, _ = [np.asarray(v) for v in canonical.terminal(z[k], parameters[k], mu)]
                dyn = -pis[k-1]; minimum = terminal_lower; min_terminal = float(margins.min())
            gradient = gradient.reshape(-1); margins = margins.reshape(-1)
            stat = gradient+dyn+jacobian.T@mu
            if k == 0: stat[4:] += upper[:14]-lower[:14]
            stationarity.extend(stat.tolist()); cost += float(objective.item())
            inequality = max(inequality, float(np.max(minimum-margins)), float(np.max(margins-1e12)))
            complementarity = max(complementarity, float(np.max(np.abs(lower[nb:]*(margins-minimum)))),
                                  float(np.max(np.abs(upper[nb:]*(1e12-margins)))))
            if k == 0:
                mismatch = z[0]-np.r_[request['x0'], request['previous_control']]
                complementarity = max(complementarity, float(np.max(np.abs(lower[:14]*mismatch))),
                                      float(np.max(np.abs(upper[:14]*mismatch))))
        residuals = [max(map(abs, stationarity)), equality, max(0., inequality), complementarity]
        need(max(residuals) <= 1e-7, 'INDEPENDENT_ORIGINAL_NMPC_KKT_REJECTED: '+str(residuals))
        need(attempt['cached_residual_iterate_index'] == attempt['final_output_iterate_index'], 'ORIGINAL_CACHED_KKT_NOT_SAME_ITERATE')
        close(residuals, attempt['residuals'], 2e-9); close(cost, attempt['evaluated_cost'], 1e-8)
        maximum = max(maximum, max(residuals))
        summaries.append(dict(raw=0, independent_residuals=residuals, independent_cost=cost,
                              minimum_path_margin=min_path, minimum_terminal_margin=min_terminal,
                              original_path_constraints=39, original_terminal_constraints=42))
    if result['candidate'] is not None:
        need(result['raw'] == 0 and result['semantic'] == 'VALIDATED_CANDIDATE' and summaries and
             summaries[-1]['raw'] == 0, 'UNQUALIFIED_ORIGINAL_NMPC_CANDIDATE')
        final = result['attempts'][-1]['final_iterate']
        close(result['candidate']['z'], final['z'], 0.); close(result['candidate']['u'], final['u'], 0.)
        close(result['candidate']['cost'], result['attempts'][-1]['evaluated_cost'], 1e-8)
    return dict(pass_=True, maximum_independent_kkt=maximum, attempts=summaries,
                canonical_expression_sha256=sha(ROOT/'scripts/generate_terminal_landing_ocp.py'),
                canonical_model_sha256=sha(ROOT/'scripts/generate_terminal_nmpc_model.py'),
                optimizer_invoked=False)


def receipt_packet_identity(receipt, certified=False, source_use=None):
    origin, epoch, tick = receipt['origin_s'], receipt['epoch'], receipt['sequence']
    motion = receipt['deck_motion']
    publish = receive = origin
    if source_use is not None:
        need(certified and source_use['packet_sequence'] == tick+1 and source_use['origin_time'] == origin,
             'SOURCE_PACKET_DELIVERY_IDENTITY_MISMATCH')
        publish,receive = source_use['publish_time'],source_use['receive_time']
        need(origin <= publish <= receive, 'SOURCE_PACKET_DELIVERY_CLOCK')
    return dict(clock=1, frame=1, epoch=epoch, sequence=tick+1, observation=receipt['observation_time_s'],
                origin=origin, publish=publish, receive=receive,
                observation_age=origin+receipt['trusted_horizon_s']-receipt['observation_time_s'] if certified else 0.,
                transport_age=receipt['trusted_horizon_s'] if certified else 0.,
                artifact_id=f'OFFLINE_OBSERVED_BOUNDED_CURRENT_P:{epoch}:{tick}',
                artifact_sha256=receipt['artifact_sha256'], domain=1, qualification='', derived_proof='',
                valid=True, tail=False, motion=[motion[k] for k in ['speed_mps', 'acceleration_mps2',
                    'angular_speed_radps', 'angular_acceleration_radps2']],
                points=[[v['tau'], v['p'], v['v'], v['a'], v['q_wxyz'], v['omega_ned'], v['alpha_ned'], v['balls'], 15]
                        for v in receipt['forecast']], channels=[[4, receipt['trusted_horizon_s']]]*4,
                frozen=[[0., 0., 0.], 0., 0., 0, 0, False])


def causal_controls(case, data, summary, events, publications, source_usage=None):
    """逐事件核实际previous/governor/owner/Source绑定及新的observed数学读者。"""
    cache = np.asarray(data['initial_control']); previous = np.asarray(data['initial_previous'])
    stages, adopted = actual_command_stages(data, events)
    plan = position = feedback = pending_normal = ack = None
    measurements = {}; normal_reports = []; normal_math = None; feedback_count = 0
    target = None; selected_foot = None; last_normal = None; tail_source = None; preload_latched = False
    counts = collections.Counter()
    postcapture_intervals = {}
    cache_hold = None
    cache_hold_applied = cache_hold_finished = False
    recovery = recovery_request = recovery_feedback = recovery_plan = None
    recovery_started = False; recovery_used = set(); recovery_native = {}; actual_cache_time = data['initial_cache_time']
    certified = data.get('forecast_continuity_policy') == 'certified_forecast_continuity_v1'
    need(not certified or source_usage is not None, 'ACTUAL_SOURCE_USAGE_AUDIT_REQUIRED')
    if any(event['kind'] == 'RECOVERY_CONTROL' for event in events):
        with (Path(case)/(NAME+'_native.csv')).open(newline='') as stream:
            for row in csv.DictReader(stream):
                stamp = float(row['time'])
                need(math.isfinite(stamp) and stamp not in recovery_native, 'DUPLICATE_RECOVERY_NATIVE_TIME')
                recovery_native[stamp] = row
    for event in events:
        continuous.check_deadline()
        kind = event['kind']
        if kind == 'PLAN': plan = event
        elif kind == 'RECOVERY_REQUEST':
            need(recovery is None, 'ORPHAN_RECOVERY_ACTOR')
            need(plan is not None and (recovery_plan is None or plan['time'] > recovery_plan['time']),
                 'DUPLICATE_SAME_PHASE_RECOVERY_REQUEST')
            close(event['cache_time'], actual_cache_time, 0.)
            recovery_request, recovery_plan = event, plan
            recovery_feedback = None; recovery_started = False
        elif kind == 'POSITION_FEEDBACK':
            need(recovery_request is not None and recovery_feedback is None, 'DUPLICATE_SAME_PHASE_POSITION_FEEDBACK')
            recovery_feedback = event
        elif kind == 'RECOVERY_CONTROL':
            need(recovery is None and event['time'] not in recovery_used, 'DUPLICATE_RECOVERY_ACTOR')
            need(recovery_plan is not None and recovery_plan['state'] in (2, 3) and recovery_plan.get('owner') == 6 and
                 recovery_plan['new_command'] is None and recovery_request is not None and
                 recovery_feedback is not None and recovery_feedback['confirmed'] and
                 event['feedback_confirmed'], 'MISSING_CONFIRMED_RECOVERY_TRANSITION')
            close(recovery_request['time'], recovery_plan['time']+.002, 1e-10)
            close(recovery_feedback['time'], recovery_plan['time']+.010, 1e-10)
            need(recovery_feedback['time'] < event['time'], 'RECOVERY_CONTROL_BEFORE_POSITION_FEEDBACK')
            row = recovery_native.get(event['time'])
            need(row is not None, 'RECOVERY_CONTROL_WITHOUT_THIS_NATIVE_ROW')
            if not recovery_started:
                close(event['time'], recovery_plan['time']+.020, 1e-10)
            need(int(row['reset']) == int(not recovery_started) and
                 event['hold_s'] == float(row['dt']) == (.05 if recovery_started else .03), 'RECOVERY_NATIVE_RESET_OR_DT')
            requested = np.asarray(event['native_requested'], float)
            close(requested, [float(row[key]) for key in ['T', 'wx', 'wy', 'wz']], 0.)
            need(requested.shape == (4,) and np.isfinite(requested).all() and requested[0] > 0. and
                 np.isfinite(cache).all() and np.all(cache >= [0., -1.5, -1.5, -1.5]) and
                 np.all(cache <= [30., 1.5, 1.5, 1.5]), 'INVALID_RECOVERY_GOVERNOR_INPUT')
            close(event['previous'], cache, 0.)
            # The actual harness uses bounded_actual_position_control, including
            # the original inward nextafter for a floating-point slew boundary.
            close(actual.governed(cache, requested, event['hold_s']), event['governed'], 0.)
            recovery = event
        elif kind == 'POSITION_ACTUATOR_CONTROL':
            need(event['confirmed'], 'POSITION_CONTROL_NOT_CONFIRMED')
            close(event['previous'], cache, 0.)
            close(actual.governed(cache, event['requested'], event['hold_s']), event['governed'], 0.)
            position = event
        elif kind == 'OBSERVED_NORMAL_SLEW_MPC':
            need(pending_normal is None, 'UNPAIRED_OBSERVED_NORMAL_EVIDENCE')
            pending_normal = event
        elif kind == 'NORMAL_SLEW_REQUEST':
            raise Rejected('OLD_STATIC_NORMAL_CONTROLLER_IS_NOT_OBSERVED_APPLICABLE')
        elif kind == 'POSTCAPTURE_POSITION_ACK':
            need(ack is None and event['capture_Tc'] == summary['capture_Tc'] and
                 event['fixed_end'] == event['capture_Tc']+1 and event['owner'] == 1, 'POSITION_ACK_IDENTITY_OR_OWNER')
            close(event['time']-event['capture_Tc'], .020, 1e-10); ack = event
        elif kind == 'POSTCAPTURE_FEEDBACK_CONTROL':
            need(ack is not None and pending_normal is not None, 'MISSING_OBSERVED_CONTROLLER_OR_ACK')
            receipt = publications.get(event['source_sequence'])
            need(receipt is not None, 'FEEDBACK_FROM_UNVERIFIED_OR_UNPUBLISHED_SOURCE')
            available = [sequence for sequence, value in publications.items() if value['origin_s'] <= event['time']+1e-10]
            need(available and event['source_sequence'] == max(available), 'STALE_FORECAST_SUBSTITUTED_FOR_CURRENT_SOURCE')
            source_use = None
            if certified:
                cycle = int(round((event['time']-data['time_origin'])/.05))
                source_use = source_usage_audit.used_source_for_cycle(source_usage,cycle,'POSTCAPTURE')
            binding = bind_feedback(event, receipt, first=feedback_count == 0,
                                    capture=summary['capture_Tc'],source_use=source_use)
            close(event['previous'], cache, 0.)
            normal = pending_normal; pending_normal = None
            need(normal['source_identity']['packet'] == receipt_packet_identity(receipt,certified,source_use) and
                 normal['source_identity']['world_mean_pva'] == receipt['world_mean_pva'] and
                 normal['source_identity']['proof_prefix_sha256'] == receipt['proof_prefix_sha256'],
                 'OBSERVED_NORMAL_CONTINUOUS_SOURCE_IDENTITY_MISMATCH')
            reference = normal['source_identity'].get('continuous_reference')
            expected_reference = {key:receipt[key] for key in ['epoch', 'sequence', 'origin_s', 'observation_time_s',
                'world_mean_pva', 'proof_prefix_sha256', 'artifact_sha256']}
            need(reference == expected_reference, 'OBSERVED_NORMAL_CONTINUOUS_MODEL_NOT_FROM_THIS_RECEIPT')
            need(normal['capture'] == summary['capture_Tc'] and normal['time'] == event['time'] and
                 normal['hold'] == event['hold_s'] and normal['physical'] == data['physical'], 'OBSERVED_NORMAL_REQUEST_BINDING')
            close(normal['state'], event['measured'][:10], 0.); close(normal['omega'], event['measured'][10:], 0.)
            close(normal['previous'], cache, 0.)
            requested, governed = normal.get('requested'), normal.get('governed')
            controls = (requested, governed, event['requested'], event['governed'])
            if normal['mode'] == 'FAIL' or any(value is None for value in controls):
                reason = normal.get('reason')
                need(normal['mode'] == 'FAIL' and isinstance(reason, str) and bool(reason) and
                     all(value is None for value in controls) and summary['stop'] == 'POSTCAPTURE_FEEDBACK_REJECTED' and
                     not any(e['kind'] == 'ADOPT' and e['time'] >= event['time'] for e in events),
                     'POSTCAPTURE_FAILED_CONTROL_EVIDENCE_MISMATCH')
                raise Rejected('POSTCAPTURE_CONTINUATION_REJECTED: '+reason)
            close(requested, event['requested'], 0.); close(governed, event['governed'], 0.)
            if normal_math is None: normal_math = load('observed_full_normal_independent', HERE/'observed_normal_slew_reference.py')
            audit = normal_math.audit_evidence(normal)
            need(audit['pass_'], 'OBSERVED_NORMAL_INDEPENDENT_MATHEMATICS_REJECTED')
            normal_math.audit_model_exit_chain(normal, last_normal)
            if target is None:
                target, selected_foot = normal['target'], normal['selected_foot']
                need(len(normal['window']) == 16, 'ORIGINAL_SIXTEEN_TARGETS_REQUIRED')
                for n, value in enumerate(normal['window'], 3): need(value['N'] == n and value['target'] == summary['capture_Tc']+.05*n, 'ORIGINAL_TARGET_GRID_CHANGED')
            need(normal['target'] == target and normal['selected_foot'] == selected_foot, 'OBSERVED_TARGET_OR_FOOT_CHANGED')
            need(normal['raw_plan'] and normal['requested'] == [normal['raw_plan'][0], 0., 0., 0.], 'OBSERVED_RAW_PLAN_FIRST_CONTROL_MISMATCH')
            if normal['mode'] in ('PRELOAD', 'MEASURED_NORMAL_DAMPING'):
                if normal['mode'] == 'PRELOAD':
                    rotation = ref.rotation(np.asarray(event['deck_q'])); body = ref.rotation(np.asarray(event['measured'][6:10]))
                    alignment = rotation[:, 2]@body[:, 2]; need(alignment < -.5, 'UNSAFE_ACTUAL_PRELOAD_DIRECTION')
                    expected = (data['physical'][0]*data['physical'][1]*rotation[2, 2]+.1)/alignment
                    close(normal['requested'], [expected, 0, 0, 0], 2e-10)
                preload_latched = True
            else:
                need(not preload_latched, 'PRELOAD_LATCH_RESET')
                if normal['mode'] == 'SOLVE':
                    close(normal['raw_plan'], normal['x'], 0.); tail_source = normal['source_identity']
                elif normal['mode'] == 'TAIL':
                    need(last_normal is not None and normal['raw_plan'] == last_normal['raw_plan'][1:] and
                         normal['tail_source_identity'] == tail_source, 'ORDERED_OBSERVED_TAIL_OR_SOURCE_CHANGED')
                    close(normal['holds'], last_normal['holds'][1:], 1e-10)
                else: raise Rejected('UNKNOWN_OBSERVED_NORMAL_MODE')
            last_normal = normal; normal_reports.append(dict(time=event['time'], binding=binding, audit=audit))
            measurements[event['time']] = np.asarray(event['measured']); feedback = event; feedback_count += 1
        elif kind == 'FINAL_PRELOAD_CACHE_HOLD':
            need(certified and data.get('postcapture_cache_tail_policy')==source_usage_audit.CACHE_TAIL_POLICY,
                 'UNDECLARED_FINAL_CACHE_HOLD')
            bound=source_usage_audit.cache_hold_for_cycle(source_usage,event['cycle'])
            need(event==bound and cache_hold is None and ack is not None and pending_normal is None and
                 last_normal is not None and last_normal['mode']=='PRELOAD' and preload_latched,
                 'FINAL_CACHE_HOLD_WITHOUT_BOUND_PRELOAD')
            need(feedback is not None and feedback['time']==last_normal['time']==event['cache_time'] and
                 last_normal['source_identity']==event['source_identity'] and event['adoption_sequence'] in postcapture_intervals,
                 'FINAL_CACHE_HOLD_PRIOR_REQUEST')
            close(actual_cache_time,event['cache_time'],0.);close(event['cache'],cache,0.)
            need(normal_math.audit_final_cache_hold(event['audit'],last_normal)['pass_'],
                 'FINAL_CACHE_HOLD_INDEPENDENT_MATHEMATICS_REJECTED')
            measurements[event['time']]=np.asarray(event['state']+event['omega'])
            cache_hold=event
        elif kind == 'FINAL_PRELOAD_CACHE_HOLD_FINISH':
            need(cache_hold_applied and not cache_hold_finished and event['time']==cache_hold['end'],
                 'FINAL_CACHE_HOLD_UNPAIRED_FINISH')
            close(event['cache'],cache,0.);close(event['cache_time'],actual_cache_time,0.)
            cache_hold_finished=True
        elif kind == 'ACTUAL_HOLD_BEGIN' and (event['adoption'] in postcapture_intervals or cache_hold is not None):
            if cache_hold is None:
                begin, end = postcapture_intervals[event['adoption']]
                need(begin-1e-10 <= event['time'] and max(event['end'],stages[event['stage']]['b']) <= end+1e-10,
                     'POSTCAPTURE_HOLD_OUTSIDE_ADOPTED_FEEDBACK')
            else:
                need(not cache_hold_applied and event['adoption']==cache_hold['adoption_sequence'] and
                     event['time']==cache_hold['time'] and event['end']==stages[event['stage']]['b']==cache_hold['end'],
                     'FINAL_CACHE_HOLD_ACTUAL_INTERVAL')
                cache_hold_applied=True
        elif kind == 'ADOPT':
            need(cache_hold is None,'NEW_ADOPTION_AFTER_FINAL_CACHE_HOLD')
            close(event['previous'], cache, 0.)
            producer = event['producer']
            need(recovery is None or producer == 'RECOVERY_GOVERNOR', 'UNCONSUMED_RECOVERY_ACTOR')
            if producer == 'RECOVERY_GOVERNOR':
                need(recovery is not None and recovery['time'] == event['time'], 'RECOVERY_ADOPTION_WITHOUT_THIS_REQUEST')
                close(event['u'], recovery['governed'], 0.)
                recovery_used.add(event['time']); recovery = None; recovery_started = True
            elif producer == 'TERMINAL':
                need(plan is not None and plan['time'] == event['time'] and plan['new_command'] is not None, 'TERMINAL_ADOPTION_WITHOUT_THIS_PLAN')
                close(event['u'], plan['new_command'], 0.)
            elif producer == 'NATIVE_POSITION':
                need(position is not None and position['time'] == event['time'], 'POSITION_ADOPTION_WITHOUT_REQUEST')
                close(event['u'], position['governed'], 0.)
            elif producer == 'POSTCAPTURE_NORMAL_FEEDBACK':
                need(feedback is not None and feedback['time'] == event['time'], 'POSTCAPTURE_ADOPTION_WITHOUT_REQUEST')
                close(event['u'], feedback['governed'], 0.)
                postcapture_intervals[event['sequence']] = feedback['time'], feedback['time']+feedback['hold_s']
            else: raise Rejected('UNDECLARED_ACTUAL_CONTROL_PRODUCER: '+producer)
            previous, cache = cache.copy(), np.asarray(event['u']); counts[producer] += 1
            actual_cache_time = event['time']
    need(recovery is None and len(recovery_used) == counts['RECOVERY_GOVERNOR'], 'UNPAIRED_RECOVERY_CONTROL_EVIDENCE')
    need(pending_normal is None and feedback_count == counts['POSTCAPTURE_NORMAL_FEEDBACK'], 'UNPAIRED_OBSERVED_CONTROL_EVIDENCE')
    need(cache_hold_finished == (cache_hold is not None),'UNFINISHED_FINAL_CACHE_HOLD')
    if summary['capture_Tc'] >= 0:
        need(ack is not None and feedback_count == summary['continuation_commands'] > 0 and counts['TERMINAL'] > 0,
             'INCOMPLETE_CAPTURE_ACK_OR_CONTROL_CHAIN')
        need(summary['end_time'] == summary['capture_Tc']+1., 'FIXED_ORIGINAL_END_NOT_REACHED')
    return stages, measurements, dict(status='PASS', actual_adoptions=dict(counts), observed_normal=normal_reports,
        final_preload_cache_holds=int(cache_hold_finished),original_static_controller_reader_modified=False), adopted


_rollout_math = None


def audit_rollout(request, candidate, receipt):
    """用原Source四球与原执行/控制/时钟误差完整重建所有连续39/42覆盖。"""
    global _rollout_math
    if _rollout_math is None: _rollout_math = load('observed_full_original_rollout', TESTS/'contact_rollout_offline/test_contact_rollout_reference.py')
    rollout = _rollout_math; nodes = []
    for value in receipt['forecast']:
        nodes.append(np.r_[value['p'], value['v'], value['q_wxyz'],
                            rollout.point.rotate(value['q_wxyz']).T@value['omega_ned'], np.zeros(6)])
    origin = receipt['origin_s']; now = request['request_time_s']; n = request['active_steps']
    times = [request['epoch_origin_s']+t for t in request['node_times_s']]
    if 'observed_clock_grid' in request:
        times[0] = now
    indices = []
    for stamp in [now, request['fixed_terminal_time_s']]:
        matches = [k for k, value in enumerate(receipt['forecast']) if abs(origin+value['tau']-stamp) <= 1e-10]
        need(len(matches) == 1, 'NMPC_TERMINAL_NOT_ON_ORIGINAL_SOURCE_DENSE_GRID'); indices.append(matches[0])
    first, last = indices
    need(0 <= first < last <= 200 and receipt['forecast'][last]['tau'] <= receipt['trusted_horizon_s'], 'NMPC_ROLLOUT_SOURCE_COVERAGE')
    motion = receipt['deck_motion']; caps = [motion[key] for key in ['speed_mps', 'acceleration_mps2', 'angular_speed_radps', 'angular_acceleration_radps2']]
    row = np.r_[request['x0'], candidate['u'][0], request['previous_control'], nodes[first], request['physical33'],
                [.0001]*4, [0.]*4, .001, .001, .0001, 0., 5., 20., 3., 4., caps]
    need(len(row) == 90, 'ORIGINAL_TIGHTENING_INPUT_DIMENSION')
    mapping = rollout.basis.case(row, nodes=nodes, index=first, origin=origin, bounds=np.zeros(4),
        tau=[v['tau'] for v in receipt['forecast']])
    mapping['motion'] = caps
    for target, value in zip(mapping['points'], receipt['forecast']): target[20:24] = value['balls']
    points = [(origin+receipt['forecast'][k]['tau'], k) for k in range(first, last+1)]
    # 两种原时钟相加顺序可差一个ulp；控制切换仍在实际请求时刻，Source原anchor不改。
    # 母数学expected将此差值完整计入row[81]的相位半径，不能靠浮点相等漏掉切换。
    clock_representation_error = 0.
    for stamp in times:
        matches = [j for j, (anchor, _) in enumerate(points) if abs(anchor-stamp) <= 1e-10]
        need(len(matches) == 1, 'NMPC_HOLD_NOT_BOUND_TO_ORIGINAL_SOURCE_DENSE_GRID')
        j = matches[0]; clock_representation_error = max(clock_representation_error, abs(points[j][0]-stamp))
        points[j] = (stamp, points[j][1])
    schedule = dict(packet=mapping, initial=rollout.coverage.use(first, now, now, row),
                    holds=[[times[k+1], *candidate['u'][k], .001, .0001] for k in range(n)],
                    points=points,
                    terminal_begin=request['fixed_terminal_time_s'])
    plan = rollout.rollout(schedule)
    path, terminal, cells = rollout.coverage.reference(plan)
    need(rollout.coverage.resolution(path) and rollout.coverage.resolution(terminal), 'INDEPENDENT_ORIGINAL_CONTINUOUS_39_42_COVERAGE_REJECTED')
    need(receipt['forecast'][last]['balls'][0] <= .005, 'ORIGINAL_FIVE_MM_CAPTURE_GAP_BALL_IMPOSSIBLE')
    return dict(pass_=True, path_lower=path.tolist(), terminal_lower=terminal.tolist(),
        minimum_path_margin=float(path.min()), minimum_terminal_margin=float(terminal.min()),
        source_capture_position_ball_m=receipt['forecast'][last]['balls'][0], original_capture_ball_cap_m=.005,
        original_uav_error=[.0001]*4, original_thrust_error_n=.001, original_rate_error_radps=.0001,
        original_clock_error_s=0., original_contact_time_error_s=0.,
        original_clock_representation_difference_s=clock_representation_error,
        cells=[dict(path=value[0].tolist(), curvature=value[1].tolist(), duration=value[2]) for value in cells])


def audit_solver_exports(case, events, exported):
    """逐实际搜索机会核诊断导出，删除整个失败调用不能变成零次solver。"""
    plans = [v for v in events if v['kind'] == 'PLAN']
    accounting = [v for v in events if v['kind'] == 'SEARCH_ACCOUNTING']
    observed = {v['time']:v for v in events if v['kind'] == 'OBSERVED_ENDPOINT_RESULTS'}
    need(len(plans) == len(accounting), 'MISSING_ACTUAL_SEARCH_ACCOUNTING')
    expected = set(); declared = 0
    for plan, record in zip(plans, accounting):
        continuous.check_deadline()
        need(record['time'] == plan['time'] and len(record['attempted_times']) == plan['attempts'],
             'ACTUAL_SEARCH_ATTEMPT_ACCOUNTING_MISMATCH')
        for ordinal, stamp in enumerate(record['attempted_times']):
            items = [v for v in record['endpoints'] if v['time'] == stamp]
            need(len(items) == 1 and items[0]['classification'] == 'TRIED', 'ACTUAL_SEARCH_ENDPOINT_MISSING')
            item = items[0]
            if observed:
                need(plan['time'] in observed, 'MISSING_OBSERVED_ENDPOINT_ACCOUNTING')
                peers = [v for v in observed[plan['time']]['endpoints'] if v['time'] == stamp]
                need(len(peers) == 1 and peers[0]['eligible'] and peers[0]['solver'] == item['solver'] and
                     peers[0]['status'] == item['status'], 'OBSERVED_ENDPOINT_AND_SEARCH_DIAGNOSTIC_MISMATCH')
            name = f'{NAME}_tick_{plan["cycle"]}_attempt_{ordinal}_request.json'
            path = Path(case)/name
            need(path.is_file() == bool(item['solver']), 'DECLARED_ACTUAL_SOLVER_EXPORT_MISSING_OR_FABRICATED')
            if not item['solver']: continue
            need(name in exported and path.with_name(name.replace('_request', '_result')).is_file(),
                 'DECLARED_ACTUAL_SOLVER_RESULT_MISSING')
            request, result = exported[name]
            need(request['request_time_s'] == plan['time'] and request['fixed_terminal_time_s'] == stamp and
                 result['solver_called'], 'EXPORTED_SOLVER_CALL_NOT_THE_ACTUAL_SEARCH_ENDPOINT')
            expected.add(name); declared += 1
    need(expected == set(exported), 'UNDECLARED_OR_DUPLICATE_ACTUAL_SOLVER_EXPORT')
    return dict(declared_solver_calls=declared, search_rounds=len(plans))


def bind_nmpc_source(request, tick, data, publications, source_use=None):
    """Bind the exported request to its independently audited, unchanged Source certificate."""
    if source_use is None:
        need('observed_clock_grid' not in request and request.get('initial_node_index',0) in (0,1),
             'NMPC_UNAUDITED_SOURCE_SUFFIX')
        source_tick = tick
    else:
        source_tick = source_use['source_tick']
        grid = source_use['source_grid']
        need(source_use['current_tick'] == tick and source_use['phase'] in ('WINDOW','COMMIT') and
             source_use['packet_sequence'] == source_tick+1 and request.get('observed_clock_grid') == grid and
             grid == dict(base_time_s=data['time_origin'],source_tick=source_tick,current_tick=tick) and
             request.get('initial_node_index',0) == source_use['initial_coarse_index'] == tick-source_tick and
             request['request_time_s'] == data['time_origin']+.05*tick,
             'NMPC_ACTUAL_SOURCE_USE_OR_GRID_MISMATCH')
    receipt = publications.get(source_tick+1)
    need(receipt is not None and receipt['sequence'] == source_tick and receipt['epoch'] == data['epoch'],
         'NMPC_SOURCE_PUBLICATION_NOT_IN_THIS_CASE')
    need(request['source_time_s'] == request['epoch_origin_s'] == request.get('evaluation_time_s') == receipt['origin_s'] and
         request['provenance'] == f'OFFLINE_OBSERVED_BOUNDED_CURRENT_P:{data["epoch"]}:{source_tick}',
         'NMPC_SOURCE_ORIGIN_OR_PROVENANCE')
    return receipt


def verify_nmpc(case, data, summary, events, publications, states, source_uses=None):
    pairs, outer = request_result_pairs(case)
    plans = {event['cycle']:event for event in events if event['kind'] == 'PLAN'}
    terminal = [event for event in events if event['kind'] == 'ADOPT' and event['producer'] == 'TERMINAL']
    related = len(plans)+len(terminal)+sum(event['kind'] in ['DISPATCH', 'RECEIPT'] for event in events)
    if not pairs:
        need(not related and not outer, 'NMPC_REACHED_BUT_REQUEST_RESULT_EXPORTS_MISSING')
        return dict(status='NOT_REACHED', actual_solver_calls=0, request_file_count=0, accepted_witnesses=0)
    reports = []; accepted = {}; sanitized = {}; solver_cost = []; backend_cost = []; exported = {}
    for request_path, result_path in pairs:
        continuous.check_deadline()
        request, result = read(request_path)['request'], read(result_path)
        tick = int(request_path.name.split('_tick_')[1].split('_')[0])
        source_use = None if source_uses is None else source_uses.get(tick)
        need(source_uses is None or source_use is not None, 'NMPC_MISSING_ACTUAL_SOURCE_USE')
        receipt = bind_nmpc_source(request,tick,data,publications,source_use)
        need(request['known_synthetic'] is False and request['variant'] == 0 and
             request['prediction_contract'] == 'OFFLINE_OBSERVED_BOUNDED_ESTIMATED_NODES' and
             request['epoch'] == request['expected_epoch'] == data['epoch'], 'NMPC_OBSERVED_CONTRACT_OR_EPOCH')
        close(request['physical33'], data['physical'], 0.)
        close(request['x0'], at_state(states, request['request_time_s'])[:10])
        original_nodes = request.get('input_deck_nodes', request['deck_nodes'])
        original_times = request.get('input_node_times_s', request['node_times_s'])
        need(len(original_nodes) == len(original_times) == 21, 'MISSING_ORIGINAL_FULL_NMPC_FORECAST')
        for index, (stamp, node) in enumerate(zip(original_times, original_nodes)):
            forecast = receipt['forecast'][10*index]
            need(stamp == forecast['tau'], 'NMPC_ORIGINAL_NODE_TIME_CHANGED')
            close(node[:10], forecast['p']+forecast['v']+forecast['q_wxyz'], 0.)
            close(node[10:13], ref.rotation(np.asarray(forecast['q_wxyz'])).T@forecast['omega_ned'], 2e-12)
            close(node[13:], [0.]*6, 0.)
        n, offset = request['active_steps'], request.get('initial_node_index', 0)
        need(type(offset) is int and 0 <= offset < 20 and offset+n <= 20 and
             (source_use is not None or offset in (0,1)) and
             len(request['deck_nodes']) == len(request['node_times_s']) == n+1,
             'NMPC_ACTIVE_NODES_OR_OFFSET')
        need(request['deck_nodes'] == original_nodes[offset:offset+n+1] and
             request['node_times_s'] == original_times[offset:offset+n+1] and
             request['epoch_origin_s']+request['node_times_s'][-1] == request['fixed_terminal_time_s'],
             'NMPC_FIXED_TARGET_OR_NODE_SUFFIX_CHANGED')
        if source_use is None:
            need(request['epoch_origin_s']+request['node_times_s'][-1] == request['fixed_terminal_time_s'],
                 'NMPC_FIXED_TARGET_OR_NODE_SUFFIX_CHANGED')
            close(request['request_time_s'], receipt['origin_s']+.05*offset, 1e-10)
        else:
            need(source_use['required_interval']['begin'] <= request['request_time_s'] <=
                 request['fixed_terminal_time_s'] <= source_use['required_interval']['end'] and
                 source_usage_audit.time_covered(receipt['origin_s'],request['node_times_s'][-1],
                     request['fixed_terminal_time_s'],receipt['trusted_horizon_s']),
                 'NMPC_OUTSIDE_AUDITED_SOURCE_INTERVAL')
        plan = plans.get(tick)
        need(plan is not None and request['fixed_terminal_time_s'] in plan['offered_times'], 'NMPC_REQUEST_OUTSIDE_ACTUAL_ORDERED_OPPORTUNITIES')
        audit = audit_solver_mathematics(request, result)
        if data.get('terminal_handover_policy')=='observed_terminal_thrust_release_v1' and (result['solver_called'] or result['candidate'] is not None):
            audit['terminal_thrust_release']=audit_terminal_thrust_release(request,result)
        if '_accepted_request.json' in request_path.name:
            need(tick not in accepted and result['candidate'] is not None, 'MISSING_OR_DUPLICATE_ACCEPTED_WITNESS')
            close(plan['new_command'], result['candidate']['u'][0], 0.)
            need(plan['selected_time'] == request['fixed_terminal_time_s'], 'ACCEPTED_NMPC_TARGET_DIFFERS_FROM_PLAN')
            coverage = audit_rollout(request, result['candidate'], receipt)
            accepted[tick] = dict(request=request, result=result, coverage=coverage)
        else:
            need(result['candidate'] is None, 'SANITIZED_DIAGNOSTIC_CANNOT_BECOME_ACCEPTED_CANDIDATE')
            sanitized[(tick, request['request_sequence'], request['fixed_terminal_time_s'])] = request
            exported[request_path.name] = (request, result)
            coverage = None
            if result['solver_called']:
                need(math.isfinite(result['elapsed_s']) and math.isfinite(result['backend_elapsed_s']) and
                     0 <= result['backend_elapsed_s'] <= result['elapsed_s'], 'INVALID_ACTUAL_SOLVER_TIMING')
                solver_cost.append(result['elapsed_s']); backend_cost.append(result['backend_elapsed_s'])
        reports.append(dict(request=request_path.name, request_sha256=sha(request_path), result=result_path.name,
                            result_sha256=sha(result_path), solver_math=audit, robust_coverage=coverage))
    for tick, value in accepted.items():
        request = value['request']; key = (tick, request['request_sequence'], request['fixed_terminal_time_s'])
        need(key in sanitized and sanitized[key] == request, 'ACCEPTED_WITNESS_NOT_FROM_THE_EXPORTED_ACTUAL_CALL')
    export_accounting = audit_solver_exports(case, events, exported)
    need(len(accepted) == len(terminal) > 0, 'TERMINAL_ADOPTIONS_AND_ACCEPTED_WITNESSES_NOT_ONE_TO_ONE')
    for event in terminal:
        tick = int(round((event['time']-data['time_origin'])/.05))
        need(tick in accepted, 'ACTUAL_TERMINAL_CONTROL_HAS_NO_SAME_CYCLE_WITNESS')
        close(event['u'], accepted[tick]['result']['candidate']['u'][0], 0.)
        close(event['previous'], accepted[tick]['request']['previous_control'], 0.)
    locked = [plan for plan in plans.values() if plan['new_command'] is not None]
    need(locked and all(plan['selected_time'] == summary['capture_Tc'] for plan in locked), 'ORIGINAL_COMMIT_TARGET_CHANGED')
    first = min(locked, key=lambda value:value['time'])
    need(any(plan['cycle'] < first['cycle'] and plan['selected_time'] == first['selected_time'] and
             plan['new_command'] is None for plan in plans.values()), 'MISSING_DISTINCT_TICK_FEASIBILITY_CONFIRMATION')
    for path in outer:
        request = read(path)['request']; close(request['x0'], at_state(states, request['request_time_s'])[:10])
    return dict(status='PASS', actual_solver_calls=len(solver_cost), request_file_count=len(pairs)+len(outer),
                accepted_witnesses=len(accepted), requests=reports,
                actual_search_export_accounting=export_accounting,
                original_path_constraints=39, original_terminal_constraints=42,
                solver=prefix.statistics(solver_cost), backend=prefix.statistics(backend_cost))


def audit_cache_hold_rejection_trace(case, rejection, summary, runner, mission, origin):
    """Bind the contiguous raw step prefix to the rejected hold and terminal summaries."""
    now,reason=rejection['time'],rejection['reason']
    need(runner['model_time']==now and runner['stop']==runner['first_blocker']==mission['stop']==reason,
         'FINAL_CACHE_REJECTION_SUMMARY_IDENTITY')
    count=0;last=None;stamp=origin
    for last in records(Path(case)/(NAME+'_contact_steps.jsonl')):
        continuous.check_deadline()
        a,b=last['a'],last['b']
        need(last['ok'] is True and not last['failure'] and abs(a-stamp)<=1e-10 and
             0<b-a<=.001+1e-12 and b<=now,'FINAL_CACHE_REJECTION_PHYSICAL_TRACE')
        stamp=b;count+=1
    need(last is not None and count==summary['actual_steps'] and last['b']==now and
         last['hold_stage']==rejection['hold_stage'] and last['adoption']==rejection['adoption_sequence'],
         'FINAL_CACHE_REJECTION_PHYSICAL_END')


def verify_upstream(case, command, run_summary, summary):
    need(run_summary['exit_code'] == 0, 'ORIGINAL_PROCESS_EXIT_FAILED')
    need(run_summary.get('proof_worker_exit_code') == 0 and run_summary.get('process_terminated') is False and
         run_summary.get('proof_worker_terminated') is False, 'ORIGINAL_PROOF_WORKER_OR_PROCESS_NOT_CLEANLY_SEALED')
    need(run_summary['log_sha256'] == sha(Path(case)/'actual.log') and
         run_summary['binary_sha256'] == command['binary_sha256'], 'ORIGINAL_PROCESS_OR_BINARY_IDENTITY')
    root = ET.parse(Path(case)/'actual.gtest.xml').getroot()
    need(not list(root.iter('failure')) and not list(root.iter('error')) and
         int(root.attrib.get('failures', 0)) == 0 and int(root.attrib.get('errors', 0)) == 0,
         'ORIGINAL_GTEST_ASSERTION_FAILED')
    need(run_summary.get('evidence_status') not in ['TRUNCATED_PROCESS_TERMINATED', 'UNSEALED_PROCESS_EXIT'],
         'ORIGINAL_PROCESS_OR_EXPORT_TRUNCATED')
    need(summary['stop'] == 'POSTCAPTURE_SURROGATE_COMPLETE', 'ORIGINAL_UPSTREAM_TASK_DID_NOT_COMPLETE: '+summary['stop'])
    return dict(status='PASS', original_exit_code=run_summary['exit_code'], original_stop=summary['stop'],
                gtest_sha256=sha(Path(case)/'actual.gtest.xml'), log_sha256=sha(Path(case)/'actual.log'))


def check_sensor_frames(frames, data, states, adopted):
    p = np.asarray(data['physical']); count = 0
    for frame in frames:
        state = at_state(states, frame['request_model_time'])
        close(frame['plant_state'], state[:10])
        previous = data['initial_control']
        for event in adopted:
            if event['time'] < frame['request_model_time']-1e-10: previous = event['u']
        close(frame['actual_previous'], previous, 0.)
        rotation = ref.rotation(state[6:10]); arm = -p[8:11]
        close(frame['body_position'], state[:3]+rotation@arm)
        # 触后仍使用同刻原13D/IMU omega；零rate请求不是实际刚体角速度。
        close(frame['body_velocity'], state[3:6]+rotation@np.cross(state[10:13], arm))
        need(frame['return_model_time'] >= frame['request_model_time'] and frame['compute_wallclock_s'] >= 0,
             'INVALID_ORIGINAL_SOURCE_REQUEST_TIMING')
        count += 1
    return dict(sensor_queries=count, actual_13D_body_position_velocity_recomputed=True,
                uses_actual_imu_omega_after_contact=True)


def check_original_contract(data, command):
    """完整验收只接原冻结任务；通用解析fixture仍由连续数学模块单独验证。"""
    physical = [1.5, 9.81, .025, .03, .045, 0, 0, 0, .02, -.01, .03,
                0, 0, .227, 0, 0, 0, -.125, -.132, .227, .125, -.132, .227,
                -.125, .132, .227, .125, .132, .227, 1.2, 1.2, .15, .0001]
    initial = [.04, -.025, -5., 0., 0., 0., .9999907500270208, .002499982083365729,
               -.003499981916699071, -8.749973020865732e-6, 0., 0., 0.]
    need(data['physical'] == physical and data['contact'] == [4000., 35., .5, .005, .04] and
         data['initial'] == initial and data['initial_control'] == data['initial_previous'] == [14.715, 0., 0., 0.],
         'ORIGINAL_FROZEN_PHYSICAL_CONTACT_OR_INITIAL_STATE_CHANGED')
    need(data['time_origin'] == 1000. and data['macro_dt'] == .001 and data['force_bias_n'] == .1 and
         data['continuation_s'] == 1. and data['motion']['mode'] == 0 and data['motion']['origin'] == [0., 0., 0.] and
         data['initial_adoption'] == 1 and data['initial_cache_time'] == 999.996 and data['epoch'] > 0,
         'ORIGINAL_PHYSICAL_OR_TIME_CONTRACT_CHANGED')
    need(command['initial_com_ned_m'] == [.04, -.025, -5.] and command['model_time_budget_s'] == 30. and
         command['observation_seed'] == 1100000001 and command['sample_period_s'] == .05,
         'ORIGINAL_TASK_OR_OBSERVATION_CONTRACT_CHANGED')



# Independent pinned defaults; the exported C++ values are IEEE-754 float32.
NATIVE_DEFAULTS = dict(MC_PITCHRATE_MAX=220., MC_PITCH_P=4., MC_ROLLRATE_MAX=220.,
    MC_ROLL_P=4., MC_YAWRATE_MAX=200., MC_YAW_P=2.8, MC_YAW_WEIGHT=.4,
    MPC_ACC_DECOUPLE=1., MPC_THR_HOVER=.5, MPC_THR_MAX=1., MPC_THR_MIN=.12,
    MPC_THR_XY_MARG=.3, MPC_TILTMAX_AIR=45., MPC_XY_P=.95, MPC_XY_VEL_D_ACC=.2,
    MPC_XY_VEL_I_ACC=.4, MPC_XY_VEL_MAX=12., MPC_XY_VEL_P_ACC=1.8, MPC_Z_P=1.,
    MPC_Z_VEL_D_ACC=0., MPC_Z_VEL_I_ACC=2., MPC_Z_VEL_MAX_DN=1.5,
    MPC_Z_VEL_MAX_UP=3., MPC_Z_VEL_P_ACC=4.)


def check_native_parameters(case):
    """Bind the same-case compiled export to all original pinned native defaults."""
    path = Path(case)/'native_parameters.json'; saved = read(path)
    need(set(saved) == {'schema', 'parameters', 'thrust_scale_n'} and
         saved['schema'] == 'COMPILED_PINNED_PX4_NATIVE_DEFAULTS_V1' and
         type(saved['thrust_scale_n']) in (int, float) and saved['thrust_scale_n'] == 29.43,
         'ORIGINAL_COMPILED_NATIVE_PARAMETER_SCHEMA_OR_SCALE')
    values = saved['parameters']
    need(isinstance(values, dict) and set(values) == set(NATIVE_DEFAULTS), 'ORIGINAL_NATIVE_PARAMETER_SET')
    for name, original in NATIVE_DEFAULTS.items():
        item = values[name]
        need(isinstance(item, dict) and set(item) == {'default'} and
             type(item['default']) in (int, float) and math.isfinite(item['default']) and
             item['default'] == float(np.float32(original)), 'ORIGINAL_NATIVE_PARAMETER_VALUE: '+name)
    return values, dict(schema=saved['schema'], member='native_parameters.json', bytes=path.stat().st_size,
                        sha256=sha(path), parameters=len(values), thrust_scale_n=29.43,
                        compiled_float32_defaults_match_original_pinned_contract=True)


def entry_policy_data(data, summary):
    """Bind the new policy to the saved summary; absence cannot select legacy audit."""
    version = 'observed_entry_information_v1'
    need(summary.get('entry_information_policy') == version, 'ENTRY_INFORMATION_POLICY_REQUIRED')
    need('entry_information_policy' not in data or data['entry_information_policy'] == version,
         'ENTRY_INFORMATION_POLICY_IDENTITY_MISMATCH')
    return dict(data, entry_information_policy=version)


def continuity_policy_data(data, summary):
    """Require the saved consumer policy; missing metadata cannot select a legacy reader."""
    version = 'certified_forecast_continuity_v1'
    need(summary.get('forecast_continuity_policy') == version, 'FORECAST_CONTINUITY_POLICY_REQUIRED')
    need('forecast_continuity_policy' not in data or data['forecast_continuity_policy'] == version,
         'FORECAST_CONTINUITY_POLICY_IDENTITY_MISMATCH')
    return dict(data,forecast_continuity_policy=version)


def terminal_handover_policy_data(data, summary):
    """Only the saved mission metadata selects the additional release policy; original gates remain."""
    version=summary.get('terminal_handover_policy')
    need(version in (None,'observed_terminal_thrust_release_v1'),'UNKNOWN_TERMINAL_HANDOVER_POLICY')
    need('terminal_handover_policy' not in data or data['terminal_handover_policy']==version,
         'TERMINAL_HANDOVER_POLICY_IDENTITY_MISMATCH')
    return dict(data,terminal_handover_policy=version)


def cache_tail_policy_data(data, summary):
    """Bind the optional hold policy to the hashed mission summary."""
    version=summary.get('postcapture_cache_tail_policy')
    need(version in (None,source_usage_audit.CACHE_TAIL_POLICY),'UNKNOWN_POSTCAPTURE_CACHE_TAIL_POLICY')
    need('postcapture_cache_tail_policy' not in data or data['postcapture_cache_tail_policy']==version,
         'POSTCAPTURE_CACHE_TAIL_POLICY_IDENTITY_MISMATCH')
    return dict(data,postcapture_cache_tail_policy=version)


def audit_terminal_thrust_release(request, result):
    """Recheck the added last-hold row in every real solve; original NMPC residual gates apply separately."""
    n=request['active_steps'];weight=request['physical33'][0]*request['physical33'][1]
    lower=max(0.,1.-min(30.,weight)/30.)
    need(result['attempts'],'TERMINAL_THRUST_RELEASE_WITHOUT_SOLVE')
    for attempt in result['attempts']:
        rows=attempt.get('constraint_lower_bounds',{}).get('path')
        need(rows is not None and len(rows)==n and len(rows[-1])==39 and
             math.isfinite(rows[-1][21]) and rows[-1][21]>=lower,'TERMINAL_THRUST_RELEASE_ROW_MISSING')
    if result.get('candidate') is not None:
        need(result['candidate']['u'][-1][0]<=min(30.,weight)+30e-8+1e-12,'TERMINAL_THRUST_RELEASE_CANDIDATE_REJECTED')
    return dict(last_normalized_lower=lower,nominal_thrust_upper_n=min(30.,weight),
                original_normalized_inequality_gate=1e-8)


def verify_proposed_approach(case, data, events, publications, source_status, frames=None, source_usage=None):
    """Additional causal stage; never substitutes for Source or any original physical gate."""
    need(source_status == 'PASS', 'PROPOSED_REQUIRES_COMPLETE_SOURCE_MATHEMATICS')
    parameters, contract = check_native_parameters(case)
    report = proposed_approach_audit.audit_approach_events(case, data, events, publications, parameters, source_usage)
    need(report.get('status') == 'PASS_PROPOSED_CAUSAL_AUDIT_ONLY', 'PROPOSED_SEQUENCE_AUDIT_NOT_PASSED')
    handover = None
    if data.get('entry_information_policy') == 'observed_entry_information_v1':
        need(frames is not None, 'HANDOVER_REQUIRES_SAME_CASE_SOURCE_FRAMES')
        handover = early_handover_audit.audit_early_handover(data, events, frames, publications,source_usage)
        need(handover.get('status') == 'PASS_EARLY_HANDOVER_CAUSAL_COMPONENT_ONLY' and
             handover.get('full_functional_pass') is False, 'HANDOVER_CAUSAL_AUDIT_NOT_PASSED')
    return dict(report, status='PASS', native_parameter_contract=contract, entry_handover=handover,
                scope='ADDITIONAL_SAME_CASE_PROPOSED_PERMISSION_AND_CAUSALITY_ONLY')


def evaluate(case, trajectory_packet=None, trajectory_proof=None, tail_packet=None):
    """原case完整后评价；各数学分支实际执行，缺失或未到达不会被零计数覆盖。"""
    case = Path(case).resolve(); stages = {}; identity = None; started = time.monotonic()
    try:
        manifest = case_identity(case); identity = manifest['case_identity']; persist_identity(case, manifest)
        command = read(case/'command.json')
        process_path = case/'process_result.json' if (case/'process_result.json').is_file() else case/'run_summary.json'
        run_summary = read(process_path)
        data, summary = read(case/(NAME+'_contact_input.json')), read(case/(NAME+'_contact_summary.json'))
        mission_summary = read(case/(NAME+'_summary.json'))
        runner = read(case/'runner_result.json'); events = list(records(case/(NAME+'_events.jsonl')))
        frames = list(records(case/'source_frames.jsonl'))
        check_original_contract(data, command)
        need(len(frames) == runner['source_request_count'], 'SOURCE_FRAME_AND_ACTUAL_RUNNER_COUNT')
        publications = {}
        try:
            publications, stages['source'] = verify_sources(case, data, frames)
        except (Rejected, AssertionError, OSError, KeyError, ValueError) as error:
            stages['source'] = dict(status='FAIL', reason=str(error), frames=len(frames))
        continuous.check_deadline()
        source_usage = None;policy_data = data
        try:
            policy_data = continuity_policy_data(data,mission_summary)
            policy_data = cache_tail_policy_data(policy_data,mission_summary)
            need(stages['source']['status'] == 'PASS', 'SOURCE_USAGE_REQUIRES_COMPLETE_SOURCE_MATHEMATICS')
            audited_usage = source_usage_audit.audit_source_usage(policy_data,summary,events,frames,publications)
            if 'cache_hold_rejection' in audited_usage:
                audit_cache_hold_rejection_trace(case,audited_usage['cache_hold_rejection'],summary,runner,mission_summary,data['time_origin'])
            source_usage = audited_usage
            stages['source_usage'] = dict(source_usage,status='PASS' if source_usage['status']=='PASS' else 'PENDING_PHYSICS')
        except (Rejected,source_usage_audit.Rejected,AssertionError,OSError,KeyError,ValueError,IndexError,TypeError) as error:
            stages['source_usage'] = dict(status='FAIL',reason=str(error))
        trajectory_options = {}
        try:
            policy_data = entry_policy_data(policy_data, mission_summary)
            policy_data = terminal_handover_policy_data(policy_data,mission_summary)
            if policy_data['terminal_handover_policy'] == 'observed_terminal_thrust_release_v1':
                # 保留实测首触分界并细分覆盖首轮力松弛。8 ms 后仅在四足零力时换基。
                trajectory_options['contact_refinement'] = dict(
                    end_offsets_s=['3/500', '1/125', '2/125', '11/500'], maximum_step_s='1/40000',
                    zero_force_midpoint_start_offset_s='1/125', affine_recontact_after_capture_s='2/5')
            stages['proposed_approach'] = verify_proposed_approach(case, policy_data, events, publications,
                stages['source']['status'], frames, source_usage)
        except (Rejected, proposed_approach_audit.Rejected, AssertionError, OSError, KeyError, ValueError, IndexError, TypeError) as error:
            stages['proposed_approach'] = dict(status='FAIL', reason=str(error))
        try: stages['upstream'] = verify_upstream(case, command, run_summary, summary)
        except (Rejected, OSError, KeyError, ValueError, ET.ParseError) as error:
            stages['upstream'] = dict(status='FAIL', reason=str(error), original_stop=summary.get('stop'), original_exit_code=run_summary.get('exit_code'))
        try:
            hold_stages, measurements, controls_report, adopted = causal_controls(case,policy_data,summary,events,publications,source_usage)
            stages['physical'], states, controls = replay_physics(case, data, summary, hold_stages, measurements)
            stages['physical']['actual_controls'] = controls_report
            stages['physical']['sensor_binding'] = check_sensor_frames(frames, data, states, adopted)
            window_uses = {}
            if source_usage is not None:
                try:
                    source_usage = source_usage_audit.audit_source_usage(policy_data,summary,events,frames,publications,states)
                    need(source_usage['status']=='PASS','POSTCAPTURE_SOURCE_USAGE_NOT_BOUND_TO_ACTUAL_PHYSICS')
                    stages['source_usage'] = dict(source_usage)
                    window_uses = {u['current_tick']:source_usage_audit.used_source_for_cycle(
                        source_usage,u['current_tick'],('WINDOW','COMMIT')) for u in source_usage['uses']
                        if u['phase'] in ('WINDOW','COMMIT')}
                except (Rejected,source_usage_audit.Rejected,AssertionError,KeyError,ValueError,IndexError,TypeError) as error:
                    stages['source_usage'] = dict(status='FAIL',reason=str(error))
            stages['nmpc'] = verify_nmpc(case,policy_data,summary,events,publications,states,window_uses)
            tc = summary['capture_Tc']
            if tc < 0:
                stages['capture'] = dict(status='NOT_REACHED', reason='NO_CAPTURE_OR_ACTUAL_TERMINAL_CONTROL')
                stages['continuous'] = dict(status='NOT_REACHED', continuous_dwell_pass=False)
                stages['physical']['first_contact_window_pass'] = False
            else:
                need(stages['nmpc']['status'] == 'PASS', 'CAPTURE_WITHOUT_COMPLETE_ORIGINAL_NMPC_MATHEMATICS')
                actual_capture = at_state(states, tc)
                control = controls.get(round(tc, 9))
                need(control is not None, 'NO_ACTUAL_CONTROL_AT_FIXED_CAPTURE')
                result = ref.evaluate(actual_capture, control, control, np.asarray(data['physical']),
                    np.asarray(data['contact']), data['motion'], tc-data['time_origin'], False)
                capture_pass = bool(result['path'].min() >= -1e-8 and result['terminal'].min() >= -1e-8 and
                                    result['rho'][:, 2].min() >= 0 and result['rho'][:, 2].max() <= .01)
                stages['capture'] = dict(status='PASS' if capture_pass else 'FAIL', capture_time=tc,
                    actual_minimum_path_margin=float(result['path'].min()), actual_minimum_terminal_margin=float(result['terminal'].min()),
                    actual_four_foot_gaps=result['rho'][:, 2].tolist(), original_capture_gap_ball_cap_m=.005)
                packet = continuous.packet_from_case(case, identity)
                if trajectory_packet is not None: need(trajectory_packet == packet, 'EXTERNAL_CONTINUOUS_PACKET_NOT_THE_ACTUAL_CASE')
                if trajectory_proof is not None:
                    need(isinstance(trajectory_proof, dict) and
                         trajectory_proof.get('contact_refinement') == trajectory_options.get('contact_refinement'),
                         'EXTERNAL_CONTINUOUS_PROOF_REFINEMENT_MISMATCH')
                proof = defect.trajectory(packet, **trajectory_options) if trajectory_proof is None else trajectory_proof
                tail = dwell.tail_from_case(case, identity)
                if tail_packet is not None: need(tail_packet == tail, 'EXTERNAL_TAIL_NOT_FIXED_LAST_101_ACTUAL_STEPS')
                composition = dwell.verify(packet, proof, tail)
                stages['continuous'] = dict(composition, status='PASS' if composition['continuous_dwell_pass'] else 'FAIL')
                first_window = False
                if composition.get('full_model_trajectory_enclosure_proven') is True and len(proof.get('events', [])) == 1:
                    event = continuous.I.read(proof['events'][0]['time'])
                    clock = F(tail['time_radius'])
                    first_window = event.lo-clock >= F(tc+.020) and event.hi+clock <= F(tc+1.-.100)
                stages['physical']['first_contact_window_pass'] = bool(first_window)
                stages['physical']['status'] = 'PASS' if first_window and stages['physical']['sampled_physical_contract_accepted'] else 'FAIL'
                stages['physical']['original_physical_window'] = [tc+.020, tc+1.-.100]
                if trajectory_proof is None or composition.get('full_model_trajectory_enclosure_proven') is True:
                    stages['continuous']['trajectory_proof'] = proof
        except (Rejected, AssertionError, OSError, KeyError, ValueError, IndexError, TypeError) as error:
            stages.setdefault('physical', dict(status='FAIL', reason=str(error)))
            stages.setdefault('nmpc', dict(status='UNRESOLVED', reason=str(error)))
            stages.setdefault('capture', dict(status='NOT_REACHED' if summary['capture_Tc'] < 0 else 'UNRESOLVED', reason=str(error)))
            stages.setdefault('continuous', dict(status='NOT_REACHED' if summary['capture_Tc'] < 0 else 'UNRESOLVED', continuous_dwell_pass=False, reason=str(error)))
            stages['independent_chain_failure'] = dict(status='FAIL', reason=str(error))
        for value in stages.values(): value['case_identity'] = identity
        result = combine(identity, stages)
        result.update(raw_case_identity_manifest=manifest, source_request_count=len(frames),
                      original_first_blocker=runner.get('first_blocker'), original_stop=summary['stop'])
        need(case_identity(case) == manifest, 'RAW_CASE_CHANGED_DURING_INDEPENDENT_EVALUATION')
    except (Rejected, AssertionError, OSError, KeyError, ValueError, TypeError) as error:
        stages['identity'] = dict(status='FAIL', reason=str(error), case_identity=identity)
        result = combine(identity, stages)
    result.update(reader_sha256=sha(Path(__file__)), independent_plant_sha256=sha(Path(ref.__file__)),
                  independent_evaluation_wallclock_s=time.monotonic()-started)
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--case', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--trajectory-packet', type=Path)
    parser.add_argument('--trajectory-proof', type=Path)
    parser.add_argument('--tail-packet', type=Path)
    args = parser.parse_args()
    need(not args.output.exists(), 'NEW_EXCLUSIVE_ACCEPTANCE_OUTPUT_REQUIRED')
    result = evaluate(args.case, *(read(path) if path is not None else None for path in
        [args.trajectory_packet, args.trajectory_proof, args.tail_packet]))
    continuous_stage = result.get('stages', {}).get('continuous', {})
    trajectory_proof = continuous_stage.pop('trajectory_proof', None)
    if trajectory_proof is not None:
        proof_path = args.output.with_name(args.output.stem+'.trajectory.json.gz')
        stored = proof_io.write_json(proof_path, trajectory_proof)
        continuous_stage['trajectory_proof_reference'] = dict(stored,
            case_identity=result['case_identity'], proof_sha256=trajectory_proof['proof_sha256'],
            complete_lossless_evidence=True)
    proof_io.write_json(args.output, result)
    print(json.dumps({key:value for key, value in result.items() if key not in ['stages', 'raw_case_identity_manifest']}))


if __name__ == '__main__': main()

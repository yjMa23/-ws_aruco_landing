"""全程模型包含与原固定末101宏步能量定理的独立集合复合。

旧能量reader及旧固定false字段不改；本文件的正结论必须先重算全部连续证明。
"""
import argparse
import copy
from fractions import Fraction as F
import hashlib
import importlib.util
import json
import math
from pathlib import Path

import continuous_trajectory_reference as continuous

_path = Path(__file__).resolve().parent.parent/'contact_static_energy_dwell_offline/energy_dwell_reference.py'
_spec = importlib.util.spec_from_file_location('full_static_original_energy', _path)
energy = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(energy)


def need(condition, reason):
    if not condition: raise continuous.Rejected(reason)


def time_bounds(row, key): return continuous.I.read(row[key])


def point_enclosure(packet, proof, stamp):
    """从已证明的起始集合重新传播到查询时刻，保留时间端点量化误差。"""
    stamp = F(stamp); candidates = []
    for row in proof['segments']:
        begin, end = time_bounds(row, 'begin'), time_bounds(row, 'end')
        if begin.lo <= stamp <= end.hi:
            start = continuous.decoded(row['start'])
            lo, hi = max(F(0), stamp-begin.hi), max(F(0), stamp-begin.lo)
            if row['kind'] == 'FREE_CLOSED_FORM':
                state = continuous.free_flow(start, row['control'], packet['physical'], continuous.I(lo, hi))
            elif row['kind'] == 'CONTACT_EXACT_EQUILIBRIUM' or hi == 0:
                state = start
            elif row['kind'].endswith('BRIDGE'):
                state = continuous.decoded(row['tube'])
            elif row['kind'] == 'CONTACT_VALIDATED_DEFECT':
                import validated_defect_reference as defect
                # 查询属于本段时，其真实相对时刻同时属于stamp-begin与[0,h]。
                # 量化端点可使相邻候选多选；仅取条件域交集，最后并合全部候选。
                duration = F(defect.unpacked_evidence(row['defect_evidence'])['proof']['duration'])
                hi = min(hi, duration)
                if lo > hi: continue
                state = defect.point_enclosure(row, lo, hi)
            else:
                step = continuous.validated_step(start, row['control'], packet['physical'],
                    packet['contact'], packet['motion'], hi, active_feet=row.get('active_side_feet', []))
                rhs, _ = continuous.contact_rhs(step['tube'], row['control'], packet['physical'],
                                               packet['contact'], packet['motion'])
                state = [v-continuous.I(0, hi-lo)*d for v, d in zip(step['end'], rhs)]
            candidates.append(state)
    need(candidates, 'TAIL_QUERY_NOT_COVERED')
    return [continuous.hull(*(state[j] for state in candidates)) for j in range(13)]


def clock_initial_enclosure(packet, proof, stamp, clock, tmin, tmax):
    left, right = F(stamp)-F(clock), F(stamp)+F(clock)
    need(F(packet['origin']) <= left <= right <= F(packet['end']), 'TAIL_CLOCK_INTERVAL_NOT_COVERED')
    center = point_enclosure(packet, proof, stamp)
    derivatives = []; contacts = []
    for row in proof['segments']:
        a, b = time_bounds(row, 'begin'), time_bounds(row, 'end')
        if a.lo <= right and b.hi >= left:
            need(row['kind'].startswith('CONTACT_'), 'TAIL_CLOCK_HAS_UNRESOLVED_CONTACT_HISTORY')
            u = row['control']
            need(u[1:] == [0, 0, 0] and F(tmin) <= F(u[0]) <= F(tmax), 'TAIL_CLOCK_CONTROL_OUTSIDE_ENERGY_ENVELOPE')
            rhs, _ = continuous.contact_rhs(continuous.decoded(row['tube']), u,
                packet['physical'], packet['contact'], packet['motion'])
            derivatives.append(rhs); contacts.append(row['kind'])
    need(derivatives, 'TAIL_CLOCK_NO_PROVEN_TUBE')
    bound = [continuous.hull(*(row[j] for row in derivatives)) for j in range(13)]
    return [value+continuous.I(-F(clock), F(clock))*derivative for value, derivative in zip(center, bound)]


def validate_tail(packet, tail):
    need(tail['case_identity'] == packet['case_identity'], 'CROSS_CASE_TAIL')
    need(tail.get('actual_steps_sha256') == packet.get('raw_actual_steps_sha256'), 'TAIL_RAW_STEPS_IDENTITY_MISMATCH')
    need(tail['physical'] == packet['physical'] and tail['contact'] == packet['contact'] and
         tail['motion'] == packet['motion'], 'TAIL_MODEL_CHANGED')
    need(tail['end'] == packet['end'] == tail['capture']+1., 'ORIGINAL_FIXED_END_CHANGED')
    need(math.isfinite(tail['state_radius']) and tail['state_radius'] >= 2e-9 and
         math.isfinite(tail['time_radius']) and tail['time_radius'] >= 1e-10, 'ORIGINAL_EXPLICIT_BUDGET_SHRUNK')
    rows = tail['frozen_original_tail']
    need(len(rows) == 101, 'FIXED_FINAL_101_ORIGINAL_MACRO_STEPS_REQUIRED')
    need(tail['begin'] == rows[0]['a'] and tail['end'] == rows[-1]['b'] and
         tail['state'] == rows[0]['x'], 'TAIL_INITIAL_OR_FIXED_ENDPOINT_CHANGED')
    cursor = tail['begin']; holds = []
    for row in rows:
        need(row['ok'] and not row['failure'] and row['pre_contacted'] and row['next_contacted'] and
             not row['first'] and row['a'] == cursor and 0 < row['b']-row['a'] <= .001+1e-12,
             'TAIL_ORIGINAL_CONTACT_MACRO_STEPS_INVALID')
        cursor = row['b']; u = row['u']
        need(u[1:] == [0, 0, 0], 'TAIL_HAS_NONZERO_ACTUAL_RATE')
        if holds and holds[-1]['control'] == u and holds[-1]['end'] == row['a']: holds[-1]['end'] = row['b']
        else: holds.append(dict(begin=row['a'], end=row['b'], control=u))
    need(holds == tail['holds'], 'TAIL_ACTUAL_HOLDS_CHANGED')
    for hold in packet['holds']:
        if hold['begin'] < tail['end'] and hold['end'] > tail['begin']:
            for actual in holds:
                if actual['begin'] < hold['end'] and actual['end'] > hold['begin']:
                    need(actual['control'] == hold['control'], 'TAIL_FULL_COMMAND_IDENTITY_MISMATCH')
    return holds


def verify(packet, full_proof, tail):
    """必须实际通过完整proof重算、时钟集合包含和不变原能量门的三者合取。"""
    result = dict(schema='observed_static_full_dwell_v1', case_identity=packet.get('case_identity'),
                  full_model_trajectory_enclosure_proven=False, tail_initial_set_included=False,
                  continuous_dwell_pass=False, source_uncertainty_set_included=False,
                  initial_set_semantics=packet.get('initial_set_semantics'),
                  conclusion_scope='FIXED_ACTUAL_COMMAND_SYNTHETIC_POINT_INITIAL_MODEL_TRAJECTORY',
                  energy_reference_sha256=hashlib.sha256(_path.read_bytes()).hexdigest(),
                  continuous_packet_sha256=continuous.digest(packet),
                  continuous_proof_sha256=continuous.digest(full_proof),
                  tail_packet_sha256=continuous.digest(tail),
                  original_macro_rows_identity_bound=bool(packet.get('raw_actual_steps_sha256')))
    try:
        need(continuous.verify_trajectory(packet, full_proof), 'FULL_MODEL_TRAJECTORY_NOT_PROVEN')
        result['full_model_trajectory_enclosure_proven'] = True
        holds = validate_tail(packet, tail)
        if not packet.get('initial_contacted', False):
            need(len(full_proof['events']) == 1 and continuous.I.read(full_proof['events'][0]['time']).hi <
                 F(tail['begin'])-F(tail['time_radius']), 'TAIL_ACTUAL_CONTACT_HISTORY_NOT_PROVEN')
        tmin = min(h['control'][0] for h in holds); tmax = max(h['control'][0] for h in holds)
        included = clock_initial_enclosure(packet, full_proof, tail['begin'], tail['time_radius'], tmin, tmax)
        required = max(max(abs(v.lo-F(center)), abs(v.hi-F(center))) for v, center in zip(included, tail['state']))
        radius_exact = max(F(tail['state_radius']), required)
        radius = float(radius_exact)
        while F(radius) < radius_exact: radius = math.nextafter(radius, math.inf)
        enlarged = copy.deepcopy(tail); enlarged['state_radius'] = radius
        need(F(radius) >= F(tail['state_radius']) and all(
             F(center)-F(radius) <= v.lo <= v.hi <= F(center)+F(radius)
             for v, center in zip(included, tail['state'])), 'TAIL_INITIAL_SET_NOT_INCLUDED')
        result.update(tail_initial_set_included=True, state_radius=radius, time_radius=tail['time_radius'],
                      required_state_radius_exact=str(required), tail_clock_initial_enclosure=continuous.encoded(included),
                      original_radius_only_enlarged=radius >= tail['state_radius'])
        continuous.check_deadline()
        passed, reason, bounds = energy.calculate(enlarged)
        continuous.check_deadline()
        result.update(energy_theorem_pass=passed, energy_reason=reason,
                      energy_bounds={name: value.exact() for name, value in bounds.items()},
                      reason='FULL_MODEL_TRAJECTORY_AND_ORIGINAL_CONTINUOUS_ENERGY_DWELL_COMPOSED' if passed else reason,
                      continuous_dwell_pass=passed)
    except (continuous.Rejected, AssertionError, KeyError, TypeError, ValueError, OverflowError) as error:
        result['reason'] = str(error)
    result['reader_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    result['evidence_sha256'] = continuous.digest(result)
    return result


def tail_from_case(case, case_identity):
    case = Path(case); name = 'method_3_scene_0'
    data = json.loads((case/(name+'_contact_input.json')).read_text())
    summary = json.loads((case/(name+'_contact_summary.json')).read_text())
    path = case/(name+'_contact_steps.jsonl')
    rows = [json.loads(line) for line in path.open()]
    need(all(row['ok'] and not row['failure'] for row in rows), 'FAILED_OR_TRUNCATED_ORIGINAL_STEPS')
    rows = rows[-101:]; need(len(rows) == 101, 'NO_FIXED_ORIGINAL_TAIL')
    holds = []
    for row in rows:
        if holds and holds[-1]['control'] == row['u'] and holds[-1]['end'] == row['a']: holds[-1]['end'] = row['b']
        else: holds.append(dict(begin=row['a'], end=row['b'], control=row['u']))
    return dict(name='observed_static_fixed_final_101_steps', case_identity=case_identity,
                physical=data['physical'], contact=data['contact'], motion=data['motion'], state=rows[0]['x'],
                state_radius=2e-9, time_radius=1e-10, begin=rows[0]['a'], end=rows[-1]['b'],
                capture=summary['capture_Tc'], frozen_original_tail=rows, holds=holds,
                actual_steps_sha256=hashlib.sha256(path.read_bytes()).hexdigest())


def main():
    import proof_io
    parser = argparse.ArgumentParser()
    parser.add_argument('--packet', type=Path, required=True)
    parser.add_argument('--proof', type=Path, required=True)
    parser.add_argument('--tail', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    result = verify(proof_io.read_json(args.packet), proof_io.read_json(args.proof), proof_io.read_json(args.tail))
    proof_io.write_json(args.output, result)


if __name__ == '__main__': main()

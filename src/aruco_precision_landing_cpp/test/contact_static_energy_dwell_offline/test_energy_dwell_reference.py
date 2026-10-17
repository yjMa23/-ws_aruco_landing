"""从完整恢复的原实际输入独立验证连续ODE证书、原轨迹包络和损坏证据的拒绝。"""
import argparse
import copy
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import time
from fractions import Fraction
import numpy as np
from energy_dwell_reference import B, audit_candidate, calculate, rational


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(4194304), b''): digest.update(block)
    return digest.hexdigest()


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec); spec.loader.exec_module(module)
    return module


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--data', type=Path, required=True); parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(); assert not args.output.exists()
    zero = B(0).root(); assert zero.lo == zero.hi == 0
    receipt = json.loads((args.data/'restore_receipt.json').read_text())
    assert receipt['all_files_actually_written_fsynced_reread'] and receipt['full_dataset_simultaneously_restored'] and receipt['files'] == 10
    frozen = json.loads((args.data/'frozen_inputs.json').read_text()); prereg = json.loads((args.data/'preregistration.json').read_text())
    assert sha(args.data/'frozen_inputs.json') == prereg['frozen_inputs']['sha256']
    assert sha(args.data/'model_theory.md') == prereg['theory']['sha256'] and sha(args.data/'original_build_preregistration.md') == prereg['build']['sha256']
    parent = json.loads(Path(frozen['parent_index']['path']).read_text()); assert sha(frozen['parent_index']['path']) == frozen['parent_index']['sha256']
    here = Path(__file__).resolve().parent
    physics = load('original_post_math', here.parent/'contact_postcapture_offline/test_postcapture_reference.py')
    original_reader = here.parent/'contact_actual_contact_offline/test_actual_contact_reference.py'
    for source in [Path(physics.__file__), original_reader]:
        manifest = json.loads(Path(parent['qualified_source']['path']).read_text())
        assert sha(source) == next(v['sha256'] for v in manifest['files'] if v['path'] == str(source))
    primary = [json.loads(line) for line in (args.data/'primary_certificates.jsonl').read_text().splitlines()]
    assert (args.data/'primary_certificates.jsonl').read_bytes() == (args.data/'reproduced_certificates.jsonl').read_bytes()
    assert len(primary) == len(frozen['cases']) == 7
    results = []; full_steps = full_adoptions = checked_tail = 0
    for packet, candidate in zip(frozen['cases'], primary):
        assert packet['name'] == candidate['name']
        for source in packet['source_members']+[packet['source_manifest']]:
            assert sha(source['path']) == source['sha256'] and Path(source['path']).stat().st_size == source['bytes']
        source_manifest = json.loads(Path(packet['source_manifest']['path']).read_text())
        assert len(source_manifest['rows']) == 727
        case = Path(packet['source_case'])
        for item in source_manifest['rows']:
            p = case/item['name']; assert sha(p) == item['sha256'] and p.stat().st_size == item['bytes']
        steps = [json.loads(line) for line in (case/'method_3_scene_0_contact_steps.jsonl').open()]
        successful = [row for row in steps if row['ok']]
        tail = successful[-101:]; assert packet['frozen_original_tail'] == tail
        assert packet['state'] == tail[0]['x'] and packet['begin'] == tail[0]['a'] and packet['end'] == tail[-1]['b']
        controls = []
        for row in tail:
            if controls and controls[-1]['control'] == row['u'] and controls[-1]['end'] == row['a']: controls[-1]['end'] = row['b']
            else: controls.append(dict(begin=row['a'], end=row['b'], control=row['u']))
        assert controls == packet['holds']
        events = [json.loads(line) for line in (case/'method_3_scene_0_events.jsonl').open()]
        full_adoptions += sum(e['kind'] == 'ADOPT' for e in events); full_steps += len(successful)
        started = time.monotonic(); qualified, reason, bounds = audit_candidate(packet, candidate)
        elapsed = time.monotonic()-started
        numeric = []
        if qualified:
            assert packet['complete_original_end'] and packet['expected'] is True
            assert bounds['duration'].lo >= Fraction(1, 10)
            u, previous = np.array(tail[0]['u']), np.array(tail[0]['old'])
            start = physics.evaluate(np.array(packet['state']), u, previous, np.array(packet['physical']), np.array(packet['contact']), packet['motion'], packet['begin']-1000., True)
            assert physics.quiet_sample(start, True, np.array(packet['physical'])) is True
            for row in tail:
                assert row['pre_contacted'] and row['next_contacted'] and not row['first'] and row['u'][1:] == [0, 0, 0]
                # 只提取瞬时能量式，不把后续点冒充新的固定起始区间或新的控制试验。
                point = dict(packet, state=row['next'])
                _, _, point_bounds = calculate(point); energy = point_bounds['initial_energy']
                assert energy.hi <= bounds['energy_enclosure'].hi
                evaluation = {key: np.asarray(value) for key, value in row['eval'].items()}
                assert physics.quiet_sample(evaluation, True, np.array(packet['physical'])) is True
                assert rational(float(np.sum(evaluation['fn']))) >= bounds['total_force_lower'].lo
                assert rational(float(np.min(evaluation['fn']))) >= bounds['single_foot_force_lower'].lo
                assert rational(float(np.max(abs(evaluation['rho'][:, 2])))) <= bounds['gap_absolute_enclosure'].hi
                assert rational(float(np.linalg.norm(evaluation['vrel'], axis=1).max())) <= bounds['foot_velocity_enclosure'].hi
                assert rational(float(np.linalg.norm(evaluation['eR']))) <= bounds['attitude_enclosure'].hi
                assert rational(float(np.linalg.norm(evaluation['ew']))) <= bounds['omega_enclosure'].hi
                numeric.append(dict(time=row['b'],instantaneous_energy_upper=energy.exact()))
            checked_tail += len(tail)
        elif packet['expected'] is False:
            assert not qualified
        results.append(dict(name=packet['name'],qualified=qualified,reason=reason,independent_seconds=elapsed,
                            exact_fraction_bounds={name: value.exact() for name, value in bounds.items()}, numeric_original_points=numeric))
        print('EXACT_ODE_CERTIFICATE', packet['name'], qualified, reason, len(bounds), flush=True)
    assert [r['name'] for r in results if r['qualified']] == ['normal_actual', 'normal_reproduced']
    # 非法候选/数据必须拒绝；保留原interval/物理窗口，不以重选改善结果。
    rejected = []
    for fault in ['energy_cap', 'force', 'duration', 'changed_state', 'changed_control', 'missing_contact_history']:
        packet, candidate = copy.deepcopy(frozen['cases'][0]), copy.deepcopy(primary[0])
        if fault == 'energy_cap': candidate['bounds']['energy_cap']['hi'] *= .99
        elif fault == 'force': candidate['bounds']['total_force_lower']['lo'] = .09
        elif fault == 'duration': candidate['bounds']['duration']['lo'] = .1011
        elif fault == 'changed_state': packet['state'][5] = .02
        elif fault == 'changed_control': packet['holds'][0]['control'][0] += .1
        else: packet['frozen_original_tail'][0]['pre_contacted'] = False
        try: audit_candidate(packet, candidate)
        except AssertionError: rejected.append(fault)
        else: raise AssertionError('failed to reject '+fault)
    assert checked_tail == 202
    output = dict(pass_=True,cases=results,exact_zero_sqrt_checked=True,rejected_corruptions=rejected,full_parent_actual_steps_rehashed=full_steps,
                  full_parent_ADOPT_records_rehashed=full_adoptions,original_tail_points_checked=checked_tail,
                  parent_full_13D_replay_reused_by_exact_source_and_data_identity=True,
                  reference_sha256=sha(here/'energy_dwell_reference.py'),reader_sha256=sha(Path(__file__)),
                  original_RHS_sha256=sha(here.parent/'contact_postcapture_offline/contact_postcapture_evaluator.cpp'),
                  conditional_continuous_ODE_dwell_qualified=True,full_5m_exact_ODE_proven=False,observed_initial_ball_proven=False,
                  model_mismatch_qualified=False,unseen_controller=False,full_upstream_timing_qualified=False,landing_success=None,GOAL='ACTIVE')
    args.output.write_text(json.dumps(output,indent=2)+'\n');print(json.dumps({k:v for k,v in output.items() if k != 'cases'}))


if __name__ == '__main__': main()

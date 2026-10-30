"""同次真实成员绑定、完整请求/结果及observed suffix的正反例。"""
import copy
import json
from pathlib import Path
import tempfile
import unittest

import evaluate_full_static as full


class FullEvidenceTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir='/home/j')
        self.addCleanup(self.temp.cleanup)
        self.case = Path(self.temp.name)

    def test_request_without_result_never_becomes_zero_calls(self):
        (self.case/'method_3_scene_0_tick_4_attempt_0_request.json').write_text('{}\n')
        with self.assertRaises(full.Rejected): full.request_result_pairs(self.case)

    def test_orphan_result_rejected(self):
        (self.case/'method_3_scene_0_tick_4_attempt_0_result.json').write_text('{}\n')
        with self.assertRaises(full.Rejected): full.request_result_pairs(self.case)

    def test_outer_request_is_explicitly_distinct_from_actual_solver_call(self):
        for name in ['outer_request', 'attempt_0_request', 'attempt_0_result']:
            (self.case/('method_3_scene_0_tick_4_'+name+'.json')).write_text('{}\n')
        pairs, outer = full.request_result_pairs(self.case)
        self.assertEqual(len(pairs), 1)
        self.assertEqual(len(outer), 1)

    def test_real_file_identity_changes_when_one_request_changes(self):
        (self.case/'command.json').write_text('{}\n')
        path = self.case/'method_3_scene_0_tick_4_attempt_0_request.json'
        path.write_text('{}\n')
        first = full.case_identity(self.case, required=False)
        path.write_text('{"changed":true}\n')
        second = full.case_identity(self.case, required=False)
        self.assertNotEqual(first['case_identity'], second['case_identity'])
        with self.assertRaises(full.Rejected): full.require_same_identity(first['case_identity'], second)

    def test_forged_restore_flags_do_not_satisfy_member_identity(self):
        (self.case/'restore_receipt.json').write_text(json.dumps(dict(
            all_files_actually_written_fsynced_reread=True, full_dataset_simultaneously_restored=True)))
        with self.assertRaises(full.Rejected): full.case_identity(self.case)

    def test_nonfinite_json_is_rejected(self):
        (self.case/'bad.json').write_text('{"v":NaN}\n')
        with self.assertRaises(full.Rejected): full.read(self.case/'bad.json')

    def test_boolean_positive_report_cannot_override_upstream_failure(self):
        stages = {name:dict(status='PASS') for name in ['source', 'nmpc', 'capture', 'physical', 'continuous']}
        stages['upstream'] = dict(status='FAIL', reason='GTEST_FAILURE')
        result = full.combine('a'*64, stages)
        self.assertFalse(result['offline_static_functional_pass'])
        self.assertFalse(result['full_offline_goal_pass'])

    def test_all_functional_mathematics_pass_still_does_not_claim_strict_or_research_goal(self):
        stages = {name:dict(status='PASS', case_identity='a'*64)
                  for name in ['source', 'nmpc', 'capture', 'physical', 'continuous', 'upstream']}
        result = full.combine('a'*64, stages)
        self.assertTrue(result['offline_static_functional_pass'])
        self.assertFalse(result['strict_timing_run_complete'])
        self.assertFalse(result['full_offline_goal_pass'])

    def test_a_late_identity_failure_cannot_leave_six_old_passes_qualified(self):
        stages = {name:dict(status='PASS', case_identity='a'*64)
                  for name in ['source', 'nmpc', 'capture', 'physical', 'continuous', 'upstream']}
        stages['identity'] = dict(status='FAIL', case_identity='a'*64)
        self.assertFalse(full.combine('a'*64, stages)['offline_static_functional_pass'])

    def test_output_summary_is_excluded_from_immutable_input_identity(self):
        (self.case/'command.json').write_text('{}\n')
        first = full.case_identity(self.case, required=False)
        (self.case/'run_summary.json').write_text('{"evaluation":true}\n')
        (self.case/'acceptance_case_identity.json').write_text('{}\n')
        self.assertEqual(full.case_identity(self.case, required=False), first)

    def test_missing_raw_case_returns_a_rejected_evaluation(self):
        result = full.evaluate(self.case)
        self.assertFalse(result['offline_static_functional_pass'])
        self.assertEqual(result['stages']['identity']['status'], 'FAIL')

    def test_actual_step_producer_is_bound_to_the_adoption_chain(self):
        data = dict(initial_control=[14.715, 0, 0, 0], initial_previous=[14.715, 0, 0, 0],
                    initial_adoption=1, initial_cache_time=999.996)
        events = [dict(kind='ADOPT', time=1000., sequence=2, producer='NATIVE_POSITION',
                       previous=data['initial_control'], u=[14.7, 0, 0, 0]),
                  dict(kind='ACTUAL_HOLD_BEGIN', stage=1, time=1000., end=1000.05,
                       adoption=2, cache_time=1000., u=[14.7, 0, 0, 0], previous=data['initial_control']),
                  dict(kind='ACTUAL_HOLD_END', stage=1, time=1000.05, adoption=2)]
        stages, adopted = full.actual_command_stages(data, events)
        self.assertEqual(stages[1]['producer'], 'NATIVE_POSITION')
        full.require_hold_identity(dict(adoption=2, cache_time=1000., producer='NATIVE_POSITION'), stages[1])
        with self.assertRaises(full.Rejected):
            full.require_hold_identity(dict(adoption=2, cache_time=1000., producer='TERMINAL'), stages[1])

    def test_declared_solver_call_requires_both_original_export_members(self):
        plan = dict(kind='PLAN', time=1000., cycle=0, attempts=1)
        record = dict(kind='SEARCH_ACCOUNTING', time=1000., attempted_times=[1001.],
                      endpoints=[dict(time=1001., status=5, solver=True, classification='TRIED')])
        path = self.case/'method_3_scene_0_tick_0_attempt_0_request.json'
        request = dict(request_time_s=1000., fixed_terminal_time_s=1001.)
        with self.assertRaises(full.Rejected): full.audit_solver_exports(self.case, [plan, record], {})
        path.write_text('{}\n')
        result = path.with_name(path.name.replace('_request', '_result')); result.write_text('{}\n')
        report = full.audit_solver_exports(self.case, [plan, record], {path.name:(request, dict(solver_called=True))})
        self.assertEqual(report['declared_solver_calls'], 1)
        with self.assertRaises(full.Rejected):
            full.audit_solver_exports(self.case, [plan, record], {path.name:(request, dict(solver_called=False))})

    def test_nonzero_or_terminated_proof_worker_is_an_upstream_failure(self):
        for change in [dict(proof_worker_exit_code=1), dict(process_terminated=True),
                       dict(proof_worker_terminated=True), dict(proof_worker_exit_code=None)]:
            result = dict(exit_code=0, proof_worker_exit_code=0, process_terminated=False,
                          proof_worker_terminated=False)
            result.update(change)
            with self.subTest(change=change), self.assertRaisesRegex(full.Rejected, 'ORIGINAL_PROOF_WORKER_OR_PROCESS_NOT_CLEANLY_SEALED'):
                full.verify_upstream(self.case, {}, result, {})

    def test_frozen_physical_contact_and_attitude_cannot_be_replaced_consistently(self):
        case = full.ROOT/'build/contact_observed_static_20261028/diagnostic_3'
        if not (case/'command.json').is_file(): self.skipTest('原实际前缀未保留')
        data, command = full.read(case/(full.NAME+'_contact_input.json')), full.read(case/'command.json')
        full.check_original_contract(data, command)
        for name, index in [('physical', 5), ('contact', 1), ('initial', 7), ('initial', 10)]:
            changed = copy.deepcopy(data); changed[name][index] += .00001
            with self.subTest(name=name, index=index), self.assertRaises(full.Rejected):
                full.check_original_contract(changed, command)


class ObservedBindingTest(unittest.TestCase):
    def setUp(self):
        self.receipt = dict(epoch=7, sequence=4, origin_s=1000., observation_time_s=1000.,
            trusted_horizon_s=1., artifact_sha256='a'*64, world_mean_pva=[[0., .01, 0.]]*6,
            forecast=[dict(tau=k/200., p=[.01*k, .02, .03], v=[.01, -.02, .03],
                           q_wxyz=[0., 1., 0., 0.], omega_ned=[.02, .03, -.01],
                           a=[0., 0., 0.], alpha_ned=[0., 0., 0.], balls=[.001]*4)
                      for k in range(201)])
        self.event = dict(time=1000.02, source_origin=1000., source_sequence=5,
            source_point=4, source_time=1000.02, confirmed=True, deck_p=[.04, .02, .03],
            deck_v=[.01, -.02, .03], deck_q=[0., 1., 0., 0.], deck_omega=[.02, -.03, .01])

    def test_ack_point_four_preserves_nonzero_observed_motion_and_original_age(self):
        result = full.bind_feedback(self.event, self.receipt, first=True, capture=1000.)
        self.assertEqual(result['original_origin'], 1000.)
        self.assertEqual(result['point'], 4)
        self.assertEqual(result['deck_v'], [.01, -.02, .03])

    def test_rewriting_ack_to_age_zero_or_wrong_suffix_rejected(self):
        for key, value in [('source_origin', 1000.02), ('source_point', 0), ('deck_v', [0, 0, 0])]:
            with self.subTest(key=key):
                event = copy.deepcopy(self.event); event[key] = value
                with self.assertRaises((full.Rejected, AssertionError)):
                    full.bind_feedback(event, self.receipt, first=True, capture=1000.)


class OriginalSolverMathTest(unittest.TestCase):
    def test_saved_success_recomputes_full_canonical_kkt_without_optimizer(self):
        fixture = full.ROOT/'build/contact_normal_slew_mpc_20261016/reproduced_actual'
        requests = sorted(fixture.glob('*_accepted_request.json'))
        if not requests: self.skipTest('原完整物理fixture未在本checkout恢复')
        request = requests[0]; result = request.with_name(request.name.replace('_request', '_result'))
        req, solved = full.read(request)['request'], full.read(result)
        audit = full.audit_solver_mathematics(req, solved)
        self.assertTrue(audit['pass_'])
        self.assertLessEqual(audit['maximum_independent_kkt'], 1e-7)
        forged = copy.deepcopy(solved)
        forged['attempts'][-1]['final_iterate']['pi'][0][0] += 1e-3
        with self.assertRaises((full.Rejected, AssertionError)):
            full.audit_solver_mathematics(req, forged)

    def test_original_candidate_reconstructs_all_continuous_ball_constraints(self):
        fixture = full.ROOT/'build/contact_normal_slew_mpc_20261016/reproduced_actual'
        paths = sorted(fixture.glob('*_accepted_request.json'))
        if not paths: self.skipTest('原完整物理fixture未在本checkout恢复')
        request = paths[0]; req = full.read(request)['request']
        solved = full.read(request.with_name(request.name.replace('_request', '_result')))
        tick = int(request.name.split('_tick_')[1].split('_')[0])
        original = full.read(fixture/f'common_scene_0_tick_{tick}.json')
        forecast = [dict(tau=k/200., p=row[2:5], v=row[5:8], q_wxyz=row[8:12],
                         omega_ned=row[12:15], balls=row[15:19]) for k, row in enumerate(original['points'])]
        receipt = dict(origin_s=original['origin'], trusted_horizon_s=1., forecast=forecast,
                       deck_motion=dict(speed_mps=0., acceleration_mps2=0., angular_speed_radps=0., angular_acceleration_radps2=0.))
        result = full.audit_rollout(req, solved['candidate'], receipt)
        self.assertTrue(result['pass_'])
        self.assertEqual(len(result['path_lower']), 39)
        self.assertEqual(len(result['terminal_lower']), 42)
        self.assertEqual(len(result['cells']), req['active_steps']*10)
        receipt['forecast'][-1]['balls'][0] = .1
        for point in receipt['forecast']: point['balls'] = [.1]*4
        with self.assertRaises(full.Rejected): full.audit_rollout(req, solved['candidate'], receipt)


if __name__ == '__main__': unittest.main()

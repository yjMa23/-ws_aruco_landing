"""同次真实成员绑定、完整请求/结果及observed suffix的正反例。"""
import copy
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import evaluate_full_static as full


class TerminalReleasePolicyTest(unittest.TestCase):
    def test_added_last_hold_bound_is_required_for_every_actual_attempt(self):
        physical=[1.5,9.81]+[0.]*31;weight=physical[0]*physical[1]
        request=dict(active_steps=2,physical33=physical)
        rows=[[0.]*39 for _ in range(2)];rows[-1][21]=1.-weight/30.
        result=dict(attempts=[dict(constraint_lower_bounds=dict(path=rows))],candidate=dict(u=[[10.,0,0,0],[weight,0,0,0]]))
        full.audit_terminal_thrust_release(request,result)
        for change in ['missing','no_attempt','weaker','unbounded','too_much_thrust']:
            value=copy.deepcopy(result)
            if change=='missing':value['attempts'][0].pop('constraint_lower_bounds')
            elif change=='no_attempt':value['attempts']=[]
            elif change=='weaker':value['attempts'][0]['constraint_lower_bounds']['path'][-1][21]-=.001
            elif change=='unbounded':value['attempts'][0]['constraint_lower_bounds']['path'][-1][21]=float('inf')
            else:value['candidate']['u'][-1][0]+=.001
            with self.subTest(change=change),self.assertRaises(full.Rejected):
                full.audit_terminal_thrust_release(request,value)

    def test_unknown_or_mismatched_saved_handover_policy_is_rejected(self):
        policy='observed_terminal_thrust_release_v1'
        self.assertEqual(full.terminal_handover_policy_data({},dict(terminal_handover_policy=policy))['terminal_handover_policy'],policy)
        with self.assertRaises(full.Rejected):full.terminal_handover_policy_data({},dict(terminal_handover_policy='unknown'))
        with self.assertRaises(full.Rejected):full.terminal_handover_policy_data(dict(terminal_handover_policy=policy),{})


class ContinuousProofPolicyTest(unittest.TestCase):
    release = 'observed_terminal_thrust_release_v1'
    refinement = dict(end_offsets_s=['3/500', '1/125', '2/125', '11/500'], maximum_step_s='1/40000',
                      zero_force_midpoint_start_offset_s='1/125', affine_recontact_after_capture_s='2/5')

    def evaluate_policy(self, policy, supplied=None, *, trajectory_verified=False):
        # Drive the real evaluator and its saved policy gates without running the
        # unrelated long Source, dynamics, or continuous-kernel workloads.
        case = full.HERE
        tc, identity = 1025., 'a'*64
        packet = dict(case_identity=identity, actual_control=[14.715, 0., 0., 0.])
        tail = dict(case_identity=identity, time_radius=1e-10)
        mission = dict(forecast_continuity_policy='certified_forecast_continuity_v1',
                       entry_information_policy='observed_entry_information_v1')
        if policy is not None:
            mission['terminal_handover_policy'] = policy
        files = {
            'command.json': {}, 'run_summary.json': {},
            full.NAME+'_contact_input.json': dict(physical=[], contact=[], motion={}, time_origin=1000.),
            full.NAME+'_contact_summary.json': dict(capture_Tc=tc, stop='POSTCAPTURE_SURROGATE_COMPLETE'),
            full.NAME+'_summary.json': mission, 'runner_result.json': dict(source_request_count=0),
        }
        generated = dict(full_model_trajectory_enclosure_proven=False)
        passed = dict(status='PASS')
        physics = dict(sampled_physical_contract_accepted=True)
        kernel_result = dict(path=full.np.zeros(1), terminal=full.np.zeros(1), rho=full.np.zeros((4, 3)))
        with (
            patch.multiple(full,
                case_identity=lambda _: dict(case_identity=identity),
                persist_identity=lambda *_: None,
                read=lambda path: files[path.name],
                records=lambda _: [],
                check_original_contract=lambda *_: None,
                verify_sources=lambda *_: ({}, passed.copy()),
                verify_proposed_approach=lambda *_: passed.copy(),
                verify_upstream=lambda *_: passed.copy(),
                causal_controls=lambda *_: ({}, {}, {}, []),
                replay_physics=lambda *_: (physics, {}, {tc: packet['actual_control']}),
                check_sensor_frames=lambda *_: {},
                verify_nmpc=lambda *_: passed.copy(),
                at_state=lambda *_: []),
            patch.object(full.source_usage_audit, 'audit_source_usage', return_value=dict(passed, uses=[])),
            patch.object(full.ref, 'evaluate', return_value=kernel_result),
            patch.object(full.continuous, 'packet_from_case', return_value=packet) as actual_packet,
            patch.object(full.defect, 'trajectory', return_value=generated) as proof,
            patch.object(full.dwell, 'tail_from_case', return_value=tail),
            patch.object(full.dwell, 'verify', return_value=dict(continuous_dwell_pass=False,
                full_model_trajectory_enclosure_proven=trajectory_verified)) as dwell,
        ):
            result = full.evaluate(case, trajectory_proof=supplied)
            actual_packet.assert_called_once_with(case, identity)
        return result, proof, dwell, packet, generated, tail

    def test_first_contact_window_requires_the_independently_verified_trajectory(self):
        event = dict(time=full.continuous.I(full.F('1025.4')).exact())
        candidate = dict(full_model_trajectory_enclosure_proven=True, events=[event])
        for verified in (False, True):
            with self.subTest(verified=verified):
                result, _, _, _, _, _ = self.evaluate_policy(None, supplied=candidate, trajectory_verified=verified)
                self.assertEqual(result['stages']['physical']['first_contact_window_pass'], verified)
                self.assertEqual(result['stages']['physical']['status'], 'PASS' if verified else 'FAIL')
                self.assertEqual(result['stages']['continuous']['status'], 'FAIL')
                self.assertEqual('trajectory_proof' in result['stages']['continuous'], verified)

    def test_original_policy_preserves_default_trajectory_call(self):
        _, proof, dwell, packet, generated, tail = self.evaluate_policy(None)
        proof.assert_called_once_with(packet)
        dwell.assert_called_once_with(packet, generated, tail)

    def test_original_policy_rejects_external_refinement_before_dwell(self):
        candidate = dict(full_model_trajectory_enclosure_proven=False, contact_refinement=self.refinement)
        result, proof, dwell, _, _, _ = self.evaluate_policy(None, supplied=candidate)
        proof.assert_not_called()
        dwell.assert_not_called()
        self.assertEqual(result['stages']['continuous']['reason'],
                         'EXTERNAL_CONTINUOUS_PROOF_REFINEMENT_MISMATCH')

    def test_saved_release_policy_selects_measured_refinement_and_zero_force_basis(self):
        _, proof, dwell, packet, generated, tail = self.evaluate_policy(self.release)
        proof.assert_called_once_with(packet, contact_refinement=self.refinement)
        dwell.assert_called_once_with(packet, generated, tail)

    def test_released_external_proof_requires_exact_refinement_before_dwell(self):
        missing_basis = {key: value for key, value in self.refinement.items()
                         if key != 'zero_force_midpoint_start_offset_s'}
        inactive_basis = dict(self.refinement, zero_force_midpoint_start_offset_s='11/500')
        missing_transport = {key: value for key, value in self.refinement.items()
                             if key != 'affine_recontact_after_capture_s'}
        for refinement in (None, missing_basis, inactive_basis, missing_transport, self.refinement):
            candidate = dict(full_model_trajectory_enclosure_proven=False)
            if refinement is not None:
                candidate['contact_refinement'] = refinement
            with self.subTest(refinement=refinement):
                result, proof, dwell, packet, _, tail = self.evaluate_policy(self.release, supplied=candidate)
                proof.assert_not_called()
                if refinement == self.refinement:
                    dwell.assert_called_once_with(packet, candidate, tail)
                else:
                    dwell.assert_not_called()
                    self.assertEqual(result['stages']['continuous']['reason'],
                                     'EXTERNAL_CONTINUOUS_PROOF_REFINEMENT_MISMATCH')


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
                  for name in ['source', 'nmpc', 'capture', 'physical', 'continuous', 'upstream', 'proposed_approach', 'source_usage']}
        result = full.combine('a'*64, stages)
        self.assertTrue(result['offline_static_functional_pass'])
        self.assertFalse(result['strict_timing_run_complete'])
        self.assertFalse(result['full_offline_goal_pass'])

    def test_a_late_identity_failure_cannot_leave_six_old_passes_qualified(self):
        stages = {name:dict(status='PASS', case_identity='a'*64)
                  for name in ['source', 'nmpc', 'capture', 'physical', 'continuous', 'upstream', 'proposed_approach', 'source_usage']}
        stages['identity'] = dict(status='FAIL', case_identity='a'*64)
        self.assertFalse(full.combine('a'*64, stages)['offline_static_functional_pass'])

    def test_original_stages_without_actual_source_use_cannot_pass_new_version(self):
        stages = {name:dict(status='PASS',case_identity='a'*64)
                  for name in ['source','nmpc','capture','physical','continuous','upstream','proposed_approach']}
        self.assertFalse(full.combine('a'*64,stages)['offline_static_functional_pass'])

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


class RecoveryActorEvidenceTest(unittest.TestCase):
    """Recovery actor evidence only; no Source, native qualification or landing verdict."""
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.case = Path(self.temp.name)
        previous = [14.715, .05, 0., 0.]
        requested = [30., 1.5, 0., 0.]
        governed = full.actual.governed(previous, requested, .03).tolist()
        self.data = dict(initial_control=previous, initial_previous=previous,
                         initial_adoption=1, initial_cache_time=999.996)
        self.summary = dict(capture_Tc=-1.)
        self.events = [
            dict(kind='POSITION_ACTUATOR_CONTROL', time=1000., hold_s=.02, confirmed=True,
                 previous=previous, requested=previous, governed=previous),
            dict(kind='ADOPT', time=1000., sequence=2, producer='NATIVE_POSITION', previous=previous, u=previous),
            dict(kind='PLAN', time=1000., state=2, owner=6, new_command=None),
            dict(kind='RECOVERY_REQUEST', time=1000.002, cache_time=1000.),
        ]
        for stage, (start, end) in enumerate([(1000., 1000.002), (1000.002, 1000.01), (1000.01, 1000.02)], 1):
            self.events.extend([
                dict(kind='ACTUAL_HOLD_BEGIN', stage=stage, time=start, end=end,
                     adoption=2, cache_time=1000., u=previous, previous=previous),
                dict(kind='ACTUAL_HOLD_END', stage=stage, time=end, adoption=2)])
            if stage == 2:
                self.events.append(dict(kind='POSITION_FEEDBACK', time=end, confirmed=True))
        self.events.extend([
            dict(kind='RECOVERY_CONTROL', time=1000.02, hold_s=.03, feedback_confirmed=True,
                 previous=previous, native_requested=requested, governed=governed),
            dict(kind='ADOPT', time=1000.02, sequence=3, producer='RECOVERY_GOVERNOR',
                 previous=previous, u=governed)])
        (self.case/(full.NAME+'_native.csv')).write_text(
            'time,dt,reset,T,wx,wy,wz\n1000.02,0.03,1,30,1.5,0,0\n')

    def audit(self, events=None):
        return full.causal_controls(self.case, self.data, self.summary,
                                    self.events if events is None else events, {})

    def test_confirmed_recovery_native_actor_governor_and_adoption_are_bound(self):
        stages, measured, report, adopted = self.audit()
        self.assertEqual(report['actual_adoptions'], {'NATIVE_POSITION': 1, 'RECOVERY_GOVERNOR': 1})
        self.assertEqual((len(stages), len(adopted)), (3, 2))
        self.assertFalse(measured)
        self.assertLess(self.events[-1]['u'][1], .14)

    def test_recovery_evidence_cannot_be_missing_changed_or_forged(self):
        for change in ['missing_actor', 'missing_feedback', 'wrong_time', 'wrong_request', 'wrong_control',
                       'duplicate_request', 'duplicate_feedback', 'forged_producer']:
            with self.subTest(change=change):
                events = copy.deepcopy(self.events)
                actor = events[-2]
                if change == 'missing_actor': events.remove(actor)
                elif change == 'missing_feedback': events = [e for e in events if e['kind'] != 'POSITION_FEEDBACK']
                elif change == 'wrong_time': actor['time'] += .001
                elif change == 'wrong_request': actor['native_requested'][0] = 29.
                elif change == 'wrong_control': events[-1]['u'][0] += .001
                elif change in ('duplicate_request', 'duplicate_feedback'):
                    kind = 'RECOVERY_REQUEST' if change == 'duplicate_request' else 'POSITION_FEEDBACK'
                    index = next(i for i, event in enumerate(events) if event['kind'] == kind)
                    events.insert(index+1, copy.deepcopy(events[index]))
                else: events[1]['producer'] = 'RECOVERY_GOVERNOR'
                with self.assertRaises((full.Rejected, AssertionError)):
                    self.audit(events)

    def test_distinct_recovery_phases_keep_own_ack_across_hold_logs(self):
        # Hold records are not authority events: retain the original accepted
        # semantic PLAN -> request -> feedback -> actor order across those logs.
        request = next(event for event in self.events if event['kind'] == 'RECOVERY_REQUEST')
        self.events.remove(request)
        index = next(i for i, event in enumerate(self.events) if event['kind'] == 'POSITION_FEEDBACK')
        self.events.insert(index, request)
        previous, cache = self.data['initial_control'], self.events[-1]['u']
        start = 1000.05
        self.events.extend([
            dict(kind='ACTUAL_HOLD_BEGIN', stage=4, time=1000.02, end=start,
                 adoption=3, cache_time=1000.02, u=cache, previous=previous),
            dict(kind='ACTUAL_HOLD_END', stage=4, time=start, adoption=3),
            dict(kind='PLAN', time=start, state=2, owner=6, new_command=None),
            dict(kind='RECOVERY_REQUEST', time=start+.002, cache_time=1000.02)])
        for stage, (a, b) in enumerate([(start, start+.002), (start+.002, start+.010),
                                        (start+.010, start+.020)], 5):
            self.events.extend([
                dict(kind='ACTUAL_HOLD_BEGIN', stage=stage, time=a, end=b,
                     adoption=3, cache_time=1000.02, u=cache, previous=cache),
                dict(kind='ACTUAL_HOLD_END', stage=stage, time=b, adoption=3)])
            if stage == 6:
                self.events.append(dict(kind='POSITION_FEEDBACK', time=b, confirmed=True))
        now, raw = start+.020, [30., 1.5, 0., 0.]
        governed = full.actual.governed(cache, raw, .03).tolist()
        self.events.extend([
            dict(kind='RECOVERY_CONTROL', time=now, hold_s=.03, feedback_confirmed=True,
                 previous=cache, native_requested=raw, governed=governed),
            dict(kind='ADOPT', time=now, sequence=4, producer='RECOVERY_GOVERNOR', previous=cache, u=governed)])
        path = self.case/(full.NAME+'_native.csv')
        path.write_text(path.read_text()+format(now, '.17g')+',0.03,1,30,1.5,0,0\n')
        self.assertEqual(self.audit()[2]['actual_adoptions'], {'NATIVE_POSITION': 1, 'RECOVERY_GOVERNOR': 2})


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

    def test_first_ack_uses_old_absolute_suffix_without_rebasing(self):
        event = dict(self.event,time=1000.07,source_point=14,source_time=1000.07,deck_p=[.14,.02,.03])
        use = dict(phase='POSTCAPTURE',initial_dense_index=14,packet_sequence=5,time=1000.07)
        result = full.bind_feedback(event,self.receipt,first=True,capture=1000.05,source_use=use)
        self.assertEqual((result['original_origin'],result['point']),(1000.,14))
        with self.assertRaises(full.Rejected):
            full.bind_feedback(event,self.receipt,first=True,capture=1000.05,
                               source_use=dict(use,initial_dense_index=4))

    def audit_observed_hold(self, ends):
        capture = 1000.
        start, hold = self.event['time'], .03
        physical = [1.5, 9.81]
        old = [14.715, 0., 0., 0.]
        cache = [physical[0]*physical[1]-.1, 0., 0., 0.]
        measured = [0.]*6 + [1., 0., 0., 0.] + [0.]*3
        self.receipt.update(proof_prefix_sha256='b'*64, deck_motion=dict(
            speed_mps=0., acceleration_mps2=0., angular_speed_radps=0., angular_acceleration_radps2=0.))
        identity = {key:self.receipt[key] for key in ('epoch','sequence','origin_s','observation_time_s',
            'world_mean_pva','proof_prefix_sha256','artifact_sha256')}
        source_identity = dict(identity, packet=full.receipt_packet_identity(self.receipt), continuous_reference=identity)
        data = dict(physical=physical, initial_control=old, initial_previous=old,
                    initial_adoption=1, initial_cache_time=capture)
        events = [dict(kind='PLAN',time=capture,new_command=old),
                  dict(kind='ADOPT',time=capture,sequence=2,producer='TERMINAL',previous=old,u=old),
                  dict(kind='ACTUAL_HOLD_BEGIN',stage=1,time=capture,end=start,adoption=2,
                       cache_time=capture,u=old,previous=old),
                  dict(kind='ACTUAL_HOLD_END',stage=1,time=start,adoption=2),
                  dict(kind='POSTCAPTURE_POSITION_ACK',time=start,capture_Tc=capture,fixed_end=capture+1.,owner=1),
                  dict(kind='OBSERVED_NORMAL_SLEW_MPC',time=start,capture=capture,hold=hold,physical=physical,
                       state=measured[:10],omega=measured[10:],previous=old,source_identity=source_identity,
                       mode='PRELOAD',requested=cache,governed=cache,raw_plan=cache[:1],target=capture+.15,selected_foot=0,
                       window=[dict(N=n,target=capture+.05*n) for n in range(3,19)]),
                  dict(self.event,kind='POSTCAPTURE_FEEDBACK_CONTROL',hold_s=hold,measured=measured,
                       previous=old,requested=cache,governed=cache),
                  dict(kind='ADOPT',time=start,sequence=3,producer='POSTCAPTURE_NORMAL_FEEDBACK',previous=old,u=cache)]
        previous, now = old, start
        for stage,end in enumerate(ends,2):
            events.extend([dict(kind='ACTUAL_HOLD_BEGIN',stage=stage,time=now,end=end,adoption=3,
                                cache_time=start,u=cache,previous=previous),
                           dict(kind='ACTUAL_HOLD_END',stage=stage,time=end,adoption=3)])
            previous, now = cache, end
        summary = dict(capture_Tc=capture,end_time=now,continuation_commands=1)
        # Keep the clock, Source and adoption chain real while isolating this reader from the QP audit.
        with patch.object(full,'load') as load:
            load.return_value.audit_evidence.return_value = dict(pass_=True)
            return full.causal_controls(Path('.'),data,summary,events,{self.event['source_sequence']:self.receipt})

    def test_actual_postcapture_hold_cannot_outlast_its_adopted_feedback(self):
        for ends in ([1001.], [1000.04,1001.]):
            with self.subTest(ends=ends), self.assertRaisesRegex(full.Rejected,'POSTCAPTURE_HOLD_OUTSIDE_ADOPTED_FEEDBACK'):
                self.audit_observed_hold(ends)

    def test_actual_postcapture_hold_can_be_subdivided_within_its_feedback(self):
        with self.assertRaisesRegex(full.Rejected,'FIXED_ORIGINAL_END_NOT_REACHED'):
            self.audit_observed_hold([1000.035,1000.05])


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


class CertifiedSourceRequestTest(unittest.TestCase):
    """Only an independently bound original Source suffix can supply later NMPC calls."""
    def setUp(self):
        self.data = dict(epoch=7, time_origin=1000.)
        self.receipt = dict(epoch=7, sequence=100, origin_s=1005., trusted_horizon_s=1.)
        self.use = dict(phase='COMMIT', current_tick=102, source_tick=100,
                        packet_sequence=101, initial_coarse_index=2,
                        source_grid=dict(base_time_s=1000., source_tick=100, current_tick=102))
        self.request = dict(source_time_s=1005., epoch_origin_s=1005., evaluation_time_s=1005.,request_time_s=1005.1,
                            provenance='OFFLINE_OBSERVED_BOUNDED_CURRENT_P:7:100',
                            initial_node_index=2, observed_clock_grid=self.use['source_grid'])

    def test_original_old_source_and_actual_grid_are_bound(self):
        result = full.bind_nmpc_source(self.request, 102, self.data, {101:self.receipt}, self.use)
        self.assertIs(result, self.receipt)

    def test_current_publication_cannot_replace_used_old_certificate(self):
        current = dict(self.receipt, sequence=102, origin_s=1005.1)
        with self.assertRaises(full.Rejected):
            full.bind_nmpc_source(self.request, 102, self.data, {103:current}, self.use)

    def test_unbound_or_rewritten_grid_origin_and_suffix_are_rejected(self):
        for key, value in [('source_time_s',1005.1),('evaluation_time_s',1005.1),('initial_node_index',1),
                           ('observed_clock_grid',dict(self.use['source_grid'],source_tick=99)),
                           ('request_time_s',1005.1000000001)]:
            with self.subTest(key=key):
                request = copy.deepcopy(self.request); request[key] = value
                with self.assertRaises(full.Rejected):
                    full.bind_nmpc_source(request,102,self.data,{101:self.receipt},self.use)
        with self.assertRaises(full.Rejected):
            full.bind_nmpc_source(self.request,102,self.data,{101:self.receipt})
        request = dict(self.request);request.pop('evaluation_time_s')
        with self.assertRaises(full.Rejected):
            full.bind_nmpc_source(request,102,self.data,{101:self.receipt},self.use)

    def test_missing_new_policy_cannot_select_legacy_full_acceptance(self):
        with self.assertRaises(full.Rejected): full.continuity_policy_data(self.data,{})
        summary = dict(forecast_continuity_policy='certified_forecast_continuity_v1')
        self.assertEqual(full.continuity_policy_data(self.data,summary)['forecast_continuity_policy'],
                         summary['forecast_continuity_policy'])

    def test_certified_identity_changes_only_derived_age_limits(self):
        case = full.ROOT/'build/contact_observed_static_20261028/diagnostic_9/source/frame_400/receipt.json'
        if not case.is_file(): self.skipTest('原实际Source receipt未保留')
        receipt = full.read(case)
        legacy = full.receipt_packet_identity(receipt)
        certified = full.receipt_packet_identity(receipt,certified=True)
        self.assertEqual(certified['transport_age'],receipt['trusted_horizon_s'])
        self.assertEqual(certified['observation_age'],receipt['origin_s']+receipt['trusted_horizon_s']-receipt['observation_time_s'])
        for key in ('observation_age','transport_age'): certified[key] = legacy[key]
        self.assertEqual(certified,legacy)
        use = dict(packet_sequence=receipt['sequence']+1,origin_time=receipt['origin_s'],
                   publish_time=receipt['origin_s']+.1,receive_time=receipt['origin_s']+.11)
        delivered = full.receipt_packet_identity(receipt,certified=True,source_use=use)
        self.assertEqual((delivered['publish'],delivered['receive']),
                         (use['publish_time'],use['receive_time']))
        self.assertEqual(delivered['origin'],receipt['origin_s'])


if __name__ == '__main__': unittest.main()

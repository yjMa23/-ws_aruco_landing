"""模拟原证据的读者测试；从不运行 mission、求解器或实际 strict 任务。"""
import copy
from decimal import Decimal
import gzip
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

import evaluate_strict as strict


def save(path, value):
    path.write_text(json.dumps(value, allow_nan=False)+'\n')


def lines(path, values):
    path.write_text(''.join(json.dumps(v, allow_nan=False)+'\n' for v in values))


class StrictEvidenceTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir='/home/j')
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.case = self.root/'case'; self.case.mkdir()
        self.u = np.array([14.715, 0., 0., 0.])
        self.x = np.array([.04, -.025, -5., 0., 0., 0., 1., 0., 0., 0., 0., 0., 0.])
        self.x[6:10] = strict.full.ref.multiply(
            np.array([math.cos(.005/2), math.sin(.005/2), 0., 0.]),
            np.array([math.cos(-.007/2), 0., math.sin(-.007/2), 0.]))
        p = np.zeros(33); p[:5] = [1.5, 9.81, .03, .04, .05]
        p[8:11] = [.01, -.02, .03]
        p[17:29] = [.2, .15, .1, .2, -.15, .1, -.2, .15, .1, -.2, -.15, .1]
        p[29:33] = [.5, .5, .1, .001]
        self.data = dict(initial=self.x.tolist(), initial_control=self.u.tolist(),
            initial_previous=self.u.tolist(), initial_cache_time=999.996, initial_adoption=1,
            physical=p.tolist(), contact=[1000., 20., .5, .001, .02],
            motion=dict(mode=0, origin=[0., 0., 0.], translation=[0., 0., 0.],
                        heave=[0., 0., 0.], roll=[0., 0., 0.], pitch=[0., 0., 0.]),
            epoch=7, time_origin=1000., macro_dt=.001, force_bias_n=.1, continuation_s=1.)
        save(self.case/(strict.NAME+'_contact_input.json'), self.data)
        save(self.case/'native_parameters.json', dict(schema='COMPILED_PINNED_PX4_NATIVE_DEFAULTS_V1',
            thrust_scale_n=29.43, parameters={name:dict(default=float(np.float32(value)))
                for name,value in strict.full.NATIVE_DEFAULTS.items()}))
        self.rows = []; cumulative = np.zeros(13); state = self.x.copy()
        stamps = [1000.+i*.001 for i in range(61)]
        for a, b in zip(stamps, stamps[1:]):
            next_state = strict.full.ref.free_step(state, self.u, p, b-a)
            integral = strict.full.ref.pre_integral(state, next_state, self.u, self.u,
                p, np.array(self.data['contact']), self.data['motion'], a-1000., b-a)
            evaluation = strict.full.ref.evaluate(next_state, self.u, self.u,
                p, np.array(self.data['contact']), self.data['motion'], b-1000., False)
            row = dict(a=a, b=b, hold_stage=0, adoption=1, cache_time=999.996, producer='INITIAL_CACHE',
                before_rate_adoption=state.tolist(), ideal_jump_impulse=[0., 0., 0.], ideal_jump_work=0.,
                x=state.tolist(), u=self.u.tolist(), old=self.u.tolist(), ok=True, failure='',
                next=next_state.tolist(), pre_contacted=False, next_contacted=False, first=False,
                event_time=0., event_foot=-1, event_x=[0.]*13, pre_dt=b-a, exact_error=0.,
                post_dt=[], internal_rejected=0, max_local_ratio=0., integral=integral.tolist(),
                eval={k:v.tolist() if isinstance(v, np.ndarray) else v for k,v in evaluation.items()})
            self.rows.append(row); state = next_state; cumulative += integral
        lines(self.case/(strict.NAME+'_contact_steps.jsonl'), self.rows)
        exact = max(Decimal.from_float(b)-Decimal.from_float(a) for a,b in zip(stamps, stamps[1:]))
        summary = dict(end_time=stamps[-1], stop='COMPLETE_API_DEADLINE_REJECTED', actual_steps=60,
            capture_Tc=-1., first_contact=-1., original_window_inside=False, rebound=False,
            settled=False, settled_at=-1., continuation_commands=0, sampled_contact_acceptance=False,
            continuous_dwell_qualified=False, final=state.tolist(), integral=cumulative.tolist(),
            ideal_jump_impulse=[0., 0., 0.], ideal_jump_work=0.,
            continuous_dwell_upper_s=math.nextafter(float(exact), math.inf), continuous_dwell_excluded=True)
        save(self.case/(strict.NAME+'_contact_summary.json'), summary)
        (self.case/(strict.NAME+'_dwell_points.csv')).write_text('time_s,quiet\n'+
            ''.join(f'{t-1000.:.17g},0\n' for t in stamps))
        initial = self.snapshot(1000., self.x)
        final = self.snapshot(stamps[-1], state, wall=1000.061, stopped=True)
        self.final_state = state
        self.events = [dict(kind='STRICT_START', snapshot=initial, start_wall_time=1000.00001),
            dict(kind='LIVE_SOURCE_RESULT', time=1000., cycle=0, ready=False, failed=False,
                 compute_wallclock_s=.06, complete_source_through_output_s=.0605,
                 complete_source_output_model_time=1000.0606),
            dict(kind='STRICT_SOURCE_DEADLINE', time=stamps[-1], deadline=1000.05,
                 actual_previous_held=True, complete_source_wallclock_s=.0603),
            dict(kind='STRICT_FINISH', snapshot=final, reason=summary['stop'], finish_wall_time=1000.0611)]
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        arm = -p[8:11]
        self.frames = [dict(tick=0, origin=1000., ready=False, failed=False, reason='WARMUP',
            request_model_time=1000., request_wall_time=1000.0001,
            return_model_time=1000.0601, physics_return_time=stamps[-1],
            physics_sample_wall_time=1000.0602, physics_lag_s=1000.0602-stamps[-1],
            compute_wallclock_s=.06, zero_compute_delay_assumption=False, qualified_adoption=False,
            plant_state=self.x[:10].tolist(), actual_previous=self.u.tolist(),
            body_velocity_omega=[0., 0., 0.],
            body_position=(self.x[:3]+strict.full.ref.rotation(self.x[6:10])@arm).tolist(),
            body_velocity=[0., 0., 0.])]
        lines(self.case/'source_frames.jsonl', self.frames)
        lines(self.case/'source_timing.jsonl', [dict(tick=0, model_time=1000.,
            request_model_time=1000., request_wall_time=1000.0001,
            complete_source_return_model_time=1000.0604, step_wallclock_s=.06,
            source_construction_wallclock_s=.0001, complete_source_wallclock_s=.0603)])
        (self.case/'proof_results.jsonl').write_text('')
        (self.case/(strict.NAME+'_contact_cycle_timing.csv')).write_text(
            'cycle,now,whole_s,continuation,contacted,cpu_s,voluntary,involuntary,minor,major,through_cost_record_s\n'
            '0,1000,.061,0,0,.001,0,0,0,0,.0611\n')
        for suffix in ['_native.csv', '_steps.jsonl']:
            (self.case/(strict.NAME+suffix)).write_text('')
        save(self.case/(strict.NAME+'_summary.json'), dict(stop=summary['stop']))
        self.binary = self.root/'fixture.elf'; self.binary.write_bytes(b'fixture ELF identity\n')
        functional_case = self.root/'functional'; functional_case.mkdir()
        functional_input = functional_case/(strict.NAME+'_contact_input.json')
        save(functional_input, self.data)
        functional_members = [dict(name=functional_input.name, bytes=functional_input.stat().st_size,
                                   sha256=strict.full.sha(functional_input))]
        functional_identity = strict.full.continuous.digest(functional_members)
        proof = dict(schema='observed_static_full_trajectory_proof_v1', case_identity=functional_identity,
            packet_sha256='a'*64, full_model_trajectory_enclosure_proven=True,
            segments=[dict(fixture_only=True)])
        proof['proof_sha256'] = strict.full.continuous.digest(proof)
        self.functional_proof = functional_case/'functional_acceptance.trajectory.json.gz'
        self.functional_proof.write_bytes(gzip.compress(json.dumps(proof, allow_nan=False).encode(), mtime=0))
        reference = dict(path=str(self.functional_proof), bytes=self.functional_proof.stat().st_size,
            sha256=strict.full.sha(self.functional_proof), case_identity=functional_identity,
            proof_sha256=proof['proof_sha256'], complete_lossless_evidence=True)
        self.acceptance = functional_case/'functional_acceptance.json'
        save(self.acceptance, dict(case_identity=functional_identity, offline_static_functional_pass=True,
            stages=dict(continuous=dict(case_identity=functional_identity,
                continuous_packet_sha256=proof['packet_sha256'],
                continuous_proof_sha256=strict.full.continuous.digest(proof),
                trajectory_proof_reference=reference)),
            raw_case_identity_manifest=dict(case_identity=functional_identity, members=functional_members)))
        self.command = dict(argv=[str(self.binary), '--gtest_filter=ObservedStaticMission.Strict'],
            cwd=str(self.case), mode='strict', zero_compute_delay_assumption=False,
            environment={'CONTACT_OBSERVED_STATIC_MODE':'strict'}, binary_sha256=strict.full.sha(self.binary),
            functional_binary_sha256=strict.full.sha(self.binary), functional_case_identity=functional_identity,
            functional_acceptance_path=str(self.acceptance), functional_acceptance_sha256=strict.full.sha(self.acceptance),
            initial_com_ned_m=[.04, -.025, -5.], model_time_budget_s=30.,
            observation_seed=1100000001, sample_period_s=.05)
        save(self.case/'command.json', self.command)
        self.runner = dict(first_blocker=summary['stop'], stop=summary['stop'], model_time=stamps[-1],
            source_request_count=1, tick=0, zero_compute_delay_assumption=False,
            actual_strict_scheduler_executed=True, strict_command_applied_count=0,
            qualified_command_adopted_count=0, diagnostic_command_applied_count=0,
            terminal_commands=0, native_commands=0, plan_count=0, full_offline_goal_pass=False)
        save(self.case/'runner_result.json', self.runner)
        (self.case/'actual.log').write_text('sealed fixture log\n')
        (self.case/'actual.gtest.xml').write_text(
            '<testsuites tests="1" failures="0"><testsuite name="ObservedStaticMission">'
            '<testcase name="Strict" status="run" result="completed"/></testsuite></testsuites>\n')
        self.process = dict(exit_code=0, binary_sha256=self.command['binary_sha256'],
            log_sha256=strict.full.sha(self.case/'actual.log'), evidence_status='COMPLETE_PREFIX',
            process_terminated=False, proof_worker_exit_code=0, proof_worker_terminated=False,
            frozen_version_unchanged=True,
            started_utc='2026-10-30T15:00:00+00:00', finished_utc='2026-10-30T15:00:01+00:00',
            deadline_utc='2026-10-30T19:49:51+00:00')
        save(self.case/'process_result.json', self.process)

    def snapshot(self, stamp, state, wall=None, stopped=False):
        wall = stamp if wall is None else wall
        return dict(time=stamp, state=state[:10].tolist(), omega=state[10:].tolist(),
            cache=self.u.tolist(), old=self.u.tolist(), cache_time=999.996, adopted=1,
            producer='INITIAL_CACHE', stopped=stopped, failure='', wall_time=wall, physics_lag_s=wall-stamp)

    def reject(self):
        result = strict.evaluate(self.case)
        self.assertFalse(result['strict_timing_run_complete'], result)
        self.assertFalse(result['full_offline_goal_pass'])
        return result

    def accepted_commit(self):
        # 仅为reader同刻采用的合成正例；不声称当前实测plant能证明墙钟点状态。
        requested = self.snapshot(1000.009, np.array(self.rows[8]['next']), wall=1000.0091)
        actual = self.snapshot(1000.01, np.array(self.rows[9]['next']), wall=1000.0103)
        actual.update(adopted=2, cache_time=1000.01, producer='NATIVE_POSITION')
        commit = dict(kind='STRICT_COMMIT', time=1000.01, accepted=True,
            reason='STRICT_COMMIT_ACCEPTED', deadline=1000.05, end=1000.05, producer='NATIVE_POSITION',
            adoption=2, gate_wall_time=1000.01, wall_time=actual['wall_time'],
            physics_lag_s=actual['physics_lag_s'], complete_commit_wallclock_s=.001,
            requested=requested, actual=actual, candidate=self.u.tolist(), terminal_ball=None)
        adopt = dict(kind='ADOPT', time=1000.01, sequence=2, producer='NATIVE_POSITION',
                     previous=self.u.tolist(), u=self.u.tolist())
        self.events[2:2] = [commit, adopt]
        self.events[-1]['snapshot'].update(adopted=2, cache_time=1000.01, producer='NATIVE_POSITION')
        self.events[1].update(compute_wallclock_s=.002, complete_source_through_output_s=.0025,
                              complete_source_output_model_time=1000.0026)
        self.frames[0].update(return_model_time=1000.0021, physics_return_time=1000.002,
            physics_sample_wall_time=1000.0022, physics_lag_s=1000.0022-1000.002, compute_wallclock_s=.002)
        for row in self.rows:
            if row['a'] >= 1000.01:
                row.update(adoption=2, cache_time=1000.01, producer='NATIVE_POSITION', hold_stage=1)
        self.runner['strict_command_applied_count'] = 1
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        lines(self.case/(strict.NAME+'_contact_steps.jsonl'), self.rows)
        lines(self.case/'source_frames.jsonl', self.frames)
        save(self.case/'runner_result.json', self.runner)
        lines(self.case/'source_timing.jsonl', [dict(tick=0, model_time=1000.,
            request_model_time=1000., request_wall_time=1000.0001,
            complete_source_return_model_time=1000.0024, step_wallclock_s=.002,
            source_construction_wallclock_s=.0001, complete_source_wallclock_s=.0023)])
        return commit

    def nonzero_rate_commit_then_failed_trial(self):
        commit = self.accepted_commit()
        candidate = self.u.copy(); candidate[1] = .01
        commit['candidate'] = candidate.tolist(); commit['actual']['cache'] = candidate.tolist()
        self.events[3]['u'] = candidate.tolist()
        prefix = self.rows[:10]; before = np.array(prefix[-1]['next'])
        after_rate = before.copy(); after_rate[10:] = candidate[1:]
        p = np.array(self.data['physical']); failure = 'UNRESOLVED_FIRST_CONTACT_INTERVAL'
        impulse = strict.full.ref.rotation(before[6:10])@strict.full.ref.inertia(p)@(after_rate[10:]-before[10:])
        jump_work = .5*(after_rate[10:]@strict.full.ref.inertia(p)@after_rate[10:]-
                        before[10:]@strict.full.ref.inertia(p)@before[10:])
        trial = dict(prefix[-1], a=1000.01, b=1000.011, hold_stage=1, adoption=2,
            cache_time=1000.01, producer='NATIVE_POSITION', before_rate_adoption=before.tolist(),
            x=after_rate.tolist(), next=after_rate.tolist(), u=candidate.tolist(), old=self.u.tolist(),
            ideal_jump_impulse=impulse.tolist(), ideal_jump_work=jump_work, ok=False, failure=failure)
        trial.pop('integral'); trial.pop('eval')
        lines(self.case/(strict.NAME+'_contact_steps.jsonl'), prefix+[trial])
        summary_path = self.case/(strict.NAME+'_contact_summary.json')
        summary = strict.read(summary_path)
        summary.update(end_time=1000.01, stop=failure, actual_steps=len(prefix), final=after_rate.tolist(),
            integral=np.sum([row['integral'] for row in prefix], axis=0).tolist())
        stamps = [1000.]+[row['b'] for row in prefix]
        exact = max(Decimal.from_float(b)-Decimal.from_float(a) for a,b in zip(stamps, stamps[1:]))
        summary['continuous_dwell_upper_s'] = math.nextafter(float(exact), math.inf)
        save(summary_path, summary)
        (self.case/(strict.NAME+'_dwell_points.csv')).write_text('time_s,quiet\n'+
            ''.join(f'{t-1000.:.17g},0\n' for t in stamps))
        final = self.events[-1]['snapshot']
        final.update(time=1000.01, state=after_rate[:10].tolist(), omega=after_rate[10:].tolist(),
            cache=candidate.tolist(), physics_lag_s=final['wall_time']-1000.01, failure=failure)
        self.events[-1]['reason'] = failure
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        self.runner.update(first_blocker=failure, stop=failure, model_time=1000.01)
        save(self.case/'runner_result.json', self.runner)
        return commit, trial, final

    def terminal_adoption_pair(self):
        first = self.accepted_commit()
        first['producer'] = first['actual']['producer'] = self.events[3]['producer'] = 'TERMINAL'
        first['terminal_ball'] = dict(state=first['requested']['state'][:],
            omega=first['requested']['omega'][:], radius=[.0001]*4)
        second = copy.deepcopy(first)
        p = np.array(self.data['physical'])
        requested_state = strict.full.ref.free_step(self.x, self.u, p, .109)
        actual_state = strict.full.ref.free_step(self.x, self.u, p, .11)
        second['requested'] = self.snapshot(1000.109, requested_state, wall=1000.1091)
        second['requested'].update(adopted=2, cache_time=1000.01, producer='TERMINAL')
        second['actual'] = self.snapshot(1000.11, actual_state, wall=1000.1103)
        second['actual'].update(adopted=3, cache_time=1000.11, producer='TERMINAL')
        second.update(time=1000.11, adoption=3, gate_wall_time=1000.11, wall_time=1000.1103,
            physics_lag_s=1000.1103-1000.11, deadline=1000.15, end=1000.15,
            terminal_ball=dict(state=requested_state[:10].tolist(), omega=requested_state[10:].tolist(), radius=[.0001]*4))
        adoptions = [self.events[3], dict(kind='ADOPT', time=1000.11, sequence=3, producer='TERMINAL',
                                        previous=self.u.tolist(), u=self.u.tolist())]
        plans = [dict(kind='PLAN', cycle=cycle, time=commit['requested']['time'], selected_time=1000.15,
                      new_command=self.u.tolist()) for cycle,commit in [(0,first),(2,second)]]
        events = [plans[0], first, adoptions[0], plans[1], second, adoptions[1]]
        states = {round(row['b'],9):(row['b'], np.array(row['next'])) for row in self.rows}
        states.update({round(1000.109,9):(1000.109, requested_state), round(1000.11,9):(1000.11, actual_state)})
        return events, states, adoptions, plans

    def test_naturally_sealed_real_trace_can_complete_while_realtime_fails(self):
        result = strict.evaluate(self.case)
        self.assertTrue(result['strict_timing_run_complete'], result)
        self.assertFalse(result['static_realtime_gate_pass'])
        self.assertEqual(result['timing']['source']['miss_50ms'], 1)
        self.assertEqual(result['timing']['whole']['miss_50ms'], 1)
        self.assertEqual(result['timing']['nmpc']['status'], 'NOT_REACHED')
        self.assertEqual(result['capture_status'], 'NOT_REACHED')
        self.assertEqual(result['first_contact_status'], 'NOT_REACHED')
        self.assertEqual(result['continuous_dwell_status'], 'NOT_REACHED')
        self.assertEqual(result['first_blocker'], 'COMPLETE_API_DEADLINE_REJECTED')
        self.assertFalse(result['qualified_adoption'])

    def test_diagnostic_relabel_and_claimed_complete_cannot_authorize_strict(self):
        self.command['environment']['CONTACT_OBSERVED_STATIC_MODE'] = 'diagnostic'
        self.runner['strict_timing_run_complete'] = True
        save(self.case/'command.json', self.command); save(self.case/'runner_result.json', self.runner)
        self.reject()

    def test_request_clock_mutex_wait_remains_in_whole_period(self):
        # 先等待5ms取得实际请求墙钟，再开始Source计量；whole保留这段等待。
        for key in ['request_wall_time', 'return_model_time', 'physics_sample_wall_time']:
            self.frames[0][key] += .005
        self.frames[0]['physics_lag_s'] = self.frames[0]['physics_sample_wall_time']-self.frames[0]['physics_return_time']
        lines(self.case/'source_frames.jsonl', self.frames)
        path = self.case/'source_timing.jsonl'
        cost = list(strict.records(path))[0]
        cost['request_wall_time'] += .005
        cost['complete_source_return_model_time'] += .005
        lines(path, [cost])
        self.events[1]['complete_source_output_model_time'] += .005
        self.events[-1]['snapshot']['wall_time'] += .005
        self.events[-1]['snapshot']['physics_lag_s'] = self.events[-1]['snapshot']['wall_time']-1000.06
        self.events[-1]['finish_wall_time'] += .005
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        path = self.case/(strict.NAME+'_contact_cycle_timing.csv')
        path.write_text(path.read_text().replace('0,1000,.061,', '0,1000,.066,').replace(',.0611\n', ',.0661\n'))
        result = strict.evaluate(self.case)
        self.assertTrue(result['strict_timing_run_complete'], result)
        self.assertAlmostEqual(result['timing']['source']['max_ms'], 60.5)
        self.assertAlmostEqual(result['timing']['whole']['max_ms'], 66.)

    def test_delay_replay_without_physics_progress_is_rejected(self):
        self.frames[0]['physics_return_time'] = 1000.
        self.frames[0]['physics_lag_s'] = self.frames[0]['physics_sample_wall_time']-1000.
        lines(self.case/'source_frames.jsonl', self.frames)
        self.reject()

    def test_state_reset_is_rejected(self):
        self.rows[10]['before_rate_adoption'][2] += .1
        lines(self.case/(strict.NAME+'_contact_steps.jsonl'), self.rows)
        result = self.reject()
        self.assertEqual(result['timing']['source']['miss_50ms'], 1)

    def test_wrong_actual_previous_is_rejected(self):
        self.frames[0]['actual_previous'][0] += .01
        lines(self.case/'source_frames.jsonl', self.frames)
        self.reject()

    def test_late_adoption_is_rejected_even_with_accepted_boolean(self):
        requested = self.snapshot(1000., self.x)
        actual = self.snapshot(1000.06, self.final_state, wall=1000.061)
        actual.update(adopted=2, producer='NATIVE_POSITION', cache_time=1000.06)
        self.events[1:1] = [dict(kind='STRICT_COMMIT', time=1000.06, accepted=True,
            reason='STRICT_COMMIT_ACCEPTED', deadline=1000.05, end=1000.05,
            producer='NATIVE_POSITION', adoption=2, gate_wall_time=1000.0605,
            wall_time=1000.061, physics_lag_s=.001, complete_commit_wallclock_s=.001,
            requested=requested, actual=actual, candidate=self.u.tolist(), terminal_ball=None),
            dict(kind='ADOPT', time=1000.06, sequence=2, producer='NATIVE_POSITION',
                 previous=self.u.tolist(), u=self.u.tolist())]
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        self.reject()

    def test_legitimate_same_value_adoption_still_has_actual_identity(self):
        self.accepted_commit()
        result = strict.evaluate(self.case)
        self.assertTrue(result['strict_timing_run_complete'], result)
        self.assertEqual(result['strict_command_applied_count'], 1)
        self.assertEqual(result['stages']['commits']['actual_adoptions'], 1)
        self.assertFalse(result['qualified_adoption'])

    def test_accepted_control_cannot_start_before_actual_wall_gate(self):
        commit = self.accepted_commit()
        # 实测旧plant曾把新cache向真实采用门之前回填26.974us。
        commit['gate_wall_time'] = commit['actual']['time']+.000026974
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        result = self.reject()
        self.assertIn('STRICT_ADOPTION_PRECEDES_WALL_GATE', result['evaluation_blocker'])

    def test_unproven_wall_state_rejection_preserves_old_command_without_plant_failure(self):
        state = np.array(self.rows[9]['next'])
        requested = self.snapshot(1000.009, np.array(self.rows[8]['next']), wall=1000.0091)
        actual = self.snapshot(1000.01, state, wall=1000.0103)
        commit = dict(kind='STRICT_COMMIT', time=1000.01, accepted=False,
            reason='STRICT_ADOPTION_STATE_UNPROVEN_AT_WALL', deadline=1000.05, end=1000.05,
            producer='NATIVE_POSITION', gate_wall_time=1000.010026974,
            wall_time=actual['wall_time'], physics_lag_s=actual['physics_lag_s'],
            complete_commit_wallclock_s=.001, requested=requested, actual=actual,
            candidate=(self.u+np.array([.01,0,0,0])).tolist(), terminal_ball=None)
        states = {round(row['b'],9):(row['b'], np.array(row['next'])) for row in self.rows}
        report, _ = strict.verify_commits([commit], self.data, states, [])
        self.assertEqual(report['actual_adoptions'], 0)
        self.assertEqual(actual['failure'], '')
        commit['gate_wall_time'] = actual['time']
        with self.assertRaisesRegex(strict.full.Rejected, 'STRICT_UNPROVEN_WALL_REJECTION_WITHOUT_LAG'):
            strict.verify_commits([commit], self.data, states, [])

    def test_commit_time_uses_wall_gate_even_when_cursor_is_still_in_period(self):
        commit = self.accepted_commit()
        commit['gate_wall_time'] = 1000.0501
        commit['actual']['wall_time'] = commit['wall_time'] = 1000.0502
        commit['actual']['physics_lag_s'] = commit['physics_lag_s'] = 1000.0502-1000.01
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        result = self.reject()
        self.assertIn('STRICT_LATE_OR_INVALID_ADOPTION', result['evaluation_blocker'])

    def test_remaining_hold_slew_is_not_fixed_full_period(self):
        commit = self.accepted_commit()
        commit['candidate'][0] += 2.9
        # 当前余量40ms，只允许2.4N；不能借原整周期3N门。
        self.events[3]['u'] = commit['candidate'][:]
        commit['actual']['cache'] = commit['candidate'][:]
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        with self.assertRaisesRegex(strict.full.Rejected, 'STRICT_ACTUAL_REMAINING_HOLD_CONTROL_LIMIT'):
            strict.verify_commits(self.events, self.data,
                {round(row['b'],9):(row['b'], np.array(row['next'])) for row in self.rows}, [self.events[3]])

    def test_terminal_actual_four_ball_and_original_remaining_window_are_checked(self):
        commit = self.accepted_commit()
        commit['producer'] = commit['actual']['producer'] = self.events[3]['producer'] = 'TERMINAL'
        ball = dict(state=commit['requested']['state'][:], omega=commit['requested']['omega'][:], radius=[.0001]*4)
        commit['terminal_ball'] = ball
        plan = dict(kind='PLAN', cycle=0, time=commit['requested']['time'], selected_time=1000.5, new_command=self.u.tolist())
        events = self.events+[plan]
        states = {round(row['b'],9):(row['b'], np.array(row['next'])) for row in self.rows}
        report, _ = strict.verify_commits(events, self.data, states, [self.events[3]])
        self.assertGreaterEqual(report['terminal_gates'][0]['remaining_window_s'], .1)
        commit['actual']['omega'][0] = .001
        states[round(commit['actual']['time'], 9)][1][10] = .001
        with self.assertRaisesRegex(strict.full.Rejected, 'STRICT_CURRENT_EXECUTION_BALL'):
            strict.verify_commits(events, self.data, states, [self.events[3]])
        ball['radius'][3] = .1
        with self.assertRaisesRegex(strict.full.Rejected, 'STRICT_ORIGINAL_EXECUTION_RADII_CHANGED'):
            strict.verify_commits(events, self.data, states, [self.events[3]])
        ball['radius'][3] = .0001; commit['actual']['omega'][0] = 0.
        states[round(commit['actual']['time'], 9)][1][10] = 0.; plan['selected_time'] = 1000.1
        with self.assertRaisesRegex(strict.full.Rejected, 'STRICT_ORIGINAL_100MS_WINDOW_MISSED'):
            strict.verify_commits(events, self.data, states, [self.events[3]])

    def test_first_terminal_adoption_requires_original_hundred_millisecond_reserve(self):
        events, states, adoptions, plans = self.terminal_adoption_pair()
        plans[0]['selected_time'] = 1000.1
        with self.assertRaisesRegex(strict.full.Rejected, 'STRICT_ORIGINAL_100MS_WINDOW_MISSED'):
            strict.verify_commits(events[:3], self.data, states, adoptions[:1])

    def test_locked_terminal_tail_keeps_last_fifty_millisecond_control(self):
        events, states, adoptions, _ = self.terminal_adoption_pair()
        events[1]['first_terminal_adoption'] = False
        events[4]['first_terminal_adoption'] = True
        report, _ = strict.verify_commits(events, self.data, states, adoptions)
        self.assertEqual([row['first_actual_terminal_adoption'] for row in report['terminal_gates']], [True, False])
        self.assertLess(report['terminal_gates'][1]['remaining_window_s'], .05)
        self.assertEqual(report['actual_adoptions'], 2)

    def test_terminal_tail_cannot_change_locked_capture_time(self):
        events, states, adoptions, plans = self.terminal_adoption_pair()
        plans[1]['selected_time'] = 1000.25
        with self.assertRaisesRegex(strict.full.Rejected, 'STRICT_LOCKED_TERMINAL_TARGET_CHANGED'):
            strict.verify_commits(events, self.data, states, adoptions)

    def test_exported_request_cannot_be_reported_as_no_nmpc_request(self):
        path = self.case/(strict.NAME+'_tick_0_attempt_0_request.json')
        save(path, dict(request=dict(known_synthetic=False)))
        save(path.with_name(path.name.replace('_request', '_result')),
             dict(solver_called=True, elapsed_s=.07, backend_elapsed_s=.06))
        self.reject()

    def test_missing_nmpc_result_cannot_silently_drop_a_slow_request(self):
        save(self.case/(strict.NAME+'_tick_0_attempt_0_request.json'), dict(request=dict(known_synthetic=False)))
        result = self.reject()
        self.assertIn('MISSING_NMPC_REQUEST_RESULT_PAIR', result['evaluation_blocker'])

    def test_original_failed_trial_is_preserved_without_becoming_success(self):
        failure = 'UNRESOLVED_FIRST_CONTACT_INTERVAL'
        trial = dict(self.rows[-1], a=1000.06, b=1000.061, ok=False, failure=failure,
            before_rate_adoption=self.final_state.tolist(), x=self.final_state.tolist())
        lines(self.case/(strict.NAME+'_contact_steps.jsonl'), self.rows+[trial])
        summary_path = self.case/(strict.NAME+'_contact_summary.json')
        summary = strict.read(summary_path); summary['stop'] = failure; save(summary_path, summary)
        self.events[-1]['reason'] = failure; self.events[-1]['snapshot']['failure'] = failure
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        self.runner.update(first_blocker=failure, stop=failure); save(self.case/'runner_result.json', self.runner)
        result = strict.evaluate(self.case)
        self.assertTrue(result['strict_timing_run_complete'], result)
        self.assertEqual(result['stages']['physical']['status'], 'FAIL')
        self.assertEqual(result['stages']['physical']['failed_trial']['reason'], failure)
        self.assertEqual(result['first_blocker'], failure)

    def test_nonzero_rate_commit_snapshot_precedes_same_stamp_failed_trial(self):
        commit, trial, final = self.nonzero_rate_commit_then_failed_trial()
        self.assertEqual(commit['actual']['time'], final['time'])
        self.assertEqual(commit['actual']['omega'], [0., 0., 0.])
        self.assertEqual(final['omega'], [.01, 0., 0.])
        result = strict.evaluate(self.case)
        self.assertTrue(result['strict_timing_run_complete'], result.get('evaluation_blocker'))
        self.assertEqual(result['stages']['physical']['status'], 'FAIL')
        self.assertEqual(result['stages']['physical']['failed_trial']['reason'], trial['failure'])
        self.assertEqual(result['strict_command_applied_count'], 1)
        self.assertEqual(commit['actual']['omega'], [0., 0., 0.])
        self.assertEqual(final['omega'], [.01, 0., 0.])

    def test_failed_trial_cannot_rewrite_earlier_successful_commit_omega(self):
        commit, _, final = self.nonzero_rate_commit_then_failed_trial()
        commit['actual']['omega'] = final['omega'][:]
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        self.reject()

    def test_final_snapshot_cannot_discard_failed_trials_rate_adoption(self):
        commit, _, final = self.nonzero_rate_commit_then_failed_trial()
        final['omega'] = commit['actual']['omega'][:]
        lines(self.case/(strict.NAME+'_events.jsonl'), self.events)
        self.reject()

    def test_natural_gtest_failure_can_seal_but_cannot_become_landing_success(self):
        self.process['exit_code'] = 1; save(self.case/'process_result.json', self.process)
        (self.case/'actual.gtest.xml').write_text(
            '<testsuites tests="1" failures="1"><testsuite name="ObservedStaticMission">'
            '<testcase name="Strict" status="run" result="completed"><failure message="original failure"/>'
            '</testcase></testsuite></testsuites>\n')
        result = strict.evaluate(self.case)
        self.assertTrue(result['strict_timing_run_complete'], result)
        self.assertIsNone(result['landing_success'])
        self.assertEqual(result['stages']['process']['gtest_failures'], 1)

    def test_missing_or_terminated_process_seal_is_rejected(self):
        (self.case/'process_result.json').unlink(); self.reject()
        self.process['process_terminated'] = True; save(self.case/'process_result.json', self.process)
        self.reject()

    def test_incomplete_trailing_physics_record_is_rejected(self):
        path = self.case/(strict.NAME+'_contact_steps.jsonl')
        path.write_text(path.read_text().rstrip('\n'))
        self.reject()

    def test_same_version_functional_identity_is_required(self):
        self.command['functional_binary_sha256'] = '0'*64
        save(self.case/'command.json', self.command); self.reject()

    def test_missing_functional_trajectory_sidecar_cannot_authorize_strict_completion(self):
        original_report = self.acceptance.read_bytes()
        self.functional_proof.unlink()
        self.reject()
        self.assertEqual(self.acceptance.read_bytes(), original_report)

    def test_changed_functional_trajectory_sidecar_cannot_hide_behind_unchanged_report(self):
        original_report = self.acceptance.read_bytes()
        self.functional_proof.write_bytes(self.functional_proof.read_bytes()+b'changed')
        self.reject()
        self.assertEqual(self.acceptance.read_bytes(), original_report)

    def test_functional_trajectory_sidecar_is_rechecked_at_final_strict_seal(self):
        original = strict.verify_frames
        def remove_proof_after_sensor_verification(*args, **kwargs):
            result = original(*args, **kwargs)
            self.functional_proof.unlink()
            return result
        with patch.object(strict, 'verify_frames', side_effect=remove_proof_after_sensor_verification):
            self.reject()

    def test_missing_complete_source_sample_cannot_hide_tail(self):
        (self.case/'source_timing.jsonl').write_text('')
        self.reject()

    def test_source_clock_must_include_real_wall_return(self):
        self.frames[0]['return_model_time'] = 1000.
        lines(self.case/'source_frames.jsonl', self.frames); self.reject()

    def test_lag_is_recorded_without_requiring_zero(self):
        result = strict.evaluate(self.case)
        self.assertTrue(result['strict_timing_run_complete'], result)
        self.assertGreater(result['timing']['physics_lag_s']['max'], 0.)

    def test_reader_is_read_only_and_does_not_persist_functional_case_identity(self):
        before = {p.name:p.read_bytes() for p in self.case.iterdir() if p.is_file()}
        result = strict.evaluate(self.case)
        self.assertTrue(result['strict_timing_run_complete'], result)
        self.assertEqual(before, {p.name:p.read_bytes() for p in self.case.iterdir() if p.is_file()})

    def test_cli_writes_one_new_report_and_never_overwrites_it(self):
        output = self.case/'strict_acceptance.json'
        command = [sys.executable, '-B', str(Path(strict.__file__)), '--case', str(self.case), '--output', str(output)]
        process = subprocess.run(command, capture_output=True, text=True, timeout=15)
        self.assertEqual(process.returncode, 0, process.stderr)
        self.assertTrue(strict.read(output)['strict_timing_run_complete'])
        original = output.read_bytes()
        process = subprocess.run(command, capture_output=True, text=True, timeout=15)
        self.assertNotEqual(process.returncode, 0)
        self.assertEqual(output.read_bytes(), original)


if __name__ == '__main__':
    unittest.main()

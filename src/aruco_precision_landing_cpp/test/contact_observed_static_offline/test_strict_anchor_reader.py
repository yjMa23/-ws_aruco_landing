"""Synthetic reader evidence only; never execute Source, plant or a mission."""
import copy
import unittest

import numpy as np

import evaluate_strict as strict


class ExactAnchorReaderTest(unittest.TestCase):
    def setUp(self):
        self.u = [14.715, 0., 0., 0.]
        self.x = np.array([.04, -.025, -5., 0., 0., 0., 1., 0., 0., 0., 0., 0., 0.])
        self.data = dict(initial_control=self.u, initial_previous=self.u,
            initial_adoption=1, initial_cache_time=999.996)
        self.states = {1000.009:(1000.009, self.x.copy()), 1000.01:(1000.01, self.x.copy())}

    def snapshot(self, stamp, adopted=1):
        wall = stamp+.0003
        return dict(time=stamp, state=self.x[:10].tolist(), omega=self.x[10:].tolist(),
            cache=self.u[:], old=self.u[:], cache_time=999.996 if adopted == 1 else stamp,
            adopted=adopted, producer='INITIAL_CACHE' if adopted == 1 else 'NATIVE_POSITION',
            stopped=False, failure='', wall_time=wall, physics_lag_s=wall-stamp)

    def event(self, accepted=True, anchor=1000.01):
        requested, actual = self.snapshot(1000.01), self.snapshot(1000.01, 2 if accepted else 1)
        ball = dict(state=requested['state'][:], omega=requested['omega'][:],
            radius=[.0001]*4, exact_anchor_time=anchor)
        return dict(kind='STRICT_COMMIT', time=actual['time'], accepted=accepted,
            reason='STRICT_COMMIT_ACCEPTED' if accepted else 'STRICT_COMMIT_PLAN_ANCHOR_STALE',
            deadline=1000.05, end=1000.05, producer='NATIVE_POSITION', adoption=actual['adopted'],
            gate_wall_time=1000.01, wall_time=actual['wall_time'], physics_lag_s=actual['physics_lag_s'],
            complete_commit_wallclock_s=.001, requested=requested, actual=actual,
            candidate=self.u[:], terminal_ball=ball)

    def audit(self, event, proposed=None):
        adoptions = [dict(kind='ADOPT', time=1000.01, sequence=2, producer='NATIVE_POSITION',
            previous=self.u[:], u=self.u[:])] if event['accepted'] else []
        return strict.verify_commits([event]+([] if proposed is None else [proposed]),
            self.data, self.states, adoptions)[0]

    def proposed(self):
        return dict(kind='PROPOSED_APPROACH', now=1000.01, committed=True,
            adoption=dict(accepted=True, sequence=2))

    def test_accepted_exact_anchor_checks_all_four_clocks(self):
        report = self.audit(self.event())
        self.assertEqual(report['actual_adoptions'], 1)
        for anchor in [1000.009, 1000.011, float('nan'), float('inf'), True, '1000.01']:
            with self.subTest(anchor=anchor), self.assertRaises(strict.full.Rejected):
                self.audit(self.event(anchor=anchor))

    def test_requested_time_cannot_borrow_equal_actual_and_gate_anchor(self):
        event = self.event(); event['requested'] = self.snapshot(1000.009)
        with self.assertRaisesRegex(strict.full.Rejected, 'STRICT_EXACT_PLAN_ANCHOR'):
            self.audit(event)

    def test_exact_anchor_keeps_original_center_and_four_radii(self):
        for field, value in [('state', self.x[:10]+np.r_[.001, np.zeros(9)]),
                             ('omega', [.001, 0., 0.]), ('radius', [.1]*4)]:
            event = self.event(); event['terminal_ball'][field] = list(value)
            with self.subTest(field=field), self.assertRaises((strict.full.Rejected, AssertionError)):
                self.audit(event)

    def test_exact_anchor_cannot_fake_actual_state_outside_space_ball(self):
        event = self.event(); event['actual']['state'][0] += .001
        self.states[1000.01][1][0] += .001
        with self.assertRaises((strict.full.Rejected, AssertionError)):
            self.audit(event)

    def test_null_or_absent_anchor_preserves_original_native_ball_behavior(self):
        for absent in [False, True]:
            event = self.event(anchor=None)
            if absent: del event['terminal_ball']['exact_anchor_time']
            self.assertEqual(self.audit(event)['actual_adoptions'], 1)

    def test_stale_rejection_reproduces_time_mismatch_without_adoption(self):
        for field in ['requested', 'actual', 'gate']:
            event = self.event(False)
            if field == 'requested': event['requested'] = self.snapshot(1000.009)
            elif field == 'actual':
                event['requested'] = self.snapshot(1000.009)
                event['terminal_ball']['exact_anchor_time'] = 1000.009
            else: event['gate_wall_time'] += .0001
            with self.subTest(field=field):
                report = self.audit(event)
                self.assertEqual(report['actual_adoptions'], 0)
                self.assertEqual(report['rejected_commits'], 1)

    def test_stale_rejection_requires_anchor_and_a_real_mismatch(self):
        for ball in [None, {}, dict(exact_anchor_time=None), self.event()['terminal_ball']]:
            event = self.event(False); event['terminal_ball'] = ball
            with self.subTest(ball=ball), self.assertRaisesRegex(strict.full.Rejected,
                    'STRICT_PLAN_ANCHOR_REJECTION_NOT_REPRODUCED'):
                self.audit(event)

    def test_nonfinite_anchor_fails_closed_and_can_reproduce_rejection(self):
        for anchor in [float('nan'), float('inf')]:
            event = self.event(False, anchor)
            self.assertEqual(self.audit(event)['actual_adoptions'], 0)

    def test_stale_rejection_cannot_use_a_nonnumeric_anchor(self):
        for anchor in [True, '1000.009']:
            with self.subTest(anchor=anchor), self.assertRaisesRegex(strict.full.Rejected,
                    'STRICT_PLAN_ANCHOR_REJECTION_NOT_REPRODUCED'):
                self.audit(self.event(False, anchor))

    def test_anchor_rejection_cannot_hide_a_changed_old_cache_or_plant_failure(self):
        for change in ['old', 'stopped', 'failure']:
            event = self.event(False, 1000.009)
            if change == 'old': event['actual']['old'][0] += .01
            elif change == 'stopped': event['actual']['stopped'] = True
            else: event['actual']['failure'] = 'fabricated failure'
            with self.subTest(change=change), self.assertRaises((strict.full.Rejected, AssertionError)):
                self.audit(event)

    def test_old_rejection_reason_does_not_acquire_new_anchor_requirements(self):
        event = self.event(False, None)
        event['reason'] = 'STRICT_COMMIT_DEADLINE'
        event['gate_wall_time'] = 1000.06
        self.assertEqual(self.audit(event)['actual_adoptions'], 0)

    def test_committed_proposed_binds_unique_actual_anchor_commit(self):
        self.assertEqual(self.audit(self.event(), self.proposed())['actual_adoptions'], 1)

    def test_committed_proposed_requires_ball_and_nonempty_matching_anchor(self):
        for change in ['ball', 'anchor', 'null', 'different']:
            event = self.event()
            if change == 'ball': event['terminal_ball'] = None
            elif change == 'anchor': del event['terminal_ball']['exact_anchor_time']
            elif change == 'null': event['terminal_ball']['exact_anchor_time'] = None
            else: event['terminal_ball']['exact_anchor_time'] = 1000.009
            with self.subTest(change=change), self.assertRaisesRegex(strict.full.Rejected,
                    'STRICT_PROPOSED_EXACT_ANCHOR'):
                self.audit(event, self.proposed())

    def test_committed_proposed_now_cannot_move_away_from_real_anchor(self):
        proposed = self.proposed(); proposed['now'] = 1000.009
        with self.assertRaisesRegex(strict.full.Rejected, 'STRICT_PROPOSED_EXACT_ANCHOR'):
            self.audit(self.event(), proposed)

    def test_committed_proposed_cannot_be_orphan_duplicate_or_ambiguous(self):
        proposed = self.proposed(); event = self.event()
        adoption = dict(kind='ADOPT', time=1000.01, sequence=2, producer='NATIVE_POSITION',
            previous=self.u[:], u=self.u[:])
        for events, adoptions in [([proposed], []),
                ([event, proposed, copy.deepcopy(proposed)], [adoption]),
                ([event, copy.deepcopy(event), proposed], [adoption, copy.deepcopy(adoption)])]:
            with self.subTest(events=len(events)), self.assertRaisesRegex(strict.full.Rejected,
                    'STRICT_PROPOSED_ADOPTION_COMMIT'):
                strict.verify_commits(events, self.data, self.states, adoptions)

    def test_committed_proposed_requires_native_and_actual_adoption_identity(self):
        for change in ['producer', 'actual']:
            event = self.event()
            if change == 'producer': event['producer'] = 'POSITION'
            else: event['actual']['adopted'] = 3
            with self.subTest(change=change), self.assertRaisesRegex(strict.full.Rejected,
                    'STRICT_PROPOSED_ADOPTION_IDENTITY'):
                self.audit(event, self.proposed())

    def test_committed_proposed_requires_true_adoption_and_finite_now(self):
        for change in ['accepted', 'sequence', 'now']:
            proposed = self.proposed()
            if change == 'accepted': proposed['adoption']['accepted'] = False
            elif change == 'sequence': proposed['adoption']['sequence'] = 2.0
            else: proposed['now'] = float('nan')
            with self.subTest(change=change), self.assertRaisesRegex(strict.full.Rejected,
                    'STRICT_PROPOSED_ADOPTION_IDENTITY'):
                self.audit(self.event(), proposed)

    def test_uncommitted_proposed_keeps_old_optional_anchor_compatibility(self):
        event = self.event(); event['terminal_ball'] = None
        proposed = self.proposed(); proposed['committed'] = False; proposed['adoption']['accepted'] = False
        self.assertEqual(self.audit(event, proposed)['actual_adoptions'], 1)


if __name__ == '__main__': unittest.main()

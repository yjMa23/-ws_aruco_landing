"""Independent guard/reference checks; actual C++ row pollution is tested once exported."""
import copy
import json
import os
import unittest
from pathlib import Path

import numpy as np

import proposed_approach_reference as audit
from unittest import mock


class IndependentPermissionTest(unittest.TestCase):
    def test_release_policy_keeps_first_floor_and_limits_later_reference_distance(self):
        first=audit.reference_trial(dict(initialized=False,height_reference_m=0.),.499,True)
        self.assertEqual(first['height_reference_m'],.5)
        before=dict(initialized=True,height_reference_m=.5)
        self.assertEqual(audit.reference_trial(before,.499)['height_reference_m'],.5)
        for _ in range(24):
            value=audit.reference_trial(before,before['height_reference_m'],True)
            self.assertTrue(value['reached_test_height'])
            self.assertLessEqual(value['height_reference_m'],before['height_reference_m'])
            self.assertGreaterEqual(value['height_reference_m'],.38)
            before['height_reference_m']=value['height_reference_m']
        self.assertEqual(before['height_reference_m'],.38)
        paused=audit.reference_trial(dict(initialized=True,height_reference_m=.45),1.1,True)
        self.assertEqual((paused['height_reference_m'],paused['phase']),(.45,2))
        with self.assertRaises(audit.Rejected):
            audit.reference_trial(dict(initialized=True,height_reference_m=.379),.4,True)

    def instant(self, **changes):
        value = dict(visual_fresh=True,visual_age_s=0.,estimate_valid=True,prediction_valid=True,
            horizontal_error_m=0.,horizontal_relative_speed_mps=0.,deck_roll_rad=0.,deck_pitch_rad=0.,
            relative_height_m=5.,now_s=1005.)
        value.update(changes)
        return value

    def test_enter_limits_are_used_even_if_baseline_exit_would_allow(self):
        self.assertEqual(audit.instant_reasons(self.instant()), 0)
        self.assertEqual(audit.instant_reasons(self.instant(horizontal_error_m=.2)), 16)
        self.assertEqual(audit.instant_reasons(self.instant(horizontal_relative_speed_mps=.2)), 32)
        self.assertEqual(audit.instant_reasons(self.instant(deck_roll_rad=6.*np.pi/180.)), 64)

    def test_unavailable_is_rejected_separately_from_acceptable_age(self):
        self.assertEqual(audit.instant_reasons(self.instant(visual_fresh=False,visual_age_s=.05)), 1)
        self.assertEqual(audit.instant_reasons(self.instant(visual_age_s=.21)), 2)
        self.assertEqual(audit.instant_reasons(self.instant(estimate_valid=False)), 4)
        self.assertEqual(audit.instant_reasons(self.instant(prediction_valid=False)), 8)

    def test_height_and_invalid_time_keep_original_rejection(self):
        self.assertEqual(audit.instant_reasons(self.instant(relative_height_m=.079)), 128)
        self.assertEqual(audit.instant_reasons(self.instant(relative_height_m=6.01)), 128)
        self.assertEqual(audit.instant_reasons(self.instant(now_s=-1.)), 256)

    def test_reference_initializes_without_a_decrement_and_uses_original_three_rates(self):
        got = audit.reference_trial(dict(initialized=False,height_reference_m=0.), 5.)
        self.assertEqual(got, dict(height_reference_m=5.,vertical_reference_velocity_ned_mps=0.,phase=1,reached_test_height=False))
        for height, expected in [(5.,4.975),(1.5,1.485),(.7,.694)]:
            with self.subTest(height=height):
                got = audit.reference_trial(dict(initialized=True,height_reference_m=height),height)
                self.assertAlmostEqual(got['height_reference_m'], expected)

    def test_reference_tracking_pause_and_exact_floor(self):
        got = audit.reference_trial(dict(initialized=True,height_reference_m=3.),4.)
        self.assertEqual(got,dict(height_reference_m=3.,vertical_reference_velocity_ned_mps=0.,phase=2,reached_test_height=False))
        got = audit.reference_trial(dict(initialized=True,height_reference_m=.504),.504)
        self.assertEqual(got['height_reference_m'], .5)
        self.assertTrue(got['reached_test_height'])

    def test_projection_preserves_current_and_previous_error_ball_reserve(self):
        got = audit.projected([14.715,0,0,0],[1.,2.,-2.,2.])
        np.testing.assert_allclose(got,[11.71703,.1497985,-.1497985,.1497985],rtol=0,atol=2e-15)
        with self.assertRaises(audit.Rejected): audit.projected([31.,0,0,0],[14.,0,0,0])

    def test_main_caller_cannot_silently_start_cold(self):
        with self.assertRaisesRegex(audit.Rejected, 'FULL_CALLER_NATIVE_HISTORY_REQUIRED'):
            audit.native_request(dict(native_cold_start=False), {})
        with self.assertRaisesRegex(audit.Rejected, 'COLD_FIXTURE_CANNOT_OVERRIDE_CALLER_HISTORY'):
            audit.native_request(dict(native_cold_start=True), {}, native_integral=np.zeros(3))


class FixtureIdentityTest(unittest.TestCase):
    def test_fixture_and_embedded_source_identity_are_pinned(self):
        fixture, identity = audit.load_fixture()
        self.assertEqual(identity['original_members_reopened'],0)
        self.assertFalse(identity['source_math_rerun'])
        self.assertEqual(len(fixture['observation_prefix']),101)
        self.assertEqual(len(fixture['physical']),33)

    def test_changed_fixture_sha_is_rejected(self):
        with mock.patch.object(audit,'sha',return_value='0'*64):
            with self.assertRaisesRegex(audit.Rejected,'FIXTURE_SHA256'): audit.load_fixture()

    def test_native_prefix_requires_fixture_field_and_original_count(self):
        fixture,_ = audit.load_fixture();params=fixture['native_parameters']['parameters']
        prefix=dict(fixture_path=str(audit.DEFAULT_FIXTURE),field='native_csv',rows=100,next_row=100)
        for change in [dict(field='other'),dict(rows=99,next_row=99),dict(next_row=99)]:
            with self.subTest(change=change),self.assertRaises(audit.Rejected):
                audit.replay_native_prefix(dict(prefix,**change),params,fixture)
        changed=copy.deepcopy(fixture);changed['native_csv']+='\n'
        with self.assertRaisesRegex(audit.Rejected,'FIXTURE_NATIVE_PREFIX_SHA256'):
            audit.replay_native_prefix(prefix,params,changed)


class ExportedTrialTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        configured = os.environ.get('PROPOSED_APPROACH_TRIALS')
        cls.path = Path(configured) if configured else Path(__file__).with_name('fixtures')/'proposed_approach_trial_records.jsonl'
        if not configured:
            audit.need(audit.sha(cls.path) == '255253ffc7a97f919432143de84799ccaa337f51126ee839639fb4ba777145a0', 'BUNDLED_CPP_RECORDS_SHA256')
        cls.fixture, cls.identity = audit.load_fixture()
        cls.receipt, cls.frame = cls.fixture['receipt'], cls.fixture['source_frame']
        cls.params = cls.fixture['native_parameters']['parameters']
        cls.rows = [json.loads(line) for line in cls.path.read_text().splitlines()]
        if not configured:
            for row in cls.rows:
                audit.need(row['source_receipt_path'] == 'fixture://proposed_approach_reference.json#receipt', 'BUNDLED_RECEIPT_URI')
                row['source_receipt_path'] = str(audit.DEFAULT_FIXTURE)+'#receipt'
                if not row['native_cold_start']:
                    audit.need(row['native_prefix']['fixture_path'] == 'fixture://proposed_approach_reference.json', 'BUNDLED_NATIVE_URI')
                    row['native_prefix']['fixture_path'] = str(audit.DEFAULT_FIXTURE)
        cls.row = cls.rows[0]

    def verify(self, row):
        return audit.audit_fixture_trial(row,self.fixture)

    def test_actual_cpp_row_matches_independent_reference_native_and_all_ten_cells(self):
        for row in self.rows:
            with self.subTest(case=row['case']):
                result = self.verify(row)
                self.assertEqual(result['cells'], 10)
                self.assertFalse(result['state_chain_audited'])

    def test_actual_prefix_replays_all_first_hundred_native_steps(self):
        prefix = dict(fixture_path=str(audit.DEFAULT_FIXTURE),field='native_csv',rows=100,next_row=100)
        integral, result = audit.replay_native_prefix(prefix,self.params,self.fixture)
        self.assertEqual(result['rows'],100)
        self.assertLessEqual(result['maximum_float_error'],5e-5)
        np.testing.assert_allclose(integral,[-.0017316683661192656,.002599573228508234,.0992484837770462],rtol=0,atol=1e-10)
        with self.assertRaises(audit.Rejected):
            audit.replay_native_prefix(dict(prefix,next_row=99),self.params,self.fixture)

    def test_trial_audit_does_not_reopen_any_provenance_file(self):
        with mock.patch.object(Path,'read_text',side_effect=AssertionError('external provenance file read')):
            for row in self.rows: self.verify(row)

    def test_corrupt_identity_permission_reference_projection_cell_or_commit_is_rejected(self):
        changes = [
            lambda row:row['source_identity'].update(sequence=101),
            lambda row:row['instant']['input'].update(horizontal_error_m=.2),
            lambda row:row['reference_trial'].update(height_reference_m=2.),
            lambda row:row['projected'].__setitem__(0,row['projected'][0]+.01),
            lambda row:row['governed'].__setitem__(0,row['governed'][0]+.01),
            lambda row:row['coverage']['payload'][2].pop(),
            lambda row:row['coverage']['payload'][2][4].__setitem__(0,-.1),
            lambda row:row['input90'].__setitem__(10,row['input90'][10]+.01),
            lambda row:row['input90'].__setitem__(37,row['input90'][37]+.01),
            lambda row:row.update(admitted=False),
            lambda row:row['reference_after'].update(height_reference_m=2.),
            lambda row:row['adoption'].update(accepted=False),
            lambda row:row['adoption'].update(actual_time=row['now']+.05)]
        for index, change in enumerate(changes):
            with self.subTest(index=index):
                row = copy.deepcopy(self.row); change(row)
                with self.assertRaises((audit.Rejected,AssertionError,KeyError,IndexError,TypeError)):
                    self.verify(row)


if __name__ == '__main__': unittest.main()

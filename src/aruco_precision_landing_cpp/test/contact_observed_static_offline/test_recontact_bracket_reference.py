"""Strict recontact brackets on saved frames from the frozen-command replay."""
from fractions import Fraction as F
import json
from pathlib import Path
import unittest

import validated_defect_reference as defect

core = defect.core
fixture = json.loads(Path(__file__).with_name('recontact_bracket_observed_fixture.json').read_bytes())


class RecontactBracketTest(unittest.TestCase):
    def check_step(self, case, *, tighten=False):
        physical, contact, motion = (fixture[key] for key in ('physical', 'contact', 'motion'))
        control = fixture['controls'][str(case['hold_index'])]
        frame = defect.unpacked_evidence(case['frame'])
        begin, duration = F(case['begin']), F(case['duration'])
        options = {'tighten_recontact_bracket': True} if tighten else {}
        rows, _, _, event, _ = defect.hybrid_contact_segment(
            frame, control, physical, contact, motion, begin, duration, case['active'], **options)
        self.assertEqual(event['feet'], [case['foot']])
        self.assertTrue(event['event_time_drift_propagated'])
        self.assertEqual(rows[-1]['input_coordinate_frame'], case['frame'])
        self.assertTrue(rows[-1]['coordinate_reset_only_for_isolated_physical_gap_event'])

        start = defect.physical_box(frame)
        active = core.retained_active_feet(start, physical, contact, motion, case['active'])
        old_modes = core.constrained_modes(start, control, physical, contact, motion, active)
        extension = core.validated_step(start, control, physical, contact, motion, duration, fixed_modes=old_modes)
        crossing = event['feet']
        gap_at_left = core.geometry(core.decoded(rows[-1]['start']), physical, motion)[2]
        end_state = core.taylor_value(extension, core.I(F(event['right_exact']) - begin))
        gap_at_right = core.geometry(end_state, physical, motion)[2]
        self.assertTrue(all(gap_at_left[i][2].lo > 0 for i in crossing))
        self.assertTrue(any(gap_at_right[i][2].hi <= 0 for i in crossing))
        self.assertLess(event['newton_isolation']['iterations'], 128)
        root = core.I.read(event['time'])
        self.assertLessEqual(root.hi - root.lo, core.EVENT_WIDTH)
        return root.hi - root.lo

    def test_narrows_an_already_accepted_bridge_before_it_widens_later_frames(self):
        old_width = self.check_step(fixture['foot0'])
        new_width = self.check_step(fixture['foot0'], tighten=True)
        self.assertLess(new_width, old_width)

    def test_recovers_a_strict_bracket_after_an_ambiguous_midpoint(self):
        with self.assertRaisesRegex(core.Rejected, 'INHERITED_ROOT_EXCEEDS_ORIGINAL_ACCEPTANCE_WIDTH'):
            self.check_step(fixture['foot3'])
        self.check_step(fixture['foot3'], tighten=True)

    def test_still_rejects_a_saved_frame_with_an_overwide_root_set(self):
        with self.assertRaisesRegex(core.Rejected, 'INHERITED_ROOT_EXCEEDS_ORIGINAL_ACCEPTANCE_WIDTH'):
            self.check_step(fixture['overwide'], tighten=True)


if __name__ == '__main__':
    unittest.main()

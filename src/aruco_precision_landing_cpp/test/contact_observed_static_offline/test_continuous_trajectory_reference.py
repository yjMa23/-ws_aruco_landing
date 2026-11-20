"""解析解、原独立RHS及损坏包含证据的回归。"""
from fractions import Fraction as F
import math
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

import continuous_trajectory_reference as proof


def model():
    physical = [1.5, 9.81, .025, .03, .045, 0, 0, 0, .02, -.01, .03,
                0, 0, .227, 0, 0, 0, -.125, -.132, .227,
                .125, -.132, .227, -.125, .132, .227, .125, .132, .227,
                1.2, 1.2, .15, .0001]
    return physical, [4000, 35, .5, .005, .04], dict(mode=0, origin=[0, 0, 0])


def recontact_case(single_foot):
    p, c, motion = model()
    p[8:11] = [0, 0, 0]
    p[19] += 1e-6; p[25] += 1e-6
    if single_foot:
        p[28] -= 20e-6
    x = list(map(proof.I, [0, 0, -.22700075, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]))
    return x, [14.615, 0, 0, 0], p, c, motion, F(1025), F(1, 1000), [0, 2]


class ArithmeticTest(unittest.TestCase):
    def test_fixed_binary_operations_round_outward(self):
        a, b = proof.I(F(1, 3)), proof.I(F(-2, 7), F(4, 9))
        for result, exact in [(a + b, (F(1, 3)-F(2, 7), F(1, 3)+F(4, 9))),
                              (a*b, (F(-2, 21), F(4, 27))),
                              (a/proof.I(7), (F(1, 21), F(1, 21)))]:
            self.assertLessEqual(result.lo, exact[0])
            self.assertGreaterEqual(result.hi, exact[1])
            self.assertLess(exact[0]-result.lo, F(1, 10**25))
            self.assertLess(result.hi-exact[1], F(1, 10**25))

    def test_sqrt_and_normalization_are_verified_by_exact_squares(self):
        r = proof.I(2).sqrt()
        self.assertLessEqual(r.lo*r.lo, 2)
        self.assertGreaterEqual(r.hi*r.hi, 2)
        q = proof.normalize([proof.I(1), proof.I(.002), proof.I(-.003), proof.I(0)])
        norm = sum((x*x for x in q), proof.I(0))
        self.assertTrue(norm.contains(1))
        with self.assertRaises(proof.Rejected):
            proof.normalize([proof.I(0)]*4)

    def test_nonfinite_and_zero_divisor_rejected(self):
        for bad in [math.nan, math.inf, -math.inf]:
            with self.assertRaises(proof.Rejected): proof.I(bad)
        with self.assertRaises(proof.Rejected): proof.I(1)/proof.I(-1, 1)


class ContinuousKernelTest(unittest.TestCase):
    def test_external_stop_request_seals_original_blocker_and_invalid_request_fails_closed(self):
        with tempfile.TemporaryDirectory(dir='/home/j') as directory:
            path = Path(directory)/'stop.json'
            with patch.dict(os.environ, CONTACT_OBSERVED_STATIC_STOP_FILE=str(path)):
                proof.check_deadline()
                path.write_text('{"first_blocker":"BLOCKED_STORAGE"}\n')
                with self.assertRaisesRegex(proof.Rejected, '^BLOCKED_STORAGE$'): proof.check_deadline()
                path.write_text('{"first_blocker":false}\n')
                with self.assertRaisesRegex(proof.Rejected, 'INVALID_WORK_STOP_REQUEST'): proof.check_deadline()

    def test_expired_registered_deadline_returns_partial_proof_without_running(self):
        p, c, motion = model()
        packet = dict(schema='observed_static_continuous_input_v1', case_identity='a'*64,
                      initial=[0, 0, -5, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0],
                      physical=p, contact=c, motion=motion, origin=0., end=.001,
                      initial_set_semantics='FROZEN_SYNTHETIC_POINT_NORMALIZED_QUATERNION',
                      holds=[dict(begin=0., end=.001, control=[0, 0, 0, 0])])
        with patch.dict(os.environ, CONTACT_OBSERVED_STATIC_WORK_DEADLINE_UTC='2000-01-01T00:00:00Z'):
            result = proof.trajectory(packet)
        self.assertFalse(result['full_model_trajectory_enclosure_proven'])
        self.assertEqual(result['reason'], 'BLOCKED_BUDGET')
        self.assertEqual(result['segments'], [])
    def test_free_zero_rate_matches_exact_ballistic_polynomial(self):
        p, _, _ = model()
        x = list(map(proof.I, [0, 0, -5, .2, -.1, .3, 1, 0, 0, 0, 0, 0, 0]))
        y = proof.free_flow(x, [12., 0, 0, 0], p, proof.I(F(3, 2)))
        a = F(p[1])-F(12.)/F(p[0])
        expected = [F(.2)*F(3, 2), F(-.1)*F(3, 2),
                    F(-5)+F(.3)*F(3, 2)+a*F(9, 8),
                    F(.2), F(-.1), F(.3)+a*F(3, 2)]
        for got, exact in zip(y, expected): self.assertTrue(got.contains(exact))

    def test_free_nonzero_rate_has_rodrigues_integral_and_quaternion(self):
        p, _, _ = model()
        x = list(map(proof.I, [0, 0, -5, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]))
        y = proof.free_flow(x, [12., .4, 0, 0], p, proof.I(.2))
        w, t, thrust = .4, .2, 12/p[0]
        expected = [0, thrust*(t/w-math.sin(w*t)/w**2),
                    -5+p[1]*t*t/2-thrust*(1-math.cos(w*t))/w**2,
                    0, thrust*(1-math.cos(w*t))/w,
                    p[1]*t-thrust*math.sin(w*t)/w,
                    math.cos(w*t/2), math.sin(w*t/2), 0, 0]
        for got, value in zip(y, expected):
            self.assertLessEqual(float(got.lo)-2e-13, value)
            self.assertGreaterEqual(float(got.hi)+2e-13, value)
        self.assertTrue(y[10].contains(F(.4)))

    def test_contact_rhs_matches_all_original_thirteen_equations(self):
        p, c, motion = model()
        x = np.array([.01, -.02, -.19702, .001, -.002, .003,
                      1., .00001, -.00002, .00001, .001, -.002, .003])
        u = [14.6, 0, 0, 0]
        original = proof.original.evaluate(x, np.array(u), np.array(u), np.array(p),
                                           np.array(c), motion, 0., True, False)['derivative']
        derivative, modes = proof.contact_rhs(list(map(proof.I, x)), u, p, c, motion)
        self.assertEqual(len(modes), 4)
        for got, value in zip(derivative, original):
            self.assertLessEqual(float(got.lo)-2e-12, value)
            self.assertGreaterEqual(float(got.hi)+2e-12, value)

    def test_validated_picard_taylor_encloses_free_fall_in_contact_history(self):
        p, c, motion = model()
        x = list(map(proof.I, [0, 0, -5, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]))
        h = F(1, 1000)
        step = proof.validated_step(x, [0, 0, 0, 0], p, c, motion, h)
        self.assertTrue(step['end'][2].contains(F(-5)+F(p[1])*h*h/2))
        self.assertTrue(step['end'][5].contains(F(p[1])*h))
        self.assertGreaterEqual(step['order'], 2)
        self.assertTrue(all(y.interior_contains(z) for y, z in zip(step['tube'], step['picard_image'])))

    def test_contact_boundary_is_enclosed_as_modes_not_smoothed(self):
        p, c, motion = model()
        x = list(map(proof.I, [0, 0, -.197, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]))
        x[2] = proof.I(-.197-1e-7, -.197+1e-7)
        derivative, modes = proof.contact_rhs(x, [14.615, 0, 0, 0], p, c, motion)
        self.assertIn('MIXED', modes)
        self.assertGreater(derivative[5].hi, derivative[5].lo)
        step = proof.validated_step(x, [14.615, 0, 0, 0], p, c, motion, F(1, 10**7))
        self.assertEqual(step['order'], 1)

    def test_first_touch_isolated_for_all_four_feet(self):
        p, c, motion = model()
        x = list(map(proof.I, [0, 0, -.198, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]))
        parts, end, event = proof.free_segment(x, [p[0]*p[1], 0, 0, 0], p, c, motion, F(0), F(1, 2))
        self.assertIsNotNone(event)
        self.assertEqual(event['feet'], [0, 1, 2, 3])
        event_time = proof.I.read(event['time'])
        expected = (F(-.03)+F(.227)+F(-.198))/-F(.005)
        self.assertTrue(event_time.contains(expected))
        self.assertLessEqual(event_time.hi-event_time.lo, proof.EVENT_WIDTH)
        self.assertEqual(parts[0]['begin'], proof.I(0).exact())
        self.assertLess(end[2].hi-end[2].lo, F(1, 10**18))

    def test_inherited_root_set_is_not_shrunk_to_internal_solver_target(self):
        p, c, motion = model(); p[8:11] = [0, 0, 0]
        center = -F(.227)-F(1, 1000); spread = F(1, 10**15)
        x = list(map(proof.I, [0, 0, center, 0, 0, F(.005), 1, 0, 0, 0, 0, 0, 0]))
        x[2] = proof.I(center-spread, center+spread)
        _, _, event = proof.free_segment(x, [F(p[0])*F(p[1]), 0, 0, 0], p, c, motion,
                                         F(0), F(3, 10), root_target=F(1, 10**20))
        time = proof.I.read(event['time'])
        self.assertFalse(event['target_reached'])
        self.assertLessEqual(time.hi-time.lo, proof.EVENT_WIDTH)
        self.assertGreater(time.hi-time.lo, F(1, 10**20))
        self.assertTrue(time.contains((F(1, 1000)-spread)/F(.005)))
        self.assertTrue(time.contains((F(1, 1000)+spread)/F(.005)))
        self.assertTrue(event['newton_isolation']['complete_earliest_root_enclosure_proven'])

    def test_complete_free_trajectory_is_recomputed_and_lost_segment_rejected(self):
        p, c, motion = model()
        packet = dict(schema='observed_static_continuous_input_v1', case_identity='a'*64,
                      initial=[0, 0, -5, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0],
                      physical=p, contact=c, motion=motion, origin=0., end=.002,
                      initial_set_semantics='FROZEN_SYNTHETIC_POINT_NORMALIZED_QUATERNION',
                      holds=[dict(begin=0., end=.001, control=[0, 0, 0, 0]),
                             dict(begin=.001, end=.002, control=[0, 0, 0, 0])])
        report = proof.trajectory(packet)
        self.assertTrue(report['full_model_trajectory_enclosure_proven'])
        self.assertTrue(proof.verify_trajectory(packet, report))
        report['segments'][0]['hold_index'] = 0.0
        with self.assertRaisesRegex(proof.Rejected, 'CONTINUOUS_PROOF_RECOMPUTATION_MISMATCH'):
            proof.verify_trajectory(packet, report)
        report['segments'][0]['hold_index'] = 0
        report['segments'].pop()
        with self.assertRaises(proof.Rejected): proof.verify_trajectory(packet, report)

    def test_proven_event_side_constraint_avoids_spurious_inactive_force_branch(self):
        p, c, motion = model()
        p[8:11] = [0, 0, 0]
        x = list(map(proof.I, [0, 0, -.227, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]))
        x[2] = proof.I(-F(.227)-F(1, 10**14), -F(.227)+F(1, 10**14))
        naive = proof.validated_step(x, [14.615, 0, 0, 0], p, c, motion, F(1, 10000))
        constrained = proof.validated_step(x, [14.615, 0, 0, 0], p, c, motion,
                                            F(1, 10000), active_feet=[0, 1, 2, 3])
        self.assertEqual(naive['order'], 1)
        self.assertEqual(constrained['order'], proof.ORDER)
        self.assertTrue(constrained['one_sided_mode_invariant_proven'])
        self.assertLess(constrained['end'][5].hi-constrained['end'][5].lo,
                        (naive['end'][5].hi-naive['end'][5].lo)/100)

    def test_zero_force_rising_crossing_drops_event_side_history(self):
        p, c, motion = model()
        p[8:11] = [0, 0, 0]
        x = list(map(proof.I, [0, 0, -.227, 0, 0, -.005, 1, 0, 0, 0, 0, 0, 0]))
        x[2] = proof.I(-F(.227)-F(1, 10**14), -F(.227)+F(1, 10**14))
        rows, end, _, event = proof.contact_segment(x, [14.615, 0, 0, 0], p, c, motion,
            F(0), F(1, 10000), active_feet=[0, 1, 2, 3])
        self.assertIsNone(event)
        self.assertEqual(rows[-1]['modes'], ['ZERO']*4)
        self.assertEqual(rows[-1]['active_feet_after'], [])
        self.assertGreater(proof.geometry(end, p, motion)[2][0][2].lo, 0)
        for gap in [-1e-8, 1e-8]:
            point = np.array([0, 0, -.227-gap, 0, 0, -.005, 1, 0, 0, 0, 0, 0, 0])
            original = proof.original.evaluate(point, np.array([14.615, 0, 0, 0]),
                np.array([14.615, 0, 0, 0]), np.array(p), np.array(c), motion, 0., True, False)['derivative']
            independent, modes = proof.contact_rhs(list(map(proof.I, point)), [14.615, 0, 0, 0], p, c, motion)
            self.assertEqual(modes, ['ZERO']*4)
            for value, expected in zip(independent, original):
                self.assertLessEqual(float(value.lo)-2e-12, expected)
                self.assertGreaterEqual(float(value.hi)+2e-12, expected)

    def test_departed_event_history_cannot_force_later_positive_force_mode(self):
        p, c, motion = model()
        p[8:11] = [0, 0, 0]
        x = list(map(proof.I, [0, 0, -.22700001, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]))
        with self.assertRaises(proof.Rejected):
            proof.validated_step(x, [14.615, 0, 0, 0], p, c, motion,
                                 F(1, 10000), active_feet=[0, 1, 2, 3])

    def test_later_foot_activation_has_independent_root_time_and_state_drift(self):
        p, c, motion = model()
        p[8:11] = [0, 0, 0]
        # 足0/2比足1/3低1um；后两足的根必须从原RHS隔离，不能同首足提前激活。
        p[19] += 1e-6; p[25] += 1e-6
        x = list(map(proof.I, [0, 0, -.22700075, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]))
        rows, end, stamp, event = proof.contact_segment(x, [14.615, 0, 0, 0], p, c,
            motion, F(0), F(1, 1000), active_feet=[0, 2])
        self.assertIsNotNone(event)
        self.assertTrue(event['event_time_drift_propagated'])
        self.assertLessEqual(proof.I.read(event['time']).hi-proof.I.read(event['time']).lo, proof.EVENT_WIDTH)
        self.assertTrue(set(event['feet']).issubset({1, 3}))
        self.assertTrue(rows[0]['no_earlier_mode_event_proven'])

    def test_single_foot_bracket_callback_reuses_original_bridge(self):
        args = recontact_case(single_foot=True)
        _, _, p, _, motion, begin, duration, _ = args
        legacy_rows, legacy_end, legacy_stop, legacy_event = proof.contact_segment(*args)
        left, right = F(201283, 1342177280), F(20128301, 134217728000)
        certificate = dict(method='TEST_STRICT_TAYLOR_SIGNS', query_count=127)
        calls = []

        def bracket(step, modes, crossing, lo, hi):
            calls.append((lo, hi))
            self.assertEqual(crossing, [1])
            self.assertEqual(modes, ['POSITIVE', 'NONE', 'POSITIVE', 'NONE'])
            left_gaps = proof.geometry(proof.taylor_value(step, proof.I(left)), p, motion)[2]
            right_gaps = proof.geometry(proof.taylor_value(step, proof.I(right)), p, motion)[2]
            self.assertGreater(left_gaps[1][2].lo, 0)
            self.assertLessEqual(right_gaps[1][2].hi, 0)
            return left, right, certificate

        rows, end, stop, event = proof.contact_segment(*args, tighten_recontact_bracket=True, root_bracket=bracket)
        self.assertEqual(calls, [(F(0), duration)])
        self.assertEqual(stop, begin+right)
        self.assertEqual(stop, legacy_stop)
        self.assertEqual(event, dict(legacy_event, newton_isolation=certificate))
        self.assertEqual(rows, legacy_rows[:-1]+[dict(legacy_rows[-1], event=event)])
        self.assertEqual(proof.encoded(end), proof.encoded(legacy_end))

    def test_root_bracket_is_ignored_for_multiple_crossings(self):
        args = recontact_case(single_foot=False)
        legacy_rows, legacy_end, legacy_stop, legacy_event = proof.contact_segment(*args)
        self.assertEqual(legacy_event['feet'], [1, 3])

        def bracket(*args):
            self.fail('A multi-foot event must use the original bracket')

        rows, end, stop, event = proof.contact_segment(*args, root_bracket=bracket)
        self.assertEqual((rows, proof.encoded(end), stop, event),
                         (legacy_rows, proof.encoded(legacy_end), legacy_stop, legacy_event))

    def test_single_foot_callback_rejects_invalid_brackets_and_query_counts(self):
        args = recontact_case(single_foot=True)
        left, right = F(201283, 1342177280), F(20128301, 134217728000)
        cases = [
            (float(left), right, {'query_count': 1}, 'CONTACT_ROOT_BRACKET_INVALID'),
            (right, left, {'query_count': 1}, 'CONTACT_ROOT_BRACKET_INVALID'),
            (left, left, {'query_count': 1}, 'CONTACT_ROOT_BRACKET_INVALID'),
            (-right, -left, {'query_count': 1}, 'CONTACT_ROOT_BRACKET_INVALID'),
            (args[6]+left, args[6]+right, {'query_count': 1}, 'CONTACT_ROOT_BRACKET_INVALID'),
            (left, left+proof.EVENT_WIDTH, {'query_count': 1}, 'INHERITED_ROOT_EXCEEDS_ORIGINAL_ACCEPTANCE_WIDTH'),
        ]
        cases.extend((left, right, {'query_count': count}, 'REGISTERED_ROOT_ITERATION_LIMIT')
                     for count in (0, -1, 128, True, 1.0, None))
        for lo, hi, certificate, reason in cases:
            with self.subTest(lo=lo, hi=hi, certificate=certificate):
                with self.assertRaisesRegex(proof.Rejected, reason):
                    proof.contact_segment(*args, root_bracket=lambda *_: (lo, hi, certificate))


if __name__ == '__main__': unittest.main()

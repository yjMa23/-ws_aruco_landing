#!/usr/bin/env python3
from dataclasses import replace
from pathlib import Path
import sys
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import qualify_causal_camera_linear_velocity_smoothing_fusion as subject
import evaluate_instantaneous_camera_twist_visual_deck_velocity as instant
import audit_causal_current_camera_linear_velocity_sources as audit


def sample(t, vx=1.0, release=1, reset=0):
    return instant.MotionSample(t, release, np.eye(3), (vx, 0.0, 0.0),
                                (0.0, 0.0, 0.0), 1, 1, reset, 0)


class SmoothingFusionTest(unittest.TestCase):
    def build(self, samples, vlp=(), t=0.045, receipt=10):
        return subject.construct_sources(samples, vlp, t, receipt, np.array([0., 0., .14]))

    def test_mean_noise_and_history_age(self):
        samples = [sample(i * .01, v) for i, v in enumerate([1., 1., 0., 2., 1.])]
        sources, failures = self.build(samples)
        np.testing.assert_allclose(sources['M3']['velocity'], [1., 0., 0.])
        np.testing.assert_allclose(sources['M5']['velocity'], [1., 0., 0.])
        self.assertAlmostEqual(sources['M3']['mean_age_s'], .015)
        self.assertEqual(failures['M9'], 'HISTORY_UNAVAILABLE')

    def test_varying_motion_is_not_retimestamped(self):
        sources, _ = self.build([sample(i * .01, i) for i in range(5)])
        self.assertEqual(sources['H0']['velocity'][0], 4.)
        self.assertEqual(sources['M3']['velocity'][0], 3.)
        self.assertAlmostEqual(sources['M3']['latest_age_s'], .005)

    def test_release_reset_staleness_and_span(self):
        samples = [sample(i * .01, reset=int(i >= 2)) for i in range(5)]
        samples += [sample(.043, 99., release=11, reset=1), sample(.05, 99., reset=1)]
        sources, _ = self.build(samples)
        self.assertIn('M3', sources)
        self.assertNotIn('M5', sources)
        self.assertEqual(sources['H0']['velocity'][0], 1.)
        self.assertEqual(self.build(samples, t=.10)[0], {})
        self.assertNotIn('M3', self.build([sample(-.2), sample(-.1), sample(.04)])[0])

    def test_fusion_and_camera_lever_arm(self):
        vo = replace(sample(.04, 2.), angular_velocity_body_frd_radps=(0., 1., 0.))
        vlp = audit.VlpSample(.03, 1, (4., 0., 0.), 0, 0)
        sources, _ = self.build([vo], [vlp])
        np.testing.assert_allclose(sources['F0']['velocity'], [3.14, 0., 0.])
        for bad in [replace(vlp, sample_time_s=.01), replace(vlp, effective_release_ns=11),
                    replace(vlp, velocity_ned_mps=(float('nan'), 0., 0.))]:
            self.assertNotIn('F0', self.build([vo], [bad])[0])

    def test_nonfinite_time_and_angular_rate_rejected(self):
        self.assertEqual(self.build([sample(.04)], t=float('nan'))[0], {})
        invalid = replace(sample(.04), angular_velocity_body_frd_radps=(float('nan'), 0., 0.))
        self.assertEqual(self.build([invalid])[0], {})

    def test_correlation_zero_variance_and_equal_errors(self):
        result = subject.error_correlation(np.ones((3, 2)), np.ones((3, 2)))
        self.assertEqual(result['pearson_xy'], [None, None])
        result = subject.error_correlation(np.array([[0., 0.], [1., 2.], [2., 4.]]),
                                           np.array([[0., 0.], [1., 2.], [2., 4.]]))
        np.testing.assert_allclose(result['pearson_xy'], [1., 1.])
        self.assertEqual(result['difference_rms_mps'], 0.)

    def test_source_gate_prevents_solver_use(self):
        with patch.object(subject.residual, '_branch_candidate', side_effect=AssertionError('must not solve')):
            self.assertEqual(subject.score_deck([], [], 982, False)['status'], 'NOT_RUN_SOURCE_GATE')

    def test_selection_and_provenance_precedence(self):
        qualified = {'M3': True, 'M5': True, 'M9': True, 'F0': False}
        scores = {'M3': .0750015, 'M5': .0750008, 'M9': .075, 'F0': .01}
        self.assertEqual(subject.select_candidate(qualified, scores), 'M5')
        self.assertIsNone(subject.select_candidate({}, scores))
        self.assertEqual(subject.classify(False, 'M5'), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, 'M5'), subject.DESIGN_SUPPORTED)
        self.assertEqual(subject.classify(True, None), subject.NOT_SUPPORTED)


if __name__ == '__main__':
    unittest.main()

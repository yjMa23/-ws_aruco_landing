#!/usr/bin/env python3
from pathlib import Path
from types import SimpleNamespace
import inspect
import json
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[3] / 'scripts'))
import qualify_instantaneous_visual_relative_velocity as subject


class RelativeFlowTest(unittest.TestCase):
    def test_heldout_manifest_requires_frozen_capture_and_safety(self):
        manifest = {'scenario': 'rigid_body_motion', 'seed': 1, 'environment': 'marine',
                    'git_dirty': False, 'git_commit': 'frozen', 'record_camera_debug': True,
                    'record_uav_gt_velocity': True, 'safety_passed': True,
                    'planar_board_passed': True, 'dynamic_landing_window_truth_gate_passed': True}
        self.assertTrue(all(subject.heldout_manifest_gates(manifest).values()))
        for key, value in [('seed', 2), ('git_dirty', True), ('scenario', 'combined'),
                           ('record_uav_gt_velocity', False), ('safety_passed', False)]:
            self.assertFalse(all(subject.heldout_manifest_gates({**manifest, key: value}).values()))
        self.assertFalse(all(subject.heldout_manifest_gates({}).values()))

    def test_heldout_support_uses_original_input_denominator(self):
        self.assertTrue(subject.heldout_support_gate(500, {'motion_sample': 5})['passed'])
        self.assertFalse(subject.heldout_support_gate(500, {'motion_sample': 6})['passed'])
        self.assertFalse(subject.heldout_support_gate(499, {})['passed'])
        self.assertAlmostEqual(subject.heldout_support_gate(500, {'motion_sample': 5})['retention'], 500 / 505)
        self.assertFalse(subject.heldout_support_gate(500, {'motion_sample': -1})['passed'])

    def test_heldout_manifest_failure_stops_before_bag_access(self):
        with tempfile.TemporaryDirectory() as directory:
            episode = Path(directory)
            (episode / 'manifest.json').write_text('{}')
            with patch.object(subject.residual, 'generate_runtime_origins', side_effect=AssertionError('no bag access')):
                result = subject.evaluate(episode, held_out=True)
        self.assertEqual(result['conclusion'], subject.HELDOUT_CAPTURE_FAILED)
        self.assertEqual(result['relative_velocity_scores']['status'], 'NOT_RUN_CAPTURE_GATE')

    def test_design_frozen_result_classification_unchanged(self):
        result = json.loads((Path(__file__).resolve().parents[3] / 'docs/results/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_QUALIFICATION.json').read_text())
        passed = subject.quality_pass(result['relative_velocity_scores'], sum(result['failures'].values()) + result['future_use_count'])
        self.assertEqual(subject.classify(result['provenance']['passed'], passed), result['conclusion'])

    def test_translation_cancels_with_rotation_and_lever_arm(self):
        rotation = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        u = np.array([.2, -.3, .1])
        omega = np.array([0., 1., 0.])
        lever = np.array([0., 0., .14])
        direct = subject.recover_relative_velocity(u, rotation, rotation, omega, lever, .01)
        for body in [np.zeros(3), np.array([5., -3., 2.])]:
            camera = body + rotation @ np.cross(omega, lever)
            absolute = subject.instant.recover_deck_velocity_ned(u, rotation, camera)
            np.testing.assert_allclose(direct, absolute - body, atol=1e-12)
        self.assertEqual(list(inspect.signature(subject.recover_relative_velocity).parameters),
                         ['relative_camera_velocity', 'rotation_ned_camera', 'rotation_ned_body',
                          'angular_velocity_body', 'camera_translation', 'motion_age_s'])

    def test_invalid_input_and_age(self):
        args = [np.zeros(3), np.eye(3), np.eye(3), np.zeros(3), np.array([0., 0., .14]), .01]
        for age in [-.01, .021, float('nan')]:
            self.assertIsNone(subject.recover_relative_velocity(*args[:-1], age))
        args[0] = np.array([float('inf'), 0., 0.])
        self.assertIsNone(subject.recover_relative_velocity(*args))
        args[0] = np.zeros(3)
        args[1] = np.zeros((3, 3))
        self.assertIsNone(subject.recover_relative_velocity(*args))

    def test_relative_truth_uses_common_time_and_corrected_body_point(self):
        native = SimpleNamespace(orientation_ned_frd_wxyz=(1., 0., 0., 0.),
                                 body_velocity_ned_mps=(1., 0., 0.),
                                 angular_velocity_body_frd_radps=(0., 1., 0.))
        with patch.object(subject.tracked, 'interpolate_truth', return_value=SimpleNamespace(linear_velocity=(2., 0., 0.))) as deck_query, \
             patch.object(subject.physical, 'interpolate_native_gt_sample_strict', return_value=(native, None)) as body_query:
            velocity = subject.relative_truth([], [], .7)
            np.testing.assert_allclose(velocity, [1.24, 0., 0.])
            self.assertEqual(deck_query.call_args.args[-1], .7)
            self.assertEqual(body_query.call_args.args[-1], .7)

    def test_lag_does_not_change_primary_error(self):
        records = [(i * .02, np.array([i * .02 + .05, 0., 0.])) for i in range(10)]
        with patch.object(subject, 'relative_truth', side_effect=lambda deck, body, t: np.array([t, 0., 0.])):
            result = subject.score_relative(records, [], [], 10)
        self.assertAlmostEqual(result['relative_velocity_rmse_mps'], .05)
        self.assertAlmostEqual(result['best_lag_s'], .05)
        self.assertAlmostEqual(result['best_lag_rmse_mps'], 0.)
        self.assertEqual(len(result['chronological_blocks']), 5)

    def test_missing_truth_and_gate_precedence(self):
        with patch.object(subject, 'relative_truth', return_value=None):
            result = subject.score_relative([(0., np.zeros(3))], [], [], 1)
        self.assertFalse(subject.quality_pass(result, 0))
        self.assertIsNone(result['relative_velocity_rmse_mps'])
        self.assertEqual(subject.classify(False, True), subject.PROVENANCE_MISMATCH)
        self.assertEqual(subject.classify(True, True), subject.DESIGN_SUPPORTED)
        self.assertEqual(subject.classify(True, False), subject.NOT_SUPPORTED)
        good = {'coverage': 1., 'relative_velocity_rmse_mps': .1,
                'relative_velocity_p95_mps': .2, 'worst_block_rmse_mps': .12,
                'best_lag_s': .05, 'gt_missing_count': 0}
        self.assertTrue(subject.quality_pass(good, 0))
        self.assertFalse(subject.quality_pass(good, 1))
        self.assertFalse(subject.quality_pass({**good, 'relative_velocity_rmse_mps': float('nan')}, 0))


if __name__ == '__main__':
    unittest.main()

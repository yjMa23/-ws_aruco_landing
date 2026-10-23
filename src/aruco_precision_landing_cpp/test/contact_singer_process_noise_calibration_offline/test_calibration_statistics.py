import struct
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.linalg import expm

from episode_evaluation import _flow, _records, _transition
from joint_calibration_math import SCENES, evaluate_test_cohort, freeze_bounds, test_episode as apply_test_gate


class FrozenJointCalibrationStatistics(unittest.TestCase):
    def setUp(self):
        self.protocol = {
            "seed_domains": {
                "calibration": {"base": 1510000000, "replica_min": 1, "replica_max": 99},
                "test": {"base": 1610000000, "replica_min": 1, "replica_max": 100},
            },
            "calibration": {"episodes_per_scene": 99, "rank": 99, "alpha": 0.01},
            "test": {"episodes_per_scene": 100, "minimum_joint_coverage_per_scene": 0.95},
            "development_scales_by_scene": {
                scene: (np.full((201, 4), index + 1, dtype=float)).tolist()
                for index, scene in enumerate(SCENES)
            }
        }

    def episodes(self):
        return [
            {
                "scene": scene,
                "seed": 1510000000 + scene_index * 100000 + replica,
                "score": float(replica),
                "role": "calibration",
                "support_gate_pass": True,
            }
            for scene_index, scene in enumerate(SCENES)
            for replica in range(1, 100)
        ]

    def test_rank99_uses_each_scene_maximum_without_pooling(self):
        result = freeze_bounds(self.episodes(), self.protocol)
        for scene_index, scene in enumerate(SCENES):
            self.assertEqual(result["quantiles"][scene], 99.0)
            self.assertTrue(np.array_equal(
                np.asarray(result["bounds_by_scene"][scene]),
                np.full((201, 4), 99.0 * (scene_index + 1)),
            ))
        self.assertTrue(np.array_equal(np.asarray(result["global_bounds"]), np.full((201, 4), 495.0)))

    def test_calibration_cohort_requires_exact_count_unique_seeds_and_support(self):
        rows = self.episodes()
        with self.assertRaises(ValueError):
            freeze_bounds(rows[:-1], self.protocol)
        rows = self.episodes()
        rows[1]["seed"] = rows[0]["seed"]
        with self.assertRaises(ValueError):
            freeze_bounds(rows, self.protocol)
        rows = self.episodes()
        rows[1]["seed"] += 500000
        with self.assertRaises(ValueError):
            freeze_bounds(rows, self.protocol)
        rows = self.episodes()
        rows[0]["support_gate_pass"] = False
        with self.assertRaises(ValueError):
            freeze_bounds(rows, self.protocol)

    def test_test_gate_is_joint_across_all_grids_and_channels(self):
        bounds = np.ones((201, 4))
        result = {"maxima": np.ones((201, 4)).tolist(), "support_gate_pass": True}
        self.assertTrue(apply_test_gate(result, bounds)["joint_inside"])
        result["maxima"][120][2] = 1.0000000001
        verdict = apply_test_gate(result, bounds)
        self.assertFalse(verdict["joint_inside"])
        self.assertEqual(verdict["violating_indices"], [[120, 2]])
        result["support_gate_pass"] = False
        self.assertFalse(apply_test_gate(result, bounds)["support_gate_pass"])

    def test_test_cohort_requires_exact_seeds_and_95_joint_supported_episodes(self):
        rows = [
            {
                "scene": scene,
                "seed": 1610000000 + scene_index * 100000 + replica,
                "role": "test",
                "support_gate_pass": True,
                "maxima": np.ones((201, 4)).tolist(),
            }
            for scene_index, scene in enumerate(SCENES)
            for replica in range(1, 101)
        ]
        artifact = {"global_bounds": np.ones((201, 4)).tolist()}
        self.assertTrue(evaluate_test_cohort(rows, self.protocol, artifact)["pass"])
        rows[0]["support_gate_pass"] = False
        self.assertFalse(evaluate_test_cohort(rows, self.protocol, artifact)["pass"])
        rows[0]["support_gate_pass"] = True
        for row in rows[:5]:
            row["maxima"][120][2] = 1.01
        self.assertTrue(evaluate_test_cohort(rows, self.protocol, artifact)["pass"])
        rows[5]["maxima"][120][2] = 1.01
        self.assertFalse(evaluate_test_cohort(rows, self.protocol, artifact)["pass"])
        rows[6]["seed"] += 500000
        with self.assertRaises(ValueError):
            evaluate_test_cohort(rows, self.protocol, artifact)

    def test_independent_transition_uses_selected_g005_spectrum(self):
        dt = 0.037
        f, q = _transition(dt)
        a = np.array([[0.0, 1.0, 0.0], [0.0, 0.0, 1.0], [0.0, 0.0, -4.0]])
        block = np.zeros((6, 6))
        block[:3, :3] = a
        block[3:, 3:] = -a.T
        block[2, 5] = 0.005**2
        exponential = expm(block * dt)
        expected_f = exponential[:3, :3]
        expected_q = exponential[:3, 3:] @ expected_f.T
        np.testing.assert_allclose(f, expected_f, atol=2e-15, rtol=0.0)
        np.testing.assert_allclose(q, (expected_q + expected_q.T) * 0.5, atol=2e-15, rtol=0.0)

    def test_independent_dense_flow_preserves_anchor_contract(self):
        left = np.zeros(20)
        left[0] = 0.2
        left[1:10] = np.arange(9, dtype=float) * 0.017
        left[10] = 1.0
        left[14:17] = [0.1, -0.2, 0.05]
        left[17:20] = [-0.03, 0.01, 0.02]
        result = _flow(left, 0.025)
        self.assertAlmostEqual(result[0], 0.225, places=15)
        self.assertAlmostEqual(np.linalg.norm(result[10:14]), 1.0, places=15)
        np.testing.assert_allclose(result[14:17], left[14:17] + 0.025 * left[17:20], atol=1e-15, rtol=0.0)

    def test_development_binary_ticks_restart_for_each_episode(self):
        with tempfile.TemporaryDirectory() as temporary:
            path = Path(temporary) / "coarse.bin"
            with path.open("wb") as output:
                output.write(b"SINGER_COARSE_V1\n")
                for tick in (0, 1, 2, 0, 1, 2):
                    output.write(struct.pack("<II", tick, 1))
                    output.write(np.zeros(20, dtype="<f8").tobytes())
            rows = _records(path, b"SINGER_COARSE_V1\n", 1, frame_count=6, tick_period=3)
        self.assertEqual(len(rows), 6)


if __name__ == "__main__":
    unittest.main(verbosity=2)

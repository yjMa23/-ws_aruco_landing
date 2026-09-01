#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_velocity_source_architecture import (  # noqa: E402
    DOMINATES,
    MIXED,
    NOT_SUPPORTED,
    PROVENANCE_FAILURE,
    classify,
    inject_velocity_source_queries,
    parse_velocity_source_output,
)


class DeckMotionVelocitySourceArchitectureTest(unittest.TestCase):
    def test_injects_acceleration_and_velocity_queries_after_predict(self) -> None:
        replay = "CONFIG 1\nPREDICT 7 12.5\nPREDICT 8 12.6\n"
        augmented = inject_velocity_source_queries(replay)
        self.assertIn("PREDICT 7 12.5\nACCEL_SOURCE 7\nVELOCITY_SOURCE 7\n", augmented)
        self.assertIn("PREDICT 8 12.6\nACCEL_SOURCE 8\nVELOCITY_SOURCE 8\n", augmented)

    def test_parses_valid_velocity_source(self) -> None:
        text = "V\t7\t1\t12.5\t1\t1\t2\t3\t0.1\t0.2\t0.3\t4\t5\t6\n"
        records = parse_velocity_source_output(text)
        record = records[7]
        self.assertTrue(record.valid)
        self.assertTrue(record.fit_valid)
        self.assertEqual(record.kf_velocity_ned_mps, (1.0, 2.0, 3.0))
        self.assertEqual(record.kf_velocity_variance_ned_mps2, (0.1, 0.2, 0.3))
        self.assertEqual(record.fitted_velocity_ned_mps, (4.0, 5.0, 6.0))

    def test_parses_invalid_record(self) -> None:
        records = parse_velocity_source_output("V\t3\t0\n")
        self.assertFalse(records[3].valid)
        self.assertIsNone(records[3].kf_velocity_ned_mps)

    def test_rejects_negative_covariance(self) -> None:
        text = "V\t7\t1\t12.5\t1\t1\t2\t3\t-0.1\t0.2\t0.3\t4\t5\t6\n"
        with self.assertRaises(RuntimeError):
            parse_velocity_source_output(text)

    def test_classification_supported(self) -> None:
        episodes = [{"dominance_pass": True}, {"dominance_pass": True}]
        self.assertEqual(classify(episodes, True), DOMINATES)

    def test_classification_not_supported(self) -> None:
        episodes = [{"dominance_pass": False}, {"dominance_pass": False}]
        self.assertEqual(classify(episodes, True), NOT_SUPPORTED)

    def test_classification_mixed(self) -> None:
        episodes = [{"dominance_pass": True}, {"dominance_pass": False}]
        self.assertEqual(classify(episodes, True), MIXED)

    def test_classification_provenance_failure(self) -> None:
        episodes = [{"dominance_pass": True}, {"dominance_pass": True}]
        self.assertEqual(classify(episodes, False), PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()

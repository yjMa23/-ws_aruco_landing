#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_acceleration_source_architecture import (  # noqa: E402
    DOMINANT,
    KF_NOT_SUPPORTED,
    MIXED,
    PROVENANCE_FAILURE,
    AccelerationSourceRecord,
    classify,
    inject_acceleration_source_queries,
    parse_acceleration_source_output,
    select_causal_source,
    vector_metrics,
)


class DeckMotionAccelerationSourceArchitectureTest(unittest.TestCase):
    def test_injects_query_after_each_predict(self) -> None:
        replay = "CONFIG 1\nINPUT 1\nPREDICT 7 12.5\nPREDICT 8 12.6\n"
        augmented = inject_acceleration_source_queries(replay)
        self.assertIn("PREDICT 7 12.5\nACCEL_SOURCE 7\n", augmented)
        self.assertIn("PREDICT 8 12.6\nACCEL_SOURCE 8\n", augmented)

    def test_parser_accepts_valid_record(self) -> None:
        text = "A\t7\t1\t12.4\t1\t1\t2\t3\t4\t5\t6\t4\t5\t6\n"
        records = parse_acceleration_source_output(text)
        record = records[7]
        self.assertTrue(record.valid)
        self.assertTrue(record.fit_valid)
        self.assertEqual(record.kf_acceleration_ned_mps2, (1.0, 2.0, 3.0))
        self.assertEqual(record.fitted_acceleration_ned_mps2, (4.0, 5.0, 6.0))
        self.assertEqual(record.selected_acceleration_ned_mps2, (4.0, 5.0, 6.0))

    def test_parser_rejects_malformed_or_nonfinite_record(self) -> None:
        with self.assertRaises(RuntimeError):
            parse_acceleration_source_output("A\t1\t1\t0\t1\t1\t2\n")
        with self.assertRaises(RuntimeError):
            parse_acceleration_source_output(
                "A\t1\t1\t0\t1\t1\t2\t3\t4\t5\t6\tnan\t5\t6\n"
            )

    def test_causal_selection_rejects_future_publish_time(self) -> None:
        trajectories = [
            SimpleNamespace(index=0, bag_time_s=100.0, publish_time_s=10.0),
            SimpleNamespace(index=1, bag_time_s=100.001, publish_time_s=10.1),
        ]
        valid = lambda index: AccelerationSourceRecord(  # noqa: E731
            index, True, 9.9, True, (1.0, 0.0, 0.0), (2.0, 0.0, 0.0), (2.0, 0.0, 0.0)
        )
        selected = select_causal_source(
            trajectories, {0: valid(0), 1: valid(1)}, 100.001, 10.0
        )
        self.assertIsNotNone(selected)
        assert selected is not None
        self.assertEqual(selected.trajectory_index, 0)

    def test_vector_metrics_reports_vector_rmse(self) -> None:
        metrics = vector_metrics([(1.0, 0.0), (0.0, 2.0)], [(0.0, 0.0), (0.0, 0.0)])
        self.assertAlmostEqual(metrics["vector_error_mps2"]["rmse"], (2.5) ** 0.5)

    def test_classification_is_frozen(self) -> None:
        dominant = [
            {"kf_to_f0_rmse_ratio": 0.70, "k0_shared_feasible_count": 10, "f0_shared_feasible_count": 3},
            {"kf_to_f0_rmse_ratio": 0.75, "k0_shared_feasible_count": 4, "f0_shared_feasible_count": 1},
        ]
        not_supported = [
            {"kf_to_f0_rmse_ratio": 0.90, "k0_shared_feasible_count": 3, "f0_shared_feasible_count": 3},
            {"kf_to_f0_rmse_ratio": 0.80, "k0_shared_feasible_count": 1, "f0_shared_feasible_count": 1},
        ]
        mixed = [dict(dominant[0]), dict(not_supported[1])]
        self.assertEqual(classify(dominant, True), DOMINANT)
        self.assertEqual(classify(not_supported, True), KF_NOT_SUPPORTED)
        self.assertEqual(classify(mixed, True), MIXED)
        self.assertEqual(classify(dominant, False), PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()

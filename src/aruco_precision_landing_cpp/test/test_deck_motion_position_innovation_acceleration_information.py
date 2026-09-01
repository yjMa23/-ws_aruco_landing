#!/usr/bin/env python3
from __future__ import annotations

import math
import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_deck_motion_position_innovation_acceleration_information import (  # noqa: E402
    MIXED,
    NOT_SUPPORTED,
    PROVENANCE_FAILURE,
    STATUS_INITIALIZED,
    STATUS_UPDATED,
    SUPPORTED,
    FilterStateRecord,
    InputRecord,
    classify,
    inject_diagnostic_queries,
    latest_causal_innovation,
    parse_filter_state_output,
    projection_oracle,
    reconstruct_innovations,
)


class DeckMotionPositionInnovationAccelerationInformationTest(unittest.TestCase):
    def test_inserts_filter_state_before_input_and_accel_source_after_predict(self) -> None:
        replay = "CONFIG 1\nINPUT 1 0 1 2 3 1 0 0 0 4 5 6\nPREDICT 7 1.1\n"
        augmented = inject_diagnostic_queries(replay)
        self.assertIn("CONFIG 1\nFILTER_STATE 0\nINPUT 1 0", augmented)
        self.assertIn("PREDICT 7 1.1\nACCEL_SOURCE 7\n", augmented)

    def test_parses_filter_state(self) -> None:
        record = parse_filter_state_output(
            "S\t4\t1\t2.5\t1\t2\t3\t4\t5\t6\t7\t8\t9\n"
        )[4]
        self.assertTrue(record.valid)
        self.assertEqual(record.position_ned_m, (1.0, 2.0, 3.0))
        self.assertEqual(record.velocity_ned_mps, (4.0, 5.0, 6.0))
        self.assertEqual(record.acceleration_ned_mps2, (7.0, 8.0, 9.0))
        self.assertFalse(parse_filter_state_output("S\t0\t0\n")[0].valid)

    def test_reconstructs_exact_uav_compensated_innovation(self) -> None:
        inputs = [
            InputRecord(0, 1.0, (10.0, 20.0, 0.0), (1.0, 2.0, 0.0)),
            InputRecord(1, 1.2, (10.39, 20.38, 0.0), (1.2, 1.8, 0.0)),
        ]
        states = {
            0: FilterStateRecord(0, False, None, None, None, None),
            1: FilterStateRecord(
                1,
                True,
                1.0,
                (10.0, 20.0, 0.0),
                (3.0, 4.0, 0.0),
                (2.0, -1.0, 0.0),
            ),
        }
        innovations, counters = reconstruct_innovations(
            inputs, states, [(1.0, STATUS_INITIALIZED), (1.2, STATUS_UPDATED)]
        )
        self.assertEqual(counters["rejected_count"], 0)
        self.assertEqual(len(innovations), 1)
        # N: p-=10 + 3*.2 + .5*2*.04 - .5*(1+1.2)*.2 = 10.42; r=-.03; q=-1.5
        # E: p-=20 + 4*.2 + .5*(-1)*.04 - .5*(2+1.8)*.2 = 20.40; r=-.02; q=-1.0
        self.assertAlmostEqual(innovations[0].innovation_xy_m[0], -0.03, places=12)
        self.assertAlmostEqual(innovations[0].innovation_xy_m[1], -0.02, places=12)
        self.assertAlmostEqual(innovations[0].q_xy_mps2[0], -1.5, places=12)
        self.assertAlmostEqual(innovations[0].q_xy_mps2[1], -1.0, places=12)

    def test_rejected_input_does_not_advance_last_accepted_uav_velocity(self) -> None:
        inputs = [
            InputRecord(0, 1.0, (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)),
            InputRecord(1, 1.1, (0.0, 0.0, 0.0), (9.0, 0.0, 0.0)),
            InputRecord(2, 1.2, (-0.2, 0.0, 0.0), (1.0, 0.0, 0.0)),
        ]
        states = {
            0: FilterStateRecord(0, False, None, None, None, None),
            1: FilterStateRecord(1, True, 1.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
            2: FilterStateRecord(2, True, 1.0, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (0.0, 0.0, 0.0)),
        }
        innovations, counters = reconstruct_innovations(
            inputs,
            states,
            [(1.0, STATUS_INITIALIZED), (1.1, 5), (1.2, STATUS_UPDATED)],
        )
        self.assertEqual(counters["rejected_count"], 1)
        self.assertEqual(len(innovations), 1)
        # Uses accepted UAV velocity 1.0, not rejected 9.0: p-=-0.2, so residual is zero.
        self.assertAlmostEqual(innovations[0].innovation_xy_m[0], 0.0, places=12)

    def test_latest_causal_innovation_never_uses_future(self) -> None:
        records = []
        for time_s in (1.0, 1.1, 1.2):
            records.append(
                type("R", (), {"sample_time_s": time_s})()
            )
        selected = latest_causal_innovation(records, 1.15, 1.30)  # type: ignore[arg-type]
        self.assertIsNotNone(selected)
        self.assertAlmostEqual(selected.sample_time_s, 1.1)  # type: ignore[union-attr]

    def test_projection_oracle_only_moves_in_positive_q_direction(self) -> None:
        oracle, gain, cosine, improving = projection_oracle((0.0, 0.0), (2.0, 0.0), (1.0, 0.0))
        self.assertEqual(oracle, (2.0, 0.0))
        self.assertAlmostEqual(gain, 2.0)
        self.assertAlmostEqual(cosine or 0.0, 1.0)
        self.assertTrue(improving)
        oracle2, gain2, _cosine2, improving2 = projection_oracle(
            (0.0, 0.0), (2.0, 0.0), (-1.0, 0.0)
        )
        self.assertEqual(oracle2, (0.0, 0.0))
        self.assertEqual(gain2, 0.0)
        self.assertFalse(improving2)
        self.assertTrue(math.isfinite(gain2))

    def test_classifications(self) -> None:
        self.assertEqual(classify([{"information_pass": True}, {"information_pass": True}], True), SUPPORTED)
        self.assertEqual(classify([{"information_pass": False}, {"information_pass": False}], True), NOT_SUPPORTED)
        self.assertEqual(classify([{"information_pass": True}, {"information_pass": False}], True), MIXED)
        self.assertEqual(classify([{"information_pass": True}, {"information_pass": True}], False), PROVENANCE_FAILURE)


if __name__ == "__main__":
    unittest.main()

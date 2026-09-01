#!/usr/bin/env python3
from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from validate_raw_visual_evidence_capture import (  # noqa: E402
    FAIL,
    PASS,
    classify_capture,
    nearest_pairing_diagnostics,
    stamp_sequence_diagnostics,
)


def sequence(rate_hz: float = 30.0, count: int = 60) -> dict:
    return stamp_sequence_diagnostics([1.0 + i / rate_hz for i in range(count)])


def pairing(coverage: float) -> dict:
    return {"coverage": coverage}


class RawVisualEvidenceCaptureTest(unittest.TestCase):
    def test_monotonic_sequence_passes(self) -> None:
        result = stamp_sequence_diagnostics([1.0, 1.1, 1.2])
        self.assertTrue(result["pass"])
        self.assertEqual(result["backward_count"], 0)

    def test_backward_timestamp_fails(self) -> None:
        result = stamp_sequence_diagnostics([1.0, 1.2, 1.1])
        self.assertFalse(result["pass"])
        self.assertEqual(result["backward_count"], 1)

    def test_duplicate_timestamp_is_reported_but_allowed(self) -> None:
        result = stamp_sequence_diagnostics([1.0, 1.0, 1.1])
        self.assertTrue(result["pass"])
        self.assertEqual(result["duplicate_count"], 1)

    def test_effective_rate_formula(self) -> None:
        result = stamp_sequence_diagnostics([1.0, 1.05, 1.10])
        self.assertAlmostEqual(result["effective_rate_hz"], 20.0)

    def test_nearest_pairing_selects_nearest_sample(self) -> None:
        result = nearest_pairing_diagnostics([1.10], [1.00, 1.11, 1.30], 0.05)
        self.assertEqual(result["paired_count"], 1)
        self.assertAlmostEqual(result["absolute_dt_s"]["max"], 0.01)

    def test_pairing_tolerance_boundary_is_inclusive(self) -> None:
        result = nearest_pairing_diagnostics([1.0], [1.05], 0.05)
        self.assertEqual(result["coverage"], 1.0)

    def test_pairing_outside_tolerance_is_missing(self) -> None:
        result = nearest_pairing_diagnostics([1.0], [1.051], 0.05)
        self.assertEqual(result["coverage"], 0.0)
        self.assertEqual(result["missing_count"], 1)

    def test_contract_passes_at_frozen_boundaries(self) -> None:
        conclusion, gates = classify_capture(
            sequence(20.0), sequence(20.0), sequence(20.0), pairing(0.99), pairing(0.95)
        )
        self.assertEqual(conclusion, PASS)
        self.assertTrue(all(gates.values()))

    def test_camera_info_coverage_failure(self) -> None:
        conclusion, _ = classify_capture(
            sequence(), sequence(), sequence(), pairing(0.989), pairing(1.0)
        )
        self.assertEqual(conclusion, FAIL)

    def test_debug_coverage_failure(self) -> None:
        conclusion, _ = classify_capture(
            sequence(), sequence(), sequence(), pairing(1.0), pairing(0.949)
        )
        self.assertEqual(conclusion, FAIL)

    def test_image_rate_failure(self) -> None:
        conclusion, _ = classify_capture(
            sequence(19.0), sequence(), sequence(), pairing(1.0), pairing(1.0)
        )
        self.assertEqual(conclusion, FAIL)

    def test_empty_stream_fails(self) -> None:
        empty = stamp_sequence_diagnostics([])
        conclusion, _ = classify_capture(
            empty, sequence(), sequence(), pairing(1.0), pairing(1.0)
        )
        self.assertEqual(conclusion, FAIL)


if __name__ == "__main__":
    unittest.main()

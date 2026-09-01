#!/usr/bin/env python3
"""ROS-free tests for Landing Window baseline false-open diagnosis helpers."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_landing_window_baseline_false_open_reproducibility import (  # noqa: E402
    CLASS_MULTI,
    CLASS_POSITION,
    CLASS_SPEED,
    CLASS_UNKNOWN,
    classification,
    flatten_yaml,
)


def metric(maximum: float | None) -> dict[str, float | int | None]:
    return {
        "count": 1 if maximum is not None else 0,
        "mean": maximum,
        "p50": maximum,
        "p95": maximum,
        "min": maximum,
        "max": maximum,
    }


def dwell(online_error: float | None, gt_error: float | None, online_speed: float | None, gt_speed: float | None) -> dict[str, object]:
    return {
        "online_horizontal_error_m": metric(online_error),
        "gt_horizontal_error_m": metric(gt_error),
        "online_relative_speed_mps": metric(online_speed),
        "gt_relative_speed_mps": metric(gt_speed),
    }


class LandingWindowFalseOpenDiagnosisTest(unittest.TestCase):
    def test_flatten_yaml_is_deterministic(self) -> None:
        value = {"node": {"b": 2, "a": {"x": 1}}, "list": [1, 2]}
        self.assertEqual(
            flatten_yaml(value),
            {"list": [1, 2], "node.a.x": 1, "node.b": 2},
        )

    def test_relative_speed_false_safe_classification(self) -> None:
        self.assertEqual(
            classification(dwell(0.12, 0.14, 0.13, 0.21)),
            CLASS_SPEED,
        )

    def test_horizontal_position_false_safe_classification(self) -> None:
        self.assertEqual(
            classification(dwell(0.12, 0.20, 0.13, 0.14)),
            CLASS_POSITION,
        )

    def test_multi_factor_classification(self) -> None:
        self.assertEqual(
            classification(dwell(0.12, 0.20, 0.13, 0.21)),
            CLASS_MULTI,
        )

    def test_unknown_when_online_gate_is_not_false_safe(self) -> None:
        self.assertEqual(
            classification(dwell(0.16, 0.20, 0.16, 0.21)),
            CLASS_UNKNOWN,
        )


if __name__ == "__main__":
    unittest.main()

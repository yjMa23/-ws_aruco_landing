#!/usr/bin/env python3
"""Contracts for fixed-lag control-authority residual-readiness diagnosis."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_fixed_lag_control_authority_residual_readiness import (  # noqa: E402
    nearest_authority_record,
)
from evaluate_fixed_lag_innovation_mpc_control_authority import (  # noqa: E402
    ControlAuthorityRecord,
    FIELD_COUNT,
    FIELD_NAMES,
)


def record(bag_time_s: float, query_time_s: float, sequence: int) -> ControlAuthorityRecord:
    values = [0.0] * FIELD_COUNT
    values[FIELD_NAMES.index("sequence")] = float(sequence)
    values[FIELD_NAMES.index("query_time_s")] = query_time_s
    return ControlAuthorityRecord(bag_time_s=bag_time_s, values=tuple(values))


class FixedLagControlAuthorityResidualReadinessTest(unittest.TestCase):
    def test_authority_pairing_uses_bag_receipt_time_not_ros_query_time(self) -> None:
        records = [
            record(1000.00, 25.00, 0),
            record(1000.05, 25.05, 1),
            record(1000.10, 25.10, 2),
        ]
        matched = nearest_authority_record(records, 1000.052)
        self.assertIsNotNone(matched)
        assert matched is not None
        self.assertEqual(matched.integer("sequence"), 1)

    def test_authority_pairing_fails_closed_outside_tolerance(self) -> None:
        records = [record(1000.00, 25.00, 0)]
        self.assertIsNone(nearest_authority_record(records, 1000.10))


if __name__ == "__main__":
    unittest.main()

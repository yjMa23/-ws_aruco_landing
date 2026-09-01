#!/usr/bin/env python3
"""Contracts for residual speed-headroom diagnosis classification."""

from __future__ import annotations

import sys
import unittest
from pathlib import Path

WORKSPACE = Path(__file__).resolve().parents[3]
SCRIPTS = WORKSPACE / "scripts"
if str(SCRIPTS) not in sys.path:
    sys.path.insert(0, str(SCRIPTS))

from diagnose_fixed_lag_control_authority_residual_speed_headroom import (  # noqa: E402
    CONTROL_AUTHORITY_LIMITED,
    O1,
    O2,
    O3,
    RECONSTRUCTION_LIMITED,
    classify,
    validate_paths,
)


def variant(mean: float, improving: float, worsening: float, binding: float) -> dict[str, object]:
    return {
        "paired_sample_count": 20,
        "scored_sample_count": 20,
        "solve_failure_count": 0,
        "command_contract_failure_count": 0,
        "acceleration_binding_count": 0,
        "increment_binding_count": 0,
        "binding_fraction": binding,
        "command_delta_from_v0_mps2": {"count": 20, "mean": 0.1, "p50": 0.1, "p95": 0.1, "max": 0.1},
        "v0_minus_variant_one_step_true_speed_reduction_mps": {
            "count": 20,
            "mean": mean,
            "p50": mean,
            "p95": mean,
            "max": mean,
        },
        "improving_fraction": improving,
        "worsening_fraction": worsening,
    }


def episode(name: str, o1: dict[str, object], o2: dict[str, object], o3: dict[str, object]) -> dict[str, object]:
    return {
        "episode": name,
        "tail_sample_count": 20,
        "v0_selected_control_replay_error_mps2": {"p95": 0.001},
        "v0_solve_failure_count": 0,
        "v0_command_contract_failure_count": 0,
        "variants": {O1: o1, O2: o2, O3: o3},
    }


class ResidualSpeedHeadroomContractTest(unittest.TestCase):
    def test_classifies_reconstruction_limited_when_o1_explains_o3(self) -> None:
        episodes = [
            episode(
                name,
                variant(0.010, 0.8, 0.0, 0.2),
                variant(0.001, 0.1, 0.0, 0.2),
                variant(0.011, 0.8, 0.0, 0.2),
            )
            for name in ("combined_s1_control", "rigid_body_motion_s1_control")
        ]
        conclusion, gate = classify(episodes)
        self.assertEqual(conclusion, RECONSTRUCTION_LIMITED)
        self.assertTrue(gate["provenance_gate_pass"])

    def test_classifies_control_authority_limited_when_oracle_is_bound_without_material_effect(self) -> None:
        episodes = [
            episode(
                name,
                variant(0.001, 0.0, 0.0, 0.3),
                variant(0.001, 0.0, 0.0, 0.3),
                variant(0.002, 0.0, 0.0, 0.7),
            )
            for name in ("combined_s1_control", "rigid_body_motion_s1_control")
        ]
        conclusion, _gate = classify(episodes)
        self.assertEqual(conclusion, CONTROL_AUTHORITY_LIMITED)

    def test_path_gate_rejects_non_design_episode(self) -> None:
        with self.assertRaises(ValueError):
            validate_paths(
                [
                    Path("/tmp/combined_s1_control/bag"),
                    Path("/tmp/rigid_body_motion_s2_control/bag"),
                ]
            )


if __name__ == "__main__":
    unittest.main()

#!/usr/bin/env python3
"""Independent symbolic-layout and semantic checks for the frozen Terminal NMPC contract."""

from __future__ import annotations

import argparse
import importlib.util
import json
import math
from pathlib import Path
import unittest

import casadi as ca
import numpy as np


ROOT = Path(__file__).resolve().parents[4]
GENERATOR = ROOT / "scripts" / "generate_terminal_nmpc_model.py"
SPEC = importlib.util.spec_from_file_location("terminal_codegen", GENERATOR)
if SPEC is None or SPEC.loader is None:
    raise RuntimeError("failed to load terminal model generator")
terminal_codegen = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(terminal_codegen)

CONFIG_PATH: Path | None = None


def config() -> dict:
    if CONFIG_PATH is None:
        raise RuntimeError("--config was not initialized")
    return json.loads(CONFIG_PATH.read_text(encoding="utf-8"))


def frozen_input(cfg: dict) -> np.ndarray:
    model = cfg["model"]
    w = np.zeros(70, dtype=float)
    r_bg = np.asarray(model["r_bg_body_m"], dtype=float)
    r_bc = np.asarray(model["r_bc_body_m"], dtype=float)
    w[0:3] = -(r_bc - r_bg) + np.array([0.0, 0.0, -0.2])
    w[6] = 1.0
    hover = float(model["mass_kg"]) * float(model["gravity_mps2"])
    w[10] = hover
    w[14] = hover
    # deck q_ND = RotX(pi) = [0,1,0,0] in wxyz.
    w[18 + 6 : 18 + 10] = [0.0, 1.0, 0.0, 0.0]
    p = np.zeros(33, dtype=float)
    inertia = np.asarray(model["inertia_com_body_kgm2"], dtype=float)
    p[0] = model["mass_kg"]
    p[1] = model["gravity_mps2"]
    p[2:8] = [
        inertia[0, 0],
        inertia[1, 1],
        inertia[2, 2],
        inertia[0, 1],
        inertia[0, 2],
        inertia[1, 2],
    ]
    p[8:11] = r_bg
    p[11:14] = r_bc
    p[14:17] = model["r_dc_deck_m"]
    p[17:29] = np.asarray(model["support_points_body_m"], dtype=float).reshape(-1)
    p[29] = model["deck_half_length_x_m"]
    p[30] = model["deck_half_width_y_m"]
    p[31] = model["restitution"]
    p[32] = model["smooth_positive_epsilon_mps"]
    w[37:70] = p
    return w


class SymbolicContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.cfg = config()
        cls.functions = terminal_codegen.build_functions(float(cls.cfg["model"]["dt_s"]))
        cls.all_fun = cls.functions["terminal_all"]
        cls.jac_fun = cls.functions["terminal_all_jac"]

    def test_frozen_layout_and_dimensions(self) -> None:
        self.assertEqual(terminal_codegen.NW, 70)
        self.assertEqual(terminal_codegen.NZ, 14)
        self.assertEqual(terminal_codegen.NX, 10)
        self.assertEqual(terminal_codegen.NU, 4)
        self.assertEqual(terminal_codegen.ND, 19)
        self.assertEqual(terminal_codegen.NP, 33)
        self.assertEqual(terminal_codegen.BLOCKS["terminal_margins"], (144, 186))
        w = frozen_input(self.cfg)
        y = np.asarray(self.all_fun(w)).reshape(-1)
        jac = np.asarray(self.jac_fun(w))
        self.assertEqual(y.shape, (186,))
        self.assertEqual(jac.shape, (186, 70))
        self.assertTrue(np.all(np.isfinite(y)))
        self.assertTrue(np.all(np.isfinite(jac)))

    def test_grid_and_backend_are_exactly_frozen(self) -> None:
        self.assertEqual(self.cfg["evidence"], "SYNTHETIC_DEVELOPMENT")
        self.assertEqual(self.cfg["prediction_contract"], "EXACT_SYNTHETIC_NODES")
        self.assertEqual(self.cfg["model"]["dt_s"], 0.05)
        self.assertEqual(self.cfg["model"]["horizon_steps"], 20)
        self.assertEqual(self.cfg["model"]["horizon_s"], 1.0)
        backend = self.cfg["offline_backend"]
        self.assertEqual(backend["casadi"], "3.6.7")
        self.assertEqual(backend["acados_tag"], "v0.4.0")
        self.assertEqual(
            backend["acados_commit"],
            "43354449192aa51557abda37d1bc17d907077354",
        )
        self.assertEqual(backend["integrator_type"], "DISCRETE")
        self.assertEqual(backend["nlp_solver_type"], "SQP")
        self.assertEqual(backend["hessian_approx"], "GAUSS_NEWTON")
        self.assertEqual(backend["qp_solver"], "PARTIAL_CONDENSING_HPIPM")
        self.assertEqual(backend["globalization"], "MERIT_BACKTRACKING")
        self.assertEqual(backend["qp_solver_cond_N"], 5)
        self.assertEqual(backend["qp_solver_ric_alg"], 0)

    def test_analytic_hover_and_zero_attitude_witness(self) -> None:
        y = np.asarray(self.all_fun(frozen_input(self.cfg))).reshape(-1)
        np.testing.assert_allclose(y[3:6], np.zeros(3), atol=1e-12, rtol=0.0)
        np.testing.assert_allclose(y[6:10], np.zeros(4), atol=1e-12, rtol=0.0)
        np.testing.assert_allclose(y[30:33], np.zeros(3), atol=1e-12, rtol=0.0)
        # 20 cm pre-contact gap must remain positive rather than being clipped.
        for base in (39, 45, 51, 57):
            self.assertGreater(y[base + 2], 0.0)

    def test_q_sign_physics_is_equivalent(self) -> None:
        positive = frozen_input(self.cfg)
        negative = positive.copy()
        negative[6:10] *= -1.0
        y_pos = np.asarray(self.all_fun(positive)).reshape(-1)
        y_neg = np.asarray(self.all_fun(negative)).reshape(-1)
        # Quaternion coordinates in dynamics may flip sign; physical blocks must not.
        np.testing.assert_allclose(y_pos[24:], y_neg[24:], atol=1e-10, rtol=0.0)

    def test_terminal_has_no_u_n_dependency(self) -> None:
        w = frozen_input(self.cfg)
        w[10:14] = [self.cfg["model"]["mass_kg"] * self.cfg["model"]["gravity_mps2"], 0.1, -0.05, 0.02]
        w[14:18] = [w[10] + 1.0, -0.3, 0.2, -0.1]
        jac = np.asarray(self.jac_fun(w))
        terminal_rows = list(range(90, 105)) + list(range(144, 186))
        maximum = np.max(np.abs(jac[np.ix_(terminal_rows, range(14, 18))]))
        self.assertLessEqual(maximum, 1e-14)

    def test_small_angle_branch_is_finite_and_domain_is_not_near_pi(self) -> None:
        w = frozen_input(self.cfg)
        for angle in (0.0, 1e-12, 1e-8, 0.1):
            q = np.array([math.cos(angle / 2), math.sin(angle / 2), 0.0, 0.0])
            w[6:10] = q
            y = np.asarray(self.all_fun(w)).reshape(-1)
            self.assertTrue(np.all(np.isfinite(y)))
        self.assertLessEqual(
            self.cfg["constraints"]["so3_domain_rad"],
            2.0 * math.pi / 3.0 + 1e-15,
        )
        self.assertLess(self.cfg["constraints"]["so3_domain_rad"], math.pi)

    def test_scope_guards_exclude_online_evidence(self) -> None:
        guards = self.cfg["scope_guards"]
        self.assertEqual(guards["px4_thrust_mapping"], "NOT_INCLUDED")
        self.assertEqual(guards["px4_rate_lag"], "NOT_INCLUDED")
        self.assertEqual(guards["prediction_uncertainty"], "NOT_INCLUDED")
        self.assertEqual(guards["gazebo_ground_truth_future_trajectory"], "NOT_INCLUDED")
        self.assertEqual(
            guards["composite_vehicle_dynamics"],
            "COMPOSITE_VEHICLE_DYNAMICS_NOT_QUALIFIED",
        )


def main() -> int:
    global CONFIG_PATH
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    args, unittest_args = parser.parse_known_args()
    CONFIG_PATH = Path(args.config).resolve()
    if unittest_args:
        raise ValueError(f"unsupported unittest arguments: {unittest_args}")
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(SymbolicContractTest)
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if result.wasSuccessful() else 1


if __name__ == "__main__":
    raise SystemExit(main())

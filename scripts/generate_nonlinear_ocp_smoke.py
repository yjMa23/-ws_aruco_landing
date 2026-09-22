#!/usr/bin/env python3
"""Generate and build the real acados nonlinear OCP used only for readiness smoke tests."""

from __future__ import annotations

import argparse
import hashlib
import json
import os
from pathlib import Path
import subprocess

import casadi as ca
import numpy as np
from acados_template import AcadosModel, AcadosOcp, AcadosOcpSolver


EXPECTED_CASADI = "3.6.7"
EXPECTED_ACADOS_COMMIT = "43354449192aa51557abda37d1bc17d907077354"


def sha256(path: Path) -> str:
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def git_head(path: Path) -> str:
    return subprocess.check_output(
        ["git", "-C", str(path), "rev-parse", "HEAD"], text=True
    ).strip()


def build_ocp(output: Path) -> AcadosOcp:
    model = AcadosModel()
    model.name = "terminal_smoke"
    x = ca.SX.sym("x", 1)
    u = ca.SX.sym("u", 1)
    model.x = x
    model.u = u
    model.p = ca.SX.sym("p", 0, 0)

    # Deliberately nonlinear but small scalar DISCRETE dynamics.
    model.disc_dyn_expr = x + 0.2 * u + 0.01 * u**3

    ocp = AcadosOcp()
    ocp.model = model
    ocp.code_export_directory = str(output)

    ocp.solver_options.N_horizon = 5
    ocp.solver_options.tf = 1.0

    ocp.cost.cost_type = "NONLINEAR_LS"
    ocp.model.cost_y_expr = ca.vertcat(x, u)
    ocp.cost.yref = np.zeros(2)
    ocp.cost.W = np.diag([1.0, 0.1])

    ocp.cost.cost_type_e = "NONLINEAR_LS"
    ocp.model.cost_y_expr_e = x
    ocp.cost.yref_e = np.zeros(1)
    ocp.cost.W_e = np.diag([5.0])

    ocp.constraints.x0 = np.array([0.4])
    ocp.constraints.idxbu = np.array([0], dtype=np.int64)
    ocp.constraints.lbu = np.array([-1.0])
    ocp.constraints.ubu = np.array([1.0])

    # Two duplicate terminal nonlinear channels allow a runtime mutually-contradictory
    # but individually valid bound test: h0=x>=1 and h1=x<=0.
    ocp.model.con_h_expr_e = ca.vertcat(x, x)
    ocp.constraints.lh_e = np.array([-10.0, -10.0])
    ocp.constraints.uh_e = np.array([10.0, 10.0])

    options = ocp.solver_options
    options.integrator_type = "DISCRETE"
    options.nlp_solver_type = "SQP"
    options.hessian_approx = "GAUSS_NEWTON"
    options.qp_solver = "PARTIAL_CONDENSING_HPIPM"
    options.globalization = "MERIT_BACKTRACKING"
    options.nlp_solver_max_iter = 100
    options.qp_solver_iter_max = 100
    options.tol = 1e-8
    options.qp_solver_cond_N = 5
    options.qp_solver_ric_alg = 0
    options.levenberg_marquardt = 1e-6
    options.print_level = 0
    return ocp


def main() -> int:
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--acados-source", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()

    config_path = Path(args.config).resolve()
    acados_source = Path(args.acados_source).resolve()
    output = Path(args.output).resolve()
    output.mkdir(parents=True, exist_ok=True)

    cfg = json.loads(config_path.read_text(encoding="utf-8"))
    backend = cfg["offline_backend"]
    if ca.__version__ != EXPECTED_CASADI or backend["casadi"] != EXPECTED_CASADI:
        raise RuntimeError(
            f"CasADi version mismatch: runtime={ca.__version__}, config={backend['casadi']}"
        )
    actual_head = git_head(acados_source)
    if actual_head != EXPECTED_ACADOS_COMMIT or backend["acados_commit"] != EXPECTED_ACADOS_COMMIT:
        raise RuntimeError(
            f"acados commit mismatch: runtime={actual_head}, config={backend['acados_commit']}"
        )

    os.environ["ACADOS_SOURCE_DIR"] = str(acados_source)
    json_file = output / "terminal_smoke.json"
    ocp = build_ocp(output)
    AcadosOcpSolver.generate(ocp, json_file=str(json_file))
    AcadosOcpSolver.build(str(output), verbose=True)

    header = output / "acados_solver_terminal_smoke.h"
    shared = output / "libacados_ocp_solver_terminal_smoke.so"
    if not header.is_file() or not shared.is_file():
        raise RuntimeError("acados codegen/build did not create expected header/shared library")

    manifest = {
        "schema": "terminal_nmpc_acados_smoke_codegen_v1",
        "casadi_version": ca.__version__,
        "acados_source": str(acados_source),
        "acados_commit": actual_head,
        "model": "terminal_smoke",
        "horizon_steps": 5,
        "options": {
            "integrator_type": "DISCRETE",
            "nlp_solver_type": "SQP",
            "hessian_approx": "GAUSS_NEWTON",
            "qp_solver": "PARTIAL_CONDENSING_HPIPM",
            "globalization": "MERIT_BACKTRACKING",
            "nlp_solver_max_iter": 100,
            "qp_solver_iter_max": 100,
            "tol": 1e-8,
            "levenberg_marquardt": 1e-6,
            "qp_solver_cond_N": 5,
            "qp_solver_ric_alg": 0,
        },
        "purpose": "TOOLCHAIN_SMOKE_ONLY_NOT_REALTIME_QUALIFICATION",
        "generated": {
            header.name: sha256(header),
            shared.name: sha256(shared),
            json_file.name: sha256(json_file),
        },
    }
    (output / "manifest.json").write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n", encoding="utf-8"
    )
    print(json.dumps(manifest, indent=2, sort_keys=True))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

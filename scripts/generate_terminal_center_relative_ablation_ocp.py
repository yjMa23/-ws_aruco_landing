#!/usr/bin/env python3
"""Build an explicit terminal OCP arm for offline known-synthetic comparisons."""

from __future__ import annotations

import argparse
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import subprocess
import sys

VARIANTS = ("CONTACT_POINT", "CENTER_RELATIVE")
FROZEN_CONFIG = "3aed0605ccb9a923fed9d5e423718bad03022410dda542fd88276f250ccfca3c"
LOCK_SHA256 = "42a06528caf511cd8d2cdc12316c8bfb5529d501f809ebaa1ac8358a74dff508"
RENDERER_SHA256 = "c6e871e8530055661739597ce94dc35615767d7a8ae789912a8597967d2b2bcc"
LIBRARIES = {
    "libacados.so": "3383083123db1dd746fd794dd42af4def299028866db5de62d41542280b8b4b0",
    "libblasfeo.so": "9c3e3365a6ae952069e1d17af46e5d35430657f17d18c4583d917170893e9426",
    "libhpipm.so": "dd5db38c0066b727e06eb3e1b43f7e34a4f995f865d2b40f86c8504557126bf1",
}
SUBMODULES = {
    "blasfeo": "6d1d20cc50728ae7208cfb33af0810cabf6686ca",
    "hpipm": "002438be7babe62e99a6ead55474ce435b3e59a2",
}


def validate_config(config: dict) -> None:
    """Require the frozen values while allowing JSON formatting differences."""
    if (not isinstance(config, dict) or config.get("evidence") != "SYNTHETIC_DEVELOPMENT"
            or config.get("prediction_contract") != "EXACT_SYNTHETIC_NODES"):
        raise ValueError("only explicit known-synthetic offline config is accepted")
    serialized = json.dumps(config, sort_keys=True, allow_nan=False).encode()
    if hashlib.sha256(serialized).hexdigest() != FROZEN_CONFIG:
        raise ValueError("config values differ from the frozen terminal development config")


def build_ocp(config: dict, output: Path, variant: str):
    """Build either arm without writing files or calling a solver."""
    if variant not in VARIANTS:
        raise ValueError(f"unknown center-relative ablation variant: {variant}")
    validate_config(config)

    import casadi as ca
    import generate_terminal_landing_ocp as full

    ocp = full.build_ocp(config, output, "EXACT", 0, "PROJECT", 1e-8)
    if variant == "CONTACT_POINT":
        return ocp

    model = ocp.model
    z, u, p = model.x, model.u, model.p
    d = p[:full.frozen.ND]
    physical = p[full.frozen.ND:full.frozen.ND + full.frozen.NP]
    r_nb = full.frozen.quat_to_rotation(z[6:10])
    r_dn = full.frozen.quat_to_rotation(d[6:10]).T
    r_bg = physical[8:11]

    # Q_sync = diag(1,-1,-1). The frozen supports share one height in
    # this attitude, so the reference is constant even as the candidate tilts.
    h_b = -min(-foot[2] for foot in config["model"]["support_points_body_m"])
    rho = r_dn @ (z[:3] - r_nb @ r_bg - d[:3])
    ep = rho - (physical[14:17] + d[13:16] + ca.vertcat(0, 0, h_b))

    def center_velocity(rates):
        return r_dn @ (z[3:6] - r_nb @ ca.cross(rates, r_bg) - d[3:6])

    ev_stage = center_velocity(u[1:4])
    ev_terminal = center_velocity(z[11:14])
    model.cost_y_expr = ca.vertcat(ep / .2, (ev_stage - d[16:19]) / .2, model.cost_y_expr[6:])
    model.cost_y_expr_e = ca.vertcat(
        ep / .2, (ev_terminal - d[16:19]) / .2, model.cost_y_expr_e[6:12], ca.SX.zeros(3),
    )

    hx, hy = physical[29], physical[30]
    gap = rho[2] - h_b
    # These inner rows constrain the center proxy. The physical four-foot
    # geometry and impact operators remain in the canonical full model.
    center_geometry = ca.vertcat(
        gap / .2, (hx - rho[0]) / hx, (hx + rho[0]) / hx,
        (hy - rho[1]) / hy, (hy + rho[1]) / hy, ca.SX.ones(15),
    )
    model.con_h_expr = ca.vertcat(center_geometry, model.con_h_expr[20:])
    model.con_h_expr_0 = model.con_h_expr
    vn = ev_terminal[2]
    model.con_h_expr_e = ca.vertcat(
        center_geometry, (.01 - gap) / .01, ca.SX.ones(3),
        (vn + .05) / .05, (.02 - vn) / .05, ca.SX.ones(6),
        1 - ca.sumsqr(ev_terminal[:2]) / .15**2, ca.SX.ones(3),
        1 - ca.sumsqr(ep[:2]) / .15**2, model.con_h_expr_e[37:39], ca.SX.ones(3),
    )
    return ocp


def symbolic_checks(ocp):
    """Export model values and their Jacobian in [z,u,p] column order."""
    import casadi as ca

    model = ocp.model
    inputs = [model.x, model.u, model.p]
    values = ca.vertcat(
        model.disc_dyn_expr, model.cost_y_expr, model.cost_y_expr_e,
        model.con_h_expr, model.con_h_expr_0, model.con_h_expr_e,
    )
    return ca.Function(
        "terminal_center_ablation_checks", inputs,
        [values, ca.jacobian(values, ca.vertcat(*inputs))],
        ["z", "u", "p"], ["values", "jacobian"],
    )


def validate_toolchain(source: Path, renderer: Path) -> dict:
    import acados_template
    import casadi as ca
    import generate_terminal_landing_ocp as full

    lock = Path(__file__).with_name("terminal_nmpc_requirements.lock")
    if sys.version_info[:2] != (3, 10) or ca.__version__ != full.EXPECTED_CASADI:
        raise RuntimeError(f"expected Python 3.10 / CasADi 3.6.7, got {sys.version.split()[0]} / {ca.__version__}")
    if full.sha256(lock) != LOCK_SHA256:
        raise RuntimeError("dependency lock SHA-256 mismatch")
    for line in lock.read_text().splitlines():
        if line and not line.startswith("#"):
            name, expected = line.split("==")
            actual = importlib.metadata.version(name)
            if actual != expected:
                raise RuntimeError(f"{name}: expected {expected}, got {actual}")
    actual_head = full.git_head(source)
    if actual_head != full.EXPECTED_ACADOS_COMMIT:
        raise RuntimeError(f"acados commit mismatch: {actual_head}")
    template_dir = source / "interfaces/acados_template"
    if not Path(acados_template.__file__).resolve().is_relative_to(template_dir):
        raise RuntimeError("acados_template import does not resolve to the pinned source")
    for name, expected in SUBMODULES.items():
        actual = full.git_head(source / "external" / name)
        if actual != expected:
            raise RuntimeError(f"{name} pinned commit mismatch: {actual}")
    if not os.access(renderer, os.X_OK) or full.sha256(renderer) != RENDERER_SHA256:
        raise RuntimeError("pinned renderer executable missing or SHA-256 mismatch")
    for name, expected in LIBRARIES.items():
        if full.sha256(source / "lib" / name) != expected:
            raise RuntimeError(f"{name} SHA-256 mismatch")
    return {
        "acados_commit": actual_head, "acados_submodules": SUBMODULES,
        "casadi": ca.__version__, "renderer_sha256": RENDERER_SHA256,
        "lock_sha256": LOCK_SHA256, "dependency_libraries": LIBRARIES,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--variant", required=True, choices=VARIANTS)
    parser.add_argument("--config", required=True, type=Path, help="frozen synthetic development JSON")
    parser.add_argument("--acados-source", required=True, type=Path, help="pinned acados source")
    parser.add_argument("--output", required=True, type=Path, help="new output directory under /tmp")
    args = parser.parse_args()
    output = args.output.resolve()
    if output.exists() or args.output.is_symlink():
        parser.error("output already exists")
    root = Path(__file__).resolve().parents[1]
    if not output.is_relative_to(Path("/tmp")) or output.is_relative_to(root):
        parser.error("output must be a fresh external directory under /tmp")

    config_path = args.config.resolve()
    source = args.acados_source.resolve()
    try:
        config = json.loads(config_path.read_text())
        validate_config(config)
    except (OSError, ValueError) as exc:
        parser.error(str(exc))

    try:
        from acados_template import AcadosOcpSolver
        import generate_terminal_landing_ocp as full

        renderer_path = os.environ.get("TERA_PATH")
        if not renderer_path:
            raise RuntimeError("TERA_PATH must select the pinned renderer")
        renderer = Path(renderer_path).resolve()
        identity = validate_toolchain(source, renderer)
    except (ImportError, OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        print(f"BLOCKED_BUILD: {exc}", file=sys.stderr)
        return 1

    os.environ["ACADOS_SOURCE_DIR"] = str(source)
    os.environ["TERA_PATH"] = str(renderer)
    output.mkdir(parents=True, exist_ok=False)
    os.chdir(output)
    ocp = build_ocp(config, output, args.variant)
    symbolic_checks(ocp).save(str(output / "symbolic_checks.casadi"))
    model = full.MODEL_NAME
    json_file = output / f"{model}.json"
    AcadosOcpSolver.generate(ocp, json_file=str(json_file))
    AcadosOcpSolver.build(str(output), verbose=True)

    header = output / f"acados_solver_{model}.h"
    library = output / f"libacados_ocp_solver_{model}.so"
    if not header.is_file() or not library.is_file():
        raise RuntimeError("generated solver artifacts missing")
    exported = subprocess.check_output(["nm", "-D", "--defined-only", str(library)], text=True)
    symbols = set(line.split()[-1] for line in exported.splitlines() if line.strip())
    required = [f"{model}_acados_solve", f"{model}_constr_h_0_fun",
                f"{model}_constr_h_fun", f"{model}_constr_h_e_fun"]
    if not set(required) <= symbols:
        raise RuntimeError(f"missing exported solver symbols: {sorted(set(required) - symbols)}")
    generated = json.loads(json_file.read_text())
    manifest = {
        **identity, "variant": args.variant, "purpose": "ROS_FREE_KNOWN_SYNTHETIC_OFFLINE_ONLY",
        "argv": sys.argv, "exported_symbols": required,
        "solver_options": generated["solver_options"], "dimensions": generated["dims"],
        "config_sha256": full.sha256(config_path),
        "generator_sha256": full.sha256(Path(__file__).resolve()),
        "canonical_generator_sha256": full.sha256(Path(full.__file__).resolve()),
        "math_generator_sha256": full.sha256(Path(full.frozen.__file__).resolve()),
        "files": {
            str(path.relative_to(output)): full.sha256(path)
            for path in sorted(output.rglob("*"))
            if path.is_file() and path.suffix in (".c", ".h", ".json", ".so", ".casadi")
        },
    }
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
    print(f"{args.variant}: {library} SHA-256 {manifest['files'][library.name]}")
    return 0


if __name__ == "__main__":
    sys.dont_write_bytecode = True
    raise SystemExit(main())

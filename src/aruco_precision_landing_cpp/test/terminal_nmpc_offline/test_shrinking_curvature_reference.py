#!/usr/bin/env python3
"""Independent NumPy reference for actual N1..20 zero-solve guard/HPIPM evidence.

The input is matrix evidence only. No acados imports, code generation or solver
calls occur here. All output files are exclusive and old evidence is read-only.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

NX, NU = 14, 4
EPSILON = 1.0e-4
MACHINE_EPS = float(np.finfo(np.float64).eps)
CASES = ("positive_dense", "positive_lhs", "positive_reduced_indefinite", "negative", "zero",
         "threshold_below", "threshold_equal", "threshold_above")


def require(condition, message):
    if not condition:
        raise ValueError(message)


def matrix(value, rows, columns):
    a = np.asarray(value, dtype=np.float64)
    require(a.size == rows * columns, f"Matrix length {a.size} != {rows}*{columns}")
    a = a.reshape((rows, columns), order="F")
    require(np.isfinite(a).all(), "Nonfinite matrix evidence")
    return a


def strict(actual, reference):
    a, r = np.asarray(actual), np.asarray(reference)
    require(a.shape == r.shape and np.isfinite(a).all() and np.isfinite(r).all(),
            "Invalid comparison shape/finite evidence")
    error = np.abs(a - r)
    ratio = error / (1.0e-9 + 2.0e-12 * np.maximum(1.0, np.abs(r)))
    return {"maxabs_error": float(error.max(initial=0.0)),
            "max_gate_ratio": float(ratio.max(initial=0.0)), "pass": bool(np.all(ratio <= 1.0))}


def lower(a):
    return np.tril(a) + np.tril(a, -1).T


def assemble(hblocks, aa, bb, n):
    require(len(hblocks) == n + 1 and len(aa) == n and len(bb) == n, "Actual N matrix count mismatch")
    full = np.zeros((18 * n + NX, 18 * n + NX))
    tangent = np.zeros((18 * n + NX, NU * n))
    states = [np.zeros((NX, NU * n))]
    a, b = [], []
    for k in range(n):
        hk = lower(matrix(hblocks[k], 18, 18))
        ak, bk = matrix(aa[k], NX, NX), matrix(bb[k], NX, NU)
        full[18*k:18*k+18, 18*k:18*k+18] = hk
        tangent[18*k:18*k+NU, NU*k:NU*k+NU] = np.eye(NU)
        tangent[18*k+NU:18*k+18] = states[-1]
        next_state = ak @ states[-1]
        next_state[:, NU*k:NU*k+NU] += bk
        states.append(next_state)
        a.append(ak)
        b.append(bk)
    full[18*n:, 18*n:] = lower(matrix(hblocks[n], NX, NX))
    tangent[18*n:] = states[-1]
    require(np.isfinite(tangent).all(), "Independent tangent overflow")
    reduced = tangent.T @ full @ tangent
    reduced = (reduced + reduced.T) * .5
    require(np.isfinite(reduced).all(), "Independent reduced Hessian overflow")
    defect = 0.0
    for k in range(n):
        local_u = tangent[18*k:18*k+NU]
        defect = max(defect, float(np.max(np.abs(states[k+1] - a[k] @ states[k] - b[k] @ local_u))))
    return full, tangent, reduced, states, a, b, defect


def classify(reduced):
    norm = float(np.linalg.norm(reduced, ord=np.inf))
    rho = 64.0 * MACHINE_EPS * reduced.shape[0] * max(1.0, norm)
    require(np.isfinite(norm) and np.isfinite(rho) and rho > 0, "Invalid independent norm/rho")
    eigen = np.linalg.eigvalsh(reduced)
    require(np.isfinite(eigen).all(), "Independent eigensolver failure")
    return {"minimum_eigenvalue": float(eigen[0]), "reduced_inf_norm": norm, "rho": rho,
            "projected": bool(eigen[0] <= rho),
            "classification": "positive_resolved" if eigen[0] > rho else
                ("negative_resolved" if eigen[0] < -rho else "numerically_unresolved")}


def eigenclip(full, n):
    projected = np.zeros_like(full)
    for k in range(n + 1):
        start, width = 18 * k, 18 if k < n else NX
        h = full[start:start+width, start:start+width]
        eigen, vectors = np.linalg.eigh(h)
        projected[start:start+width, start:start+width] = (vectors * np.maximum(eigen, EPSILON)) @ vectors.T
    return projected


def condensing_reference(value, full, tangent, states, a, b, n):
    nc = min(n, 5)
    lengths = [n // nc + int(k < n % nc) for k in range(nc)] + [0]
    require(value["N2"] == nc and value["ric_alg"] == 0 and value["reduced_initial_nx"] == 0,
            "Actual ric0/initial equality reduction mismatch")
    require(value["block_sizes"] == lengths, "Actual partial-condensing block lengths mismatch")
    nx, nu = [0] + [NX] * nc, [NU * k for k in lengths]
    require(value["nx"] == nx and value["nu"] == nu, "Actual condensed dimensions mismatch")
    require(value["ng"] == [39 * k for k in lengths[:-1]] + [42], "Actual condensed general row counts mismatch")
    require(value["cond_last_stage"] == [0] * nc + [1] and value["square_root_alg"] == [0] * (nc+1),
            "Actual HPIPM block arguments mismatch")
    offsets = np.cumsum([0] + [x + u for x, u in zip(nx, nu)])
    width = int(offsets[-1])
    substitution = np.zeros((18 * n + NX, width))
    free_map = np.zeros((width, NU * n))
    constraints = np.zeros((NX * nc, width))
    actual_constraints = np.zeros_like(constraints)
    actual_hessian = np.zeros((width, width))
    start = 0
    for block in range(nc):
        stop = start + lengths[block]
        offset = int(offsets[block])
        state = np.zeros((NX, width))
        if block:
            state[:, offset+nu[block]:offset+nu[block]+NX] = np.eye(NX)
            free_map[offset+nu[block]:offset+nu[block]+NX] = states[start]
        for k in range(start, stop):
            # HPIPM controls descend within a block; retained state follows inputs.
            control = offset + NU * (stop - 1 - k)
            substitution[18*k:18*k+NU, control:control+NU] = np.eye(NU)
            substitution[18*k+NU:18*k+18] = state
            free_map[control:control+NU, NU*k:NU*k+NU] = np.eye(NU)
            state = a[k] @ state
            state[:, control:control+NU] += b[k]
        constraints[NX*block:NX*(block+1)] = -state
        next_state = int(offsets[block+1]) + nu[block+1]
        constraints[NX*block:NX*(block+1), next_state:next_state+NX] += np.eye(NX)
        start = stop
    substitution[18*n:, int(offsets[nc]):] = np.eye(NX)
    free_map[int(offsets[nc]):] = states[n]
    require(len(value["hessian"]) == nc+1 and len(value["dynamics_a"]) == nc and
            len(value["dynamics_b"]) == nc, "Missing actual HPIPM output matrices")
    for block in range(nc+1):
        offset, count = int(offsets[block]), nx[block] + nu[block]
        actual_hessian[offset:offset+count, offset:offset+count] = lower(matrix(value["hessian"][block], count, count))
        if block < nc:
            ak = matrix(value["dynamics_a"][block], NX, nx[block])
            bk = matrix(value["dynamics_b"][block], NX, nu[block])
            actual_constraints[NX*block:NX*(block+1), offset:offset+nu[block]] = -bk
            actual_constraints[NX*block:NX*(block+1), offset+nu[block]:offset+count] = -ak
            next_state = int(offsets[block+1]) + nu[block+1]
            actual_constraints[NX*block:NX*(block+1), next_state:next_state+NX] += np.eye(NX)
    expected = substitution.T @ full @ substitution
    checks = {
        "hessian_vs_independent_substitution": strict(actual_hessian, expected),
        "dynamics_vs_independent_substitution": strict(actual_constraints, constraints),
        "S_V_equals_T": strict(substitution @ free_map, tangent),
        "C_V_equals_zero": strict(constraints @ free_map, np.zeros((NX*nc, NU*n))),
        "actual_C_V_equals_zero": strict(actual_constraints @ free_map, np.zeros((NX*nc, NU*n))),
        "condensed_reduced_equals_THT": strict(free_map.T @ actual_hessian @ free_map, tangent.T @ full @ tangent),
    }
    return {"N2": nc, "block_sizes": lengths, "condensed_dimension": width, "checks": checks,
            "pass": all(item["pass"] for item in checks.values())}


def all_pass(checks):
    return all(item["pass"] if isinstance(item, dict) and "pass" in item else bool(item) for item in checks.values())


def check_case(case):
    n, m, name = int(case["N"]), int(case["M"]), case["name"]
    require(1 <= n <= 20 and m == NU*n and case["NLP_solves"] == 0 and case["QP_solves"] == 0,
            "Unqualified active dimension or unexpected solver calls")
    require(case["matrix_order"] == "column_major" and case["epsilon"] == EPSILON, "Matrix/epsilon contract mismatch")
    require(case["layout_verified"] and case["bindings_verified"] and not case["failed"], "Invalid real capsule/guard evidence")
    require(case["nx"] == [NX]*(n+1) and case["nu"] == [NU]*n+[0], "Actual original QP dimensions mismatch")
    require(case["ng"] == [39]*n+[42] and case["nbxe"] == [NX]+[0]*n and
            case["nbue"] == [0]*(n+1) and case["nge"] == [0]*(n+1), "Frozen constraint/equality contract mismatch")
    require(case["time_steps"] == [.05]*n, "Frozen .05 time steps mismatch")
    idxb, idxe = case["initial_idxb"], case["initial_idxe"]
    require(len(idxb) == NX and len(idxe) == NX and len(set(idxe)) == NX and
            all(0 <= row < NX for row in idxe) and sorted(idxb[row]-NU for row in idxe) == list(range(NX)),
            "Initial all-14 fixed-state mapping mismatch")
    options = case["effective_options"]
    expected = {"cond_N": min(n, 5), "cond_ric_alg": 0, "qp_ric_alg": 0, "tol_stat": 1e-8,
                "tol_eq": 1e-8, "tol_ineq": 1e-8, "tol_comp": 1e-8, "max_iter": 100,
                "qp_iter_max": 100, "levenberg_marquardt": 1e-6, "fixed_hess": 0, "exact_stage_options_verified": True}
    require(options == expected, "Actual frozen solver options mismatch")
    event = case["event"]
    require(event["active_steps"] == n and event["valid"] and not event["failure_reason"], "Invalid/missing actual guard event")
    full, tangent, reduced, states, a, b, defect = assemble(case["hessian_before"], case["dynamics_a"], case["dynamics_b"], n)
    after, after_t, after_reduced, after_states, _, _, after_defect = assemble(
        case["hessian_after"], case["dynamics_a"], case["dynamics_b"], n)
    cpp = matrix(event["reduced_before"], m, m)
    cpp_after = matrix(event["reduced_after"], m, m)
    reference, after_reference = classify(reduced), classify(after_reduced)
    actual_min, actual_rho = float(event["minimum_eigenvalue"]), float(event["rho"])
    projected = bool(event["projected"])
    error_inf = float(np.linalg.norm(cpp - reduced, ord=np.inf))
    spectral_budget = reference["rho"] + actual_rho + error_inf
    checks = {
        "T_initial_state_exact_zero": bool(np.all(tangent[NU:18] == 0)),
        "linearized_dynamics_defect": defect < 1e-12 and after_defect < 1e-12,
        "reduced_before": strict(cpp, reduced), "reduced_after": strict(cpp_after, after_reduced),
        "eigenvalue": strict(actual_min, reference["minimum_eigenvalue"]),
        "inf_norm": strict(event["reduced_inf_norm"], reference["reduced_inf_norm"]),
        "rho": strict(actual_rho, reference["rho"]),
        "rho_formula_relative": abs(actual_rho-64*MACHINE_EPS*m*max(1.0, event["reduced_inf_norm"])) <=
            16*MACHINE_EPS*max(actual_rho, np.finfo(float).tiny),
        "eigenvalue_within_original_spectral_budget": abs(actual_min-reference["minimum_eigenvalue"]) <= spectral_budget,
        "trigger_matches_reported_eigenvalue": projected == (actual_min <= actual_rho),
        "trigger_matches_independent_reference": projected == reference["projected"],
        "expected_case_trigger": projected == (name in ("negative", "zero", "threshold_below", "threshold_equal")),
        "raw_positive_branch_byte_noop": case["raw_rsq_rq_unchanged"] == (not projected),
        "all_other_qp_bytes_preserved": case["non_hessian_data_unchanged"],
        "condensing_source_bytes_preserved": case["condensing_source_unchanged"],
        "H_after_vs_independent_eigenclip": strict(after, eigenclip(full, n) if projected else full),
        "post_eigenvalue": strict(event["post_minimum_eigenvalue"], after_reference["minimum_eigenvalue"]),
    }
    for key in ("hessian_before", "hessian_after", "dynamics_a", "dynamics_b"):
        require(len(event[key]) == len(case[key]), "Guard snapshot count mismatch")
        checks["actual_event_"+key] = strict(np.concatenate(event[key]), np.concatenate(case[key]))
    if projected:
        checks["post_project_positive_resolved"] = after_reference["minimum_eigenvalue"] > after_reference["rho"]
    else:
        checks["positive_serialized_bitwise_noop"] = all(np.asarray(x, dtype=np.float64).tobytes() ==
            np.asarray(y, dtype=np.float64).tobytes() for x, y in zip(case["hessian_before"], case["hessian_after"]))
        checks["positive_event_bitwise_noop"] = event["reduced_before"] == event["reduced_after"]
    if name.startswith("threshold_"):
        rho = 64.0*MACHINE_EPS*m
        lam = np.nextafter(rho, 0.0) if name == "threshold_below" else (
            np.nextafter(rho, np.inf) if name == "threshold_above" else rho)
        checks["threshold_exact_matrix"] = np.array_equal(cpp, lam*np.eye(m)) and np.array_equal(reduced, cpp)
        checks["threshold_exact_eigen_norm_rho"] = actual_min == lam and event["reduced_inf_norm"] == lam and actual_rho == rho
    if n == 1:
        r = full[:NU, :NU]
        q_terminal = full[18:, 18:]
        checks["N1_analytic_R_BQ_B"] = strict(cpp, r + b[0].T @ q_terminal @ b[0])
    cond_before = condensing_reference(case["condensed_before"], full, tangent, states, a, b, n)
    cond_after = condensing_reference(case["condensed_after"], after, after_t, after_states, a, b, n)
    return {"name": name, "N": n, "M": m, "classification": reference,
            "checks": checks, "dynamics_maxabs_defect": defect,
            "condensed_before": cond_before, "condensed_after": cond_after,
            "pass": all_pass(checks) and cond_before["pass"] and cond_after["pass"]}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fixtures", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    require(args.fixtures.is_dir(), "Fixture directory does not exist")
    expected_files = {f"N{n}_{name}.json" for n in range(1, 21) for name in CASES}
    expected_files.update({"N1_n1_analytic.json", "N1_n1_analytic_changed_a_s.json"})
    files = sorted(args.fixtures.glob("*.json"))
    reports, errors, cases = [], [], {}
    names = {file.name for file in files}
    if names != expected_files:
        errors.append({"coverage": "Exact pre-registered 162-file set required",
                       "missing": sorted(expected_files-names), "unexpected": sorted(names-expected_files)})
    for file in files:
        try:
            case = json.loads(file.read_text())
            require(file.name == f'N{case["N"]}_{case["name"]}.json', "Filename/provenance mismatch")
            report = check_case(case)
            cases[file.name] = case
            report.update({"source": str(file.resolve()), "sha256": hashlib.sha256(file.read_bytes()).hexdigest()})
            reports.append(report)
        except Exception as error:
            errors.append({"source": str(file.resolve()), "error": str(error)})
    invariance = None
    if "N1_n1_analytic.json" in cases and "N1_n1_analytic_changed_a_s.json" in cases:
        first, changed = cases["N1_n1_analytic.json"], cases["N1_n1_analytic_changed_a_s.json"]
        invariance = {"N1_A0_S0_do_not_contribute": strict(first["event"]["reduced_before"], changed["event"]["reduced_before"]),
                      "N1_actual_reduced_bitwise_equal": first["event"]["reduced_before"] == changed["event"]["reduced_before"],
                      "N1_A0_was_changed": first["dynamics_a"] != changed["dynamics_a"],
                      "N1_H0_cross_was_changed": first["hessian_before"][0] != changed["hessian_before"][0]}
    else:
        errors.append({"coverage": "Missing N1 analytic invariance pair"})
    passed = len(reports) == 162 and not errors and all(r["pass"] for r in reports) and invariance is not None and all_pass(invariance)
    output = {"schema": "terminal-shrinking-independent-reference-v1", "NLP_solves": 0, "QP_solves": 0,
              "fixtures": str(args.fixtures.resolve()), "script_sha256": hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
              "expected_cases": 162, "verified_cases": len(reports), "verified_horizons": sorted({r["N"] for r in reports}),
              "strict_elementwise_gate": "1e-9+2e-12*max(1,abs(reference))", "epsilon": EPSILON,
              "N1_finite_tangent_overflow": "NOT_APPLICABLE: finite A0 times fixed zero tangent plus finite B0 cannot overflow",
              "N20_legacy_faults_scope": "Original 13 faults remain required in the unchanged legacy guard suite",
              "N1_invariance": invariance, "reports": reports, "errors": errors, "pass": passed}
    with args.output.open("x") as stream:
        json.dump(output, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps({"pass": passed, "cases": len(reports), "horizons": output["verified_horizons"], "errors": len(errors)}))
    raise SystemExit(0 if passed else 1)


if __name__ == "__main__":
    main()

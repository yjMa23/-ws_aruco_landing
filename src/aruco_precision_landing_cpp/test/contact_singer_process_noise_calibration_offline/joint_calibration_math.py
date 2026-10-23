"""Finite-grid joint statistics for the preregistered simulation cohorts."""
import numpy as np

SCENES = ["static", "constant", "heave", "rollpitch", "combined"]
GRID_POINTS = 201
CHANNELS = 4


def _expected_seeds(protocol, role, scene):
    domain = protocol["seed_domains"][role]
    scene_index = SCENES.index(scene)
    return {
        domain["base"] + scene_index * 100000 + replica
        for replica in range(domain["replica_min"], domain["replica_max"] + 1)
    }


def freeze_bounds(episodes, protocol):
    rank = int(protocol["calibration"]["rank"])
    per_scene = int(protocol["calibration"]["episodes_per_scene"])
    if per_scene != 99 or rank != 99 or len(episodes) != len(SCENES) * per_scene:
        raise ValueError("exactly 495 calibration episodes and rank 99 required")

    bounds = {}
    quantiles = {}
    scores = {}
    for scene in SCENES:
        rows = [row for row in episodes if row["scene"] == scene]
        seeds = {int(row["seed"]) for row in rows}
        if (len(rows) != per_scene or seeds != _expected_seeds(protocol, "calibration", scene)
                or any(row["role"] != "calibration" or not row["support_gate_pass"] for row in rows)):
            raise ValueError("calibration role/seed/count/support violation")
        scale = np.asarray(protocol["development_scales_by_scene"][scene], dtype=float)
        values = np.asarray([row["score"] for row in rows], dtype=float)
        if (scale.shape != (GRID_POINTS, CHANNELS) or not np.isfinite(scale).all()
                or not (scale > 0.0).all() or values.shape != (per_scene,)
                or not np.isfinite(values).all() or (values < 0.0).any()):
            raise ValueError("invalid development scale or calibration score")
        quantile = float(np.sort(values)[rank - 1])
        if quantile <= 0.0:
            raise ValueError("rank-99 calibration multiplier must be positive")
        scores[scene] = values.tolist()
        quantiles[scene] = quantile
        bounds[scene] = (scale * quantile).tolist()

    return {
        "quantiles": quantiles,
        "calibration_scores": scores,
        "bounds_by_scene": bounds,
        "global_bounds": np.max(np.asarray(list(bounds.values())), axis=0).tolist(),
        "rank": rank,
        "calibration_per_scene": per_scene,
        "alpha": float(protocol["calibration"]["alpha"]),
        "real_safety_probability": False,
        "model_H_s": 0,
    }


def test_episode(result, bounds):
    error = np.asarray(result["maxima"], dtype=float)
    bound = np.asarray(bounds, dtype=float)
    if (error.shape != (GRID_POINTS, CHANNELS) or bound.shape != (GRID_POINTS, CHANNELS)
            or not np.isfinite(error).all() or not np.isfinite(bound).all() or (bound < 0.0).any()):
        raise ValueError("joint test dimensions/finite violation")
    violations = error > bound
    return {
        "joint_inside": bool(not violations.any()),
        "violating_coordinates": int(violations.sum()),
        "violating_indices": np.argwhere(violations).tolist(),
        "support_gate_pass": bool(result["support_gate_pass"]),
    }


def evaluate_test_cohort(episodes, protocol, artifact):
    per_scene = int(protocol["test"]["episodes_per_scene"])
    required = int(np.ceil(per_scene * protocol["test"]["minimum_joint_coverage_per_scene"]))
    if per_scene != 100 or len(episodes) != len(SCENES) * per_scene:
        raise ValueError("exactly 500 test episodes required")

    scenes = {}
    for scene in SCENES:
        rows = [row for row in episodes if row["scene"] == scene]
        seeds = {int(row["seed"]) for row in rows}
        if (len(rows) != per_scene or seeds != _expected_seeds(protocol, "test", scene)
                or any(row["role"] != "test" for row in rows)):
            raise ValueError("test role/seed/count violation")
        results = [test_episode(row, artifact["global_bounds"]) for row in rows]
        passes = [result["joint_inside"] and result["support_gate_pass"] for result in results]
        passed = sum(passes)
        all_supported = all(result["support_gate_pass"] for result in results)
        joint_inside = sum(result["joint_inside"] for result in results)
        scenes[scene] = {
            "episodes": per_scene,
            "joint_and_support_pass": passed,
            "joint_inside": joint_inside,
            "all_support_gates_pass": all_supported,
            "required": required,
            "coverage": joint_inside / per_scene,
            "pass": all_supported and joint_inside >= required,
            "episode_results": [
                {"seed": int(row["seed"]), "pass": passed_case, **result}
                for row, result, passed_case in zip(rows, results, passes)
            ],
        }
    return {
        "pass": all(result["pass"] for result in scenes.values()),
        "scenes": scenes,
        "minimum_joint_coverage_per_scene": float(protocol["test"]["minimum_joint_coverage_per_scene"]),
        "real_safety_probability": False,
        "model_H_s": 0,
    }

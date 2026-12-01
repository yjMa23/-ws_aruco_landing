"""Small analytic fixtures and in-memory corruption checks."""
from copy import deepcopy
import math
from pathlib import Path
import tempfile

import numpy as np

from mechanics import evaluate, gates, lag, require


def checks(raw, inputs, model, reports):
    from run import analyze, files_match, read_pins
    results = []
    for arm, rows in raw.items():
        for field, value, reason in (
            ("event_provenance", "PREDICTED_ROOT", "actual event provenance"),
            ("identity", "SYNTHETIC_CAPTURE:36", "step chain"),
            ("old", [0., 0., 0., 0.], "step chain"),
            ("end_abs_s", 1002.001, "step chain"),
        ):
            mutated = list(rows)
            i = next(i for i, row in enumerate(rows) if row.get("event") is not None)
            mutated[i] = dict(mutated[i], **{field: value})
            try:
                analyze(mutated, inputs[arm], model)
            except ValueError as exc:
                require(str(exc) == reason, f"wrong rejection: {exc}")
            else:
                raise ValueError(f"accepted mutated {field}")
            results.append(f"PASS {arm}: rejected {field} substitution")
        result = reports[arm]
        require(abs(result["first_sample_unloaded_abs_s"]-1001.82) < 2e-12 and
                abs(result["first_sample_rebound_abs_s"]-1001.83) < 2e-12 and
                result["quiet_100ms"] == "CONTINUOUS_EXCLUDED" and
                result["quiet_false_count"] == result["quiet_sample_count"] and
                result["quiet_1s"] == "NOT_OBSERVED" and
                result["closure"]["full_contact_reachability"] == "UNKNOWN" and
                result["foot_sample_load_transitions"][2:] == [[], []], "frozen outcome regression")
        results.append(f"PASS {arm}: rebound, no opposite-foot load, dwell and UNKNOWN")
    config = deepcopy(next(iter(inputs.values())))
    config["scene"]["roll"] = config["scene"]["heave"] = [0., 0., 0.]
    x = dict(contacted=True, packed=[0., 0., -.196, 0., 0., 0., 1., 0., 0., 0., 0., 0., 0.])
    u = [14.715, 0., 0., 0.]
    a = evaluate(x, u, 1.8, config, model)
    require(np.allclose(a["fn_model_n"], 4.) and all(a["quiet_gates"].values()) and
            np.allclose(a["vt_mps"], 0.) and np.allclose(a["com_acc_terms_mps2"], [-9.81, 9.81, 0, 16/1.5, 0]),
            "flat four-foot analytic fixture")
    results.append("PASS flat four-foot support, quiet, and projected Newton terms")
    x["packed"][5] = -.2
    a = evaluate(x, u, 1.8, config, model)
    require(not any(a["fn_model_n"]) and not a["quiet_gates"]["normal_speed"] and
            not a["quiet_gates"]["total_force"], "tensile force not clamped")
    results.append("PASS penetration with separating speed creates no tensile force")
    x["packed"][5] = 0.
    x["packed"][0] = 3.
    a = evaluate(x, u, 1.8, config, model)
    require(not any(a["fn_model_n"]) and not a["quiet_gates"]["footprint"], "outside deck force")
    results.append("PASS off-deck penetration creates no support")
    omega, angle = lag(0., 1., .04, .04)
    require(abs(omega-(1-math.exp(-1))) < 1e-15 and abs(angle-.04/math.e) < 1e-15,
            "analytic lag fixture")
    results.append("PASS closed-form one-time-constant lag and angular travel")
    x["packed"][6] = 0.
    try:
        evaluate(x, u, 1.8, config, model)
    except ValueError as exc:
        require(str(exc) == "invalid recorded quaternion", "wrong quaternion rejection")
    else:
        raise ValueError("invalid quaternion accepted")
    results.append("PASS malformed quaternion rejected")
    bound = gates(True, [.02, 0., 0., 0.], np.array([-.002, .002, 0., 0.]),
                  np.array([.01, -.01, 0., 0.]), [.02, 0., 0., 0.], [True]*4,
                  [.10, 0., 0.], [.20, 0., 0.])
    require(all(bound.values()), "quiet threshold equality or four-foot gate")
    results.append("PASS quiet equality and positive total load with a single loaded foot")
    with tempfile.TemporaryDirectory(prefix="support-pin-", dir="/tmp") as tmp:
        pin_file = Path(tmp)/"pins.sha256"
        pin_file.write_text("".join(f"{'0'*64}  fixture-{i}\n" for i in range(65)))
        try:
            read_pins(pin_file)
        except ValueError as exc:
            require(str(exc) == "pin cap", "wrong pin overflow rejection")
        else:
            raise ValueError("65 pins accepted")
        results.append("PASS 65-pin manifest rejected")
        try:
            files_match({pin_file: "0"*64})
        except ValueError as exc:
            require(str(exc).startswith("SHA mismatch:"), "wrong pin mutation rejection")
        else:
            raise ValueError("tampered pin accepted")
        results.append("PASS tampered file bytes rejected")
    return results

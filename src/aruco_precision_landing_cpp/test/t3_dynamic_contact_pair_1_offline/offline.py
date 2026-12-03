"""Check the frozen pair and reconstruct commands and same-state kinematics."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import sys
import tarfile

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "t3_single_cycle_command_replay_offline"))
import replay


PAIR = Path("build/contact_dynamic_causal_pair_20261201")
PACKAGE = Path("src/aruco_precision_landing_cpp")
CONFIG = PACKAGE / "config/terminal_nmpc_synthetic_development.json"
BATCH = "mpc_dynamic_ab_20261203"
REVIEW_STAGE = "t3-single-cycle-command-replay-3efc36a553"
REVIEW_JOB = "t3-single-cycle-comm-20261203-035712-9e906397e26b"
REMOTE = "a07be9180d93f65777a36d673b91a0f279ab63f9"
PLAN_SHA = "dc24f107da2530bebcb5870aba4f6ef74d9801508b473d09840941c2561c9da8"
PREVIOUS_SHA = "40ecae40eaff2cf964703fcdb27cf1e03b881d0cf395c053fe2c267e55e7a20c"
TICK, BIAS = 12, 0.04673091640127113
PERMIT_FIELDS = dict(version=1, pair=1, baseline="CENTER_RELATIVE", scene="analytic_heave_roll",
                     seed=0, policy="early_roll_rate_bias", first_tick=TICK, last_tick=TICK,
                     roll_rate_bias_rad_s=BIAS)
TEXT_FIELDS = {"evidence", "hypothesis", "stop_conditions"}


def require(condition, reason, location=None):
    if not condition:
        raise ValueError(f"{reason} @ {location}" if location is not None else reason)


def digest(raw):
    return hashlib.sha256(raw).hexdigest()


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()


def verify_sources(root, t3):
    pins = {}
    for row in (HERE / "pins.sha256").read_text().splitlines():
        expected, relative = row.split("  ", 1)
        require(relative not in pins, "DUPLICATE_PIN", relative)
        path = t3 / relative[3:] if relative.startswith("T3/") else root / relative
        require(path.is_file() and digest(path.read_bytes()) == expected, "SOURCE_PIN", relative)
        pins[relative] = expected

    def read(relative):
        require(relative in pins, "UNPINNED_SOURCE", relative)
        path = t3 / relative[3:] if relative.startswith("T3/") else root / relative
        return json.loads(path.read_bytes())

    plan = read(f"T3/{BATCH}/planning-evidence/{PLAN_SHA}.json")
    previous = read(f"T3/{BATCH}/conclusions/{REVIEW_STAGE}.json")
    require(digest(canonical(plan)) == PLAN_SHA and digest(canonical(previous)) == PREVIOUS_SHA
            and plan["previous_conclusion"] == PREVIOUS_SHA and previous["decision"] == "stop",
            "PLANNING_EVIDENCE")
    require(plan["reviewed_regression_sha"] == previous["remote_sha"] == REMOTE, "REVIEWED_SHA")
    require(all(pins.get(path) == sha for path, sha in plan["data"]["source_sha256"].items()),
            "PLANNING_SOURCE_PIN")
    receipt = read(f"T3/git_sync_receipts/{REVIEW_STAGE}.json")
    milestone = read(f"T3/t3_milestones/{REVIEW_STAGE}.json")
    review = read(f"T3/local_reviews/{REVIEW_JOB}/report.json")
    require(receipt["status"] == "remote_verified" and receipt["remote_sha"] == receipt["commit_sha"] == REMOTE
            and receipt["files"] == milestone["files"] and len(receipt["files"]) == 4
            and all(pins.get(p) == sha for p, sha in receipt["files"].items()), "LATEST_FILES")
    require(review["decision"] == "accept" and all(
        review[key] == milestone[key] == receipt[key]
        for key in ("reviewed_snapshot", "result_digest", "stage_digest")), "REVIEW_RECEIPT_BINDING")

    protocol = read(f"T3/{BATCH}/protocol.json")
    require(set(protocol["contract"]["required_fields"]) == PERMIT_FIELDS.keys() | TEXT_FIELDS
            and all(pins.get(str(PAIR / path)) == sha
                    for path, sha in protocol["frozen_scientific_files"].items()), "FIXED_ENTRY_PROTOCOL")
    manifest, preflight = (read(str(PAIR / f"{name}.json")) for name in ("manifest", "preflight"))
    require(preflight["runner_sha256"] == pins[str(PAIR / "runner")]
            and preflight["upstream_remote_verified_sha"] == manifest["original_remote_receipt_commit"]
            and all(manifest["artifacts"][path]["sha256"] == pins[str(PAIR / path)]
                    for path in ("runner", "source_snapshot.tar.gz", "preflight.json",
                                 "CENTER_RELATIVE.jsonl", "CONTACT_POINT.jsonl")), "FIXED_ENTRY_SEAL")
    source_paths = (
        replay.RUNNER, replay.SAFETY,
        str(PACKAGE / "src/terminal_synthetic_deck_trajectory.cpp"),
        str(PACKAGE / "include/aruco_precision_landing_cpp/terminal_synthetic_deck_trajectory.hpp"),
        str(PACKAGE / "src/terminal_nominal_model.cpp"),
        str(PACKAGE / "include/aruco_precision_landing_cpp/terminal_nominal_model.hpp"),
        str(PACKAGE / "include/aruco_precision_landing_cpp/contact_relative_state.hpp"),
        str(PACKAGE / "test/terminal_nmpc_offline/terminal_continuous_plant.cpp"),
        str(PACKAGE / "test/contact_postcapture_offline/contact_postcapture_evaluator.cpp"),
    )
    with tarfile.open(root / PAIR / "source_snapshot.tar.gz") as snapshot:
        for path in source_paths:
            raw = snapshot.extractfile(path).read()
            require(digest(raw) == manifest["source_files"][path]["sha256"]
                    and (root / path).read_bytes() == raw, "ARCHIVED_SOURCE_MISMATCH", path)
    old_pins, files, _, frozen = replay.load_archive(root)
    require(len(old_pins) == 41 and frozen == preflight["inputs"]["CENTER_RELATIVE"],
            "ARCHIVED_FIXED_INPUT")
    return pins, plan["data"], frozen, read(str(CONFIG)), files[replay.TRACE]


def validate_permit(permit):
    require(type(permit) is dict and set(permit) == PERMIT_FIELDS.keys() | TEXT_FIELDS, "PERMIT_SCHEMA")
    for key, expected in PERMIT_FIELDS.items():
        actual = permit[key]
        kind = (int, float) if key == "roll_rate_bias_rad_s" else (type(expected),)
        require(type(actual) in kind, "PERMIT_TYPE", key)
        if key == "roll_rate_bias_rad_s":
            require(replay.finite(actual) and 0 < abs(actual) <= 1.5, "PERMIT_BIAS_DOMAIN", key)
        require(actual == expected, "PERMIT_VALUE", key)
    require(all(type(permit[k]) is str and permit[k].strip() for k in TEXT_FIELDS), "PERMIT_TEXT")


def read_permit(path):
    def unique(pairs):
        value = dict(pairs)
        require(len(value) == len(pairs), "DUPLICATE_PERMIT_FIELD")
        return value

    permit = json.loads(path.read_bytes(), object_pairs_hook=unique)
    validate_permit(permit)
    return permit


def fixed_commands(frozen, rows, config, permit, project):
    """Replay the archived precontact input format and the per-arm command latch."""
    validate_permit(permit)
    schedule, previous = frozen["schedule"], frozen["previous"]
    epoch, origin, tc, deadline = (frozen[k] for k in
        ("epoch", "epoch_origin_s", "tc_abs_s", "mission_deadline_abs_s"))
    scene = frozen["scene"]
    dt = scene["planning_step_s"]
    require((epoch, origin, tc, deadline, dt, len(schedule)) ==
            (replay.EPOCH, replay.ORIGIN, replay.TC, replay.DEADLINE, replay.TICK, 16),
            "FIXED_TIMEBASE")
    require((scene["id"], scene["seed"], frozen["arm"], frozen["old_outcome"],
             tuple(frozen["control_units"])) == (permit["scene"], permit["seed"], permit["baseline"],
                                                "TIMEOUT", replay.UNITS), "FIXED_SCENE")
    constraints = config["constraints"]
    require(tuple(constraints["control_lower"]) == replay.LOWER
            and tuple(constraints["control_upper"]) == replay.UPPER
            and tuple(constraints["control_slew_scale"]) == replay.DELTA, "FIXED_COMMAND_LIMITS")
    start = rows[0]
    packed = [v for k in ("p_com_ned_m", "v_com_ned_mps", "quaternion_wxyz", "omega_body_frd_radps")
              for v in frozen["actual_state"][k]]
    previous_id = previous["identity"]
    require((previous_id, previous["sequence"], previous["epoch"], previous["adopted_abs_s"])
            == ("TERMINAL_U0:19", 19, epoch, 1000.95)
            and (start["kind"], start["arm"], start["time_abs_s"]) == ("START", permit["baseline"], tc)
            and start["previous_identity"] == previous_id and start["previous"] == previous["u"]
            and start["state"] == {"packed": packed, "contacted": False}
            and packed[10:] == previous["u"][1:] and min(start["metrics"]["gap_m"]) > 0,
            "AIRBORNE_HANDOFF")
    adopted = [(n, row) for n, row in enumerate(rows, 1)
               if row["kind"] == "ADOPT" and row["source"] == "SEALED_FIXED"]
    require(len(adopted) == len(schedule), "FIXED_ADOPTION_COUNT")
    a_old = b_old = tuple(previous["u"])
    result = []
    for tick, (fixed, (line, actual)) in enumerate(zip(schedule, adopted)):
        seq = 20 + tick
        identity = f"SEALED_FIXED:{seq}"
        now = tc + tick * dt
        meta = dict(epoch=epoch, sequence=seq, time_abs_s=now, identity=identity, old_id=previous_id)
        require(all(type(fixed[k]) is type(v) and fixed[k] == v for k, v in meta.items()),
                "FIXED_ADOPTION_IDENTITY", tick)
        require(all(actual[k] == v for k, v in meta.items())
                and actual["source_epoch"] == epoch and actual["created_abs_s"] == now
                and actual["old"] == list(a_old) and not actual["before"]["contacted"]
                and not actual["state"]["contacted"], "HISTORICAL_ADOPTION_CHAIN", line)
        base = replay.vector(fixed["u"], 4, f"schedule[{tick}].u")
        require(base == tuple(actual["u"]), "HISTORICAL_ADOPTION_COMMAND", line)
        req = (base[0], base[1] + permit["roll_rate_bias_rad_s"], *base[2:]) if tick == TICK else base
        a, b = (replay.adjudicate(old, request) for old, request in ((a_old, base), (b_old, req)))
        require(project(a_old, base) == a["projected"] == base
                and project(b_old, req) == b["projected"] == req, "FIXED_PROJECTOR_OR_HEADROOM", tick)
        delta = sub(b["projected"], a["projected"])
        require(delta == (0., BIAS if tick == TICK else 0., 0., 0.), "PLANNED_ADOPTION_DELTA", tick)
        result.append(dict(meta, tick=tick, local_s=now-origin, hold_s=dt,
                           historical_adopt_line=line, A=dict(a, previous=a_old),
                           B=dict(b, previous=b_old), planned_delta=delta))
        a_old, b_old, previous_id = a["projected"], b["projected"], identity
    return result


def add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def scale(c, a):
    return tuple(c * x for x in a)


def dot(a, b):
    return sum(x * y for x, y in zip(a, b))


def cross(a, b):
    x, y, z = a
    u, v, w = b
    return y*w-z*v, z*u-x*w, x*v-y*u


def rotate(q, a):
    w, *v = q
    t = scale(2, cross(v, a))
    return add(add(a, scale(w, t)), cross(v, t))


def same_state(frozen, config, rows, plan):
    """Recompute snapshot rates independently of archived evaluator outputs."""
    model = config["model"]
    arms = [sub(foot, model["r_bg_body_m"]) for foot in model["support_points_body_m"]]
    require([list(a) for a in arms] == plan["arms_from_com_frd_m"], "FOOT_GEOMETRY")
    result = []
    for tick, left_line, adopt_line in ((12, 133, 134), (14, 155, 156)):
        left, adopt = rows[left_line-1], rows[adopt_line-1]
        expected = next(record for record in plan["analysis_ticks"] if record["tick"] == tick)
        now = adopt["time_abs_s"]
        packed = left["next_or_trial"]["packed"]
        require(left["kind"] == "STEP" and adopt["kind"] == "ADOPT"
                and left["end_abs_s"] == now == expected["time_abs_s"]
                and left["identity"] == adopt["old_id"] == expected["prior_id"]
                and adopt["identity"] == expected["id"]
                and left["next_or_trial"] == adopt["before"] and not adopt["before"]["contacted"]
                and packed == expected["left_state_p_v_q_w"]
                and packed[10:] == adopt["old"][1:] and adopt["state"]["packed"] == packed[:10] + adopt["u"][1:]
                and adopt["old"] == expected["prior_u"] and adopt["u"] == expected["original_u"],
                "SAME_STATE_PROVENANCE", tick)
        require(adopt["forecast_available_abs_s"] is None
                and not ({"forecast_issued_abs_s", "forecast_payload"} & adopt.keys()),
                "HISTORICAL_FORECAST_EVIDENCE", tick)
        p, v, q, w = packed[:3], packed[3:6], packed[6:10], packed[10:]
        t = now - frozen["epoch_origin_s"]
        h, wh, phase_h = frozen["scene"]["heave"]
        r, wr, phase_r = frozen["scene"]["roll"]
        deck_z, deck_z_dot = h * math.sin(wh*t + phase_h), h*wh*math.cos(wh*t + phase_h)
        roll, roll_dot = r * math.sin(wr*t + phase_r), r*wr*math.cos(wr*t + phase_r)
        s, c = math.sin(roll), math.cos(roll)
        # Rx(pi)Rx(roll) 的列将甲板轴映射至 NED，第三列为向上法向。
        x_axis, y_axis, normal = (1, 0, 0), (0, -c, -s), (0, s, -c)
        normal_dot = (0, roll_dot*c, roll_dot*s)
        body_normal = rotate((q[0], *scale(-1, q[1:])), normal)

        def feet(omega):
            rho, vn, vt = [], [], []
            for arm in arms:
                displacement = sub(add(p, rotate(q, arm)), (0, 0, deck_z))
                velocity = sub(add(v, rotate(q, cross(omega, arm))), (0, 0, deck_z_dot))
                axes = (x_axis, y_axis, normal)
                coords = tuple(dot(axis, displacement) for axis in axes)
                relative = sub(tuple(dot(axis, velocity) for axis in axes),
                               cross((roll_dot, 0, 0), (*coords[:2], 0)))
                rho.append(coords)
                vn.append(relative[2])
                vt.append(math.hypot(*relative[:2]))
            return dict(gap_m=[p[2] for p in rho], rho_deck_m=rho, vn_mps=vn, vt_mps=vt)

        actual, a = feet(w), feet(adopt["u"][1:])
        gaps = a["gap_m"]
        low = [i for i, g in enumerate(gaps) if g == min(gaps)]
        high = [i for i, g in enumerate(gaps) if g == max(gaps)]
        require((low, high) == ([0], [3]), "GAP_EXTREMA", tick)
        i, j = high[0], low[0]
        d = sub(arms[i], arms[j])
        k = [dot(body_normal, cross(x_axis, arm)) for arm in arms]
        gain = k[i] - k[j]
        rate = a["vn_mps"][i] - a["vn_mps"][j]
        formula_rate = dot(normal_dot, rotate(q, d)) + dot(normal, rotate(q, cross(adopt["u"][1:], d)))
        bias = -rate/gain
        require(gain < 0 < rate and abs(rate - formula_rate) <= 1e-15
                and abs(bias - expected["growth_cancelling_bias_rad_s"]) <= 1e-15, "SIGNED_GAIN", tick)
        for values, reference in (
            (normal, expected["deck_up_ned"]), (body_normal, expected["deck_up_in_body_frd"]),
            (k, expected["derivative_m_per_rad"]), (gaps, expected["gap_m"]),
            ((roll, roll_dot, gain, rate, max(gaps)-min(gaps)),
             tuple(expected[key] for key in ("roll_deck_rad", "deck_roll_rate_rad_s",
                                            "range_gain_m_per_rad", "range_rate_mps", "range_m"))),
            *((snap[key], row["metrics"][key]) for snap, row in ((actual, left), (a, adopt))
              for key in ("gap_m", "vn_mps", "vt_mps")),
        ):
            require(max(map(abs, sub(values, reference))) <= 1e-15, "KINEMATIC_READBACK", tick)
        snapshot = dict(tick=tick, time_abs_s=now, local_s=t, left_line=left_line, adopt_line=adopt_line,
                        previous_identity=adopt["old_id"], identity=adopt["identity"],
                        left_state_p_v_q_w=packed, adopted_omega_frd_rad_s=adopt["u"][1:],
                        normal_ned=normal, normal_derivative_ned_rad_s=normal_dot,
                        normal_frd=body_normal, roll_deck_rad=roll, deck_roll_rate_rad_s=roll_dot,
                        minimum_feet=low, maximum_feet=high, min_max_range_m=max(gaps)-min(gaps),
                        k_m_per_rad=k, K_m_per_rad=gain, left_actual=actual, A_same_left=a,
                        A_range_rate_mps=rate, derivative_formula_mps=formula_rate,
                        cancelling_bias_rad_s=bias, forecast_available_abs_s=None)
        if tick == TICK:
            b = feet((adopt["u"][1]+BIAS, *adopt["u"][2:]))
            b_rate = b["vn_mps"][i] - b["vn_mps"][j]
            require(abs(bias - BIAS) <= 1e-15 and abs(b_rate) <= 1e-15 and all(
                abs(vb - va - ki*BIAS) <= 1e-15
                for va, vb, ki in zip(a["vn_mps"], b["vn_mps"], k)), "INSTANT_CANCELLATION")
            snapshot.update(B_same_left=b, B_range_rate_mps=b_rate,
                            first_order_relative_m=replay.TICK * gain * BIAS)
        limits = config["constraints"]
        for kind in ("left_actual", "A_same_left", "B_same_left"):
            if kind in snapshot:
                snap = snapshot[kind]
                require(all(limits["terminal_normal_speed_lower_mps"] <= vn
                            <= limits["terminal_normal_speed_upper_mps"] for vn in snap["vn_mps"])
                        and all(vt <= limits["terminal_tangential_speed_max_mps"] for vt in snap["vt_mps"]),
                        "SAME_STATE_SPEED_GATE", (tick, kind))
        result.append(snapshot)
    return dict(arms_frd_m=arms, analysis_ticks=result, support_entry_reachability="UNKNOWN")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("t3", type=Path)
    args = parser.parse_args()
    try:
        pins, *_ = verify_sources(args.root, args.t3)
        print(f"PASS {len(pins)} pins and 41 archived replay pins")
    except (OSError, KeyError, ValueError, tarfile.TarError, replay.ReplayError) as exc:
        sys.exit(f"BLOCKED_SOURCE_OR_FIXED_ENTRY: {exc}")

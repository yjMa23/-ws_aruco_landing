"""Bind the archived sources and verify the declared Pair 2 schedule without a plant."""
import argparse
import gzip
import hashlib
import json
import math
import sqlite3
from contextlib import closing
import subprocess
import sys
import tarfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
PAIR1 = HERE.parent / "t3_dynamic_contact_pair_1_offline"
REGRESSION = HERE.parent / "t3_single_cycle_command_replay_offline"
sys.path.insert(0, str(REGRESSION))
import replay

STAGE = "t3-dynamic-contact-pair-2-752c8c4e1f"
JOB = "t3-dynamic-contact-p-20261203-095404-c30625f56cd5"
DOC = "docs/reference/T3_DYNAMIC_CONTACT_PAIR_2.md"
PAIR_DIR = "src/aruco_precision_landing_cpp/test/t3_dynamic_contact_pair_2_offline"
PLAN_SHA = "89705dccc53edc1fc8b45deda26f65102be9c067289b3242540ada2a6cae481f"
BASE_SHA = "ddf1eede19c040adfcced3bafa130c4b5f612490"
DELIVERY_SHA = "4d36aee40d6bfc7286c7c00e1fed10723518aca4"
BLOCK_SHA = "073ff6093a841921be68b8f57ef1da53bc17bffe340c76e40222d83cd95b5469"
ACCEPT_SHA = "aac0c56599c4236dea819a30318cb5726b0794c3a15798937558c7aced5c25ab"
COMMON_SHA = "134aed4c3b3f5e60097308c0ec8d06c9ab270e16608403430c4de688dd9b228b"
PAIR1_STAGE = "t3-dynamic-contact-pair-1-b7bb8d3ae1"
BATCH = "mpc_dynamic_ab_20261203"
HIST = Path("build/contact_dynamic_causal_pair_20261201")
PKG = Path("src/aruco_precision_landing_cpp")
CONFIG = PKG / "config/terminal_nmpc_synthetic_development.json"
PROXY_SOURCE = PKG / "test/contact_dynamic_causal_pair_offline/audit.py"
PROXY_RESULT = "docs/reference/evidence/dynamic-causal-contact-pair-audit-20261201.json"
HISTORICAL_DOC_SHA = "e6360ce1f11d5e6c507658a74903125f668ac0d228fee54e6f571c72c3dea5b9"
REJECTED_STAGE_SHA = "6f6c6074ad1322ce22a7a7ac6c5529a374c7f83651776e225fa3b7b6741c33d8"
REJECTED_RESULT_SHA = "251e61e1bafb82cedf3f87c5970797ab4d56515328f53ca30b22c372a8619c3a"
REJECTED_SNAPSHOT_SHA = "87059b438e3526b9e66d9005294c311bb51f69b142b06c5e3bc574c6bf081236"
REJECTED_RECEIPT_SHA = "73d33210e52fec673756dd447e99c45fa68055cc7293be402d44ead5a6d291b4"
REJECTED_REVIEW_SHA = "b34170a4de4a35f0c94e9d79b57396a4afa9bf536235bcf400822dd5d38b4cc7"
REJECTED_DOC_MODE = 0o100600

FROZEN_PATHS = {str(path): key for path, key in (
    (HIST / "CENTER_RELATIVE.jsonl", "A_raw_trace_jsonl"),
    (HIST / "manifest.json", "historical_manifest"),
    (HIST / "preflight.json", "original_preflight"),
    (CONFIG, "original_model_config"),
)}
EVALUATOR_MEMBERS = (
    "test/contact_dynamic_causal_pair_offline/runner.cpp",
    "test/contact_window_interface_offline/window_safety.hpp",
    "test/contact_postcapture_offline/contact_postcapture_evaluator.cpp",
    "test/contact_postcapture_offline/contact_postcapture_evaluator.hpp",
    "test/contact_postcapture_offline/postcapture_dwell_evidence.hpp",
    "test/terminal_nmpc_offline/terminal_continuous_plant.cpp",
    "src/terminal_nominal_model.cpp",
    "src/terminal_synthetic_deck_trajectory.cpp",
    "config/terminal_nmpc_synthetic_development.json",
)


def require(condition, reason, location=None):
    if not condition:
        raise ValueError(f"{reason} @ {location}" if location is not None else reason)


def sha(raw):
    return hashlib.sha256(raw).hexdigest()


def canonical(value):
    return json.dumps(value, sort_keys=True, separators=(",", ":"), ensure_ascii=True,
                      allow_nan=False).encode("utf-8")


def unique_fields(pairs):
    value = dict(pairs)
    require(len(value) == len(pairs), "DUPLICATE_JSON_FIELD")
    return value


def planning(path):
    try:
        raw = path.read_bytes()
    except FileNotFoundError as exc:
        raise ValueError(f"BLOCKED_PLANNING_EVIDENCE_SOURCE @ {path}") from exc
    value = json.loads(raw, object_pairs_hook=unique_fields)
    require(len(raw) == 111009 and raw.isascii() and raw == canonical(value),
            "PLANNING_CANONICAL_BYTES", path)
    require(sha(raw) == PLAN_SHA, "PLANNING_SHA256", path)
    return value


def file_bytes(path, expected=None):
    try:
        raw = path.read_bytes()
    except FileNotFoundError as exc:
        raise ValueError(f"MISSING_SOURCE @ {path} expected {expected}") from exc
    if expected is not None:
        require(sha(raw) == expected, "SOURCE_SHA256", f"{path} expected {expected} actual {sha(raw)}")
    return raw


def read(path):
    return json.loads(file_bytes(path))


def git_read(git_dir, *args):
    result = subprocess.run(["git", "--no-optional-locks", "-C", str(git_dir), *args],
                            capture_output=True, timeout=5, check=False)
    require(result.returncode == 0, "GIT_OBJECT_READ", f"{git_dir} {args}")
    return result.stdout


def refusal(t3):
    run = t3 / "runs" / JOB
    stage_path = t3 / "local_stages" / f"{STAGE}.json"
    receipt_path = t3 / "local_reviews" / JOB / "receipt.json"
    stage = read(stage_path)
    result = read(run / "result.json")
    before = read(run / "before.json")
    inventory = json.loads(file_bytes(run / "before_files.json", result["before_files_sha256"]))
    task = read(run / "task.json")
    review = read(run / "review.json")
    receipt = json.loads(file_bytes(receipt_path, REJECTED_RECEIPT_SHA))
    require(sha(canonical(stage)) == REJECTED_STAGE_SHA and
            sha(canonical(review)) == REJECTED_REVIEW_SHA and
            sha(canonical({k: v for k, v in result.items() if k != "result_digest"}))
            == result["result_digest"] == REJECTED_RESULT_SHA,
            "REJECTED_RECORD_IDENTITY")
    report = json.loads(file_bytes(receipt_path.with_name("report.json"), receipt["report_sha256"]))
    require(report["decision"] == "block" and report["note"] == review["note"] and
            receipt["job_id"] == JOB and review["decision"] == "block" and
            review["receipt_sha256"] == REJECTED_RECEIPT_SHA and
            all(doc["reviewed_snapshot"] == REJECTED_SNAPSHOT_SHA and
                doc["result_digest"] == REJECTED_RESULT_SHA and doc["stage_digest"] == REJECTED_STAGE_SHA
                for doc in (receipt, report, review)), "REJECTED_RECEIPT_BINDING")
    require(sha(canonical(task)) == result["task_digest"] and task["id"] == JOB and
            task["timeout_seconds"] == 2700 and task["allowed_paths"] == stage["allowed_paths"]
            == [DOC, PAIR_DIR] and PLAN_SHA in task["prompt"], "REJECTED_TASK_IDENTITY")
    require(len(inventory) == 333 and inventory.keys() == before["paths"].keys() and
            not any(p == DOC or p.startswith(PAIR_DIR + "/") for p in inventory) and
            sha(canonical(before)) == result["before_snapshot"] == stage["baseline_snapshot"] and
            result["changed_paths"] == [DOC] and not result["head_changed"], "REJECTED_FILE_INVENTORY")
    paths = {**before["paths"], DOC: ["??", None, [REJECTED_DOC_MODE, HISTORICAL_DOC_SHA]]}
    require(sha(canonical({**before, "paths": paths})) ==
            result["after_snapshot"] == REJECTED_SNAPSHOT_SHA, "REJECTED_SNAPSHOT")
    require("digest convention" in review["note"] and PLAN_SHA in review["note"],
            "REJECTED_REASON")
    for name in ("stdout.jsonl", "stderr.log"):
        file_bytes(run / name, result["log_sha256"][name])
    return stage, dict(kind="original_refusal", stage_sha256=REJECTED_STAGE_SHA,
                       stage_path=str(stage_path), result_sha256=REJECTED_RESULT_SHA,
                       result_path=str(run / "result.json"), snapshot_sha256=REJECTED_SNAPSHOT_SHA,
                       receipt_sha256=REJECTED_RECEIPT_SHA, receipt_path=str(receipt_path),
                       review_sha256=REJECTED_REVIEW_SHA, review_path=str(run / "review.json"),
                       archived_file_entries=len(inventory), only_delta=DOC,
                       original_doc_sha256=HISTORICAL_DOC_SHA, original_permit_present=False,
                       original_test_dir_present=False, expected="BLOCKED_PLANNING_EVIDENCE_SOURCE")


def source_bindings(root, t3, git_dir, adapter):
    stage, rejected = refusal(t3)
    records = [rejected]
    require(len(stage["contracts"]) == 29, "STAGE_CONTRACT_COUNT")
    for pin in stage["contracts"]:
        file_bytes(Path(pin["path"]), pin["sha256"])
    b = t3 / BATCH
    plan_path = b / "planning-evidence" / f"{PLAN_SHA}.json"
    plan = planning(plan_path)
    records.append(dict(kind="planning", path=str(plan_path), bytes=111009,
                        raw_sha256=PLAN_SHA, canonical_sha256=PLAN_SHA, ascii=True,
                        trailing_newline=False, matches_issued=True, stage_pins=29))
    frozen_map = plan["context"]["frozen_physics"]["source_sha256"]
    sources = plan["first_pair_supplement"]["sources"]
    require(set(frozen_map) == FROZEN_PATHS.keys(), "FROZEN_PHYSICS_KEYS")
    require(plan["context"]["remote_sha"] == BASE_SHA and plan["context"]["pair"] == 2
            and plan["first_pair_delivery"] == DELIVERY_SHA, "PLANNING_DELIVERY_IDENTITY")

    def record(field, key, want, raw, path, custody):
        actual = sha(raw)
        require(actual == want, "PLANNING_SOURCE_BINDING", f"{field}.{key} @ {path} expected {want} actual {actual}")
        records.append(dict(kind="source", field=field, key=key, path=str(path), custody=custody,
                            expected_sha256=want, sha256=actual, bytes=len(raw)))
        return raw

    def blob(commit, path):
        return git_read(git_dir, "cat-file", "blob", f"{commit}:{path}")

    delivery = b / "delivery/pair-1"
    prereg = t3 / "git_sync_receipts" / f"{PAIR1_STAGE}.json"
    historical_receipt = read(t3 / "git_sync_receipts/dynamic-causal-contact-pair-20261201.json")
    receipt = read(delivery / "receipt.json")
    baseline = read(prereg)
    require(receipt["remote_sha"] == receipt["commit_sha"] == DELIVERY_SHA and
            receipt["parent_sha"] == baseline["remote_sha"] == baseline["commit_sha"] == BASE_SHA
            and git_read(git_dir, "rev-parse", f"{DELIVERY_SHA}^").decode().strip() == BASE_SHA,
            "DELIVERY_GIT_CUSTODY")
    audit_record = next(v for v in historical_receipt["files"] if v["path"] == str(PROXY_SOURCE))
    require(audit_record["sha256"] == sources["original_proxy_audit_source"] and
            git_read(git_dir, "rev-parse", f"{BASE_SHA}:{PROXY_SOURCE}").decode().strip() == audit_record["blob"],
            "ORIGINAL_PROXY_RECEIPT")
    for path, key in FROZEN_PATHS.items():
        raw = file_bytes(root / path, frozen_map[path])
        record("context.frozen_physics.source_sha256", path, frozen_map[path], raw, root / path, "archived files")
        require(frozen_map[path] == sources[key], "FROZEN_AND_SUPPLEMENT_MAPS_DISAGREE", path)
    exp = Path(f"experiments/{BATCH}/pair-1")
    file_sources = {
        "A_raw_trace_jsonl": b / "ledger/pair-1/A/trace.jsonl",
        "B_raw_trace_jsonl": b / "ledger/pair-1/B/trace.jsonl",
        "frozen_adapter": adapter,
        "frozen_runner": root / HIST / "runner",
        "historical_manifest": root / HIST / "manifest.json",
        "original_preflight": root / HIST / "preflight.json",
        "preregistration_git_receipt": prereg,
    }
    commit_sources = {
        "historical_proxy_crosscheck": (BASE_SHA, PROXY_RESULT, root / HIST / "review/capture_audit.json"),
        "original_evidence": (DELIVERY_SHA, exp / "evidence.json", delivery / "evidence.json"),
        "original_model_config": (BASE_SHA, CONFIG, root / CONFIG),
        "original_proxy_audit_source": (BASE_SHA, PROXY_SOURCE, root / PROXY_SOURCE),
        "original_vote": (DELIVERY_SHA, exp / "review.json", delivery / "review.json"),
        "spec": (DELIVERY_SHA, exp / "spec.json", b / "pairs/pair-1/spec.json"),
    }
    require(sources.keys() == file_sources.keys() | commit_sources.keys(), "SUPPLEMENT_SOURCE_KEYS")
    raw_sources = {}
    section = "first_pair_supplement.sources"
    for name, path in file_sources.items():
        raw_sources[name] = record(section, name, sources[name], file_bytes(path), path, "original file bytes")
    for name, (commit, path, archive_copy) in commit_sources.items():
        raw_sources[name] = record(section, name, sources[name], blob(commit, path), f"{commit}:{path}",
                                   f"git blob in {git_dir}")
        record(section, name, sources[name], file_bytes(archive_copy), archive_copy, "independent archive copy")
    for arm in ("A", "B"):
        path = exp / arm / "trace.jsonl.gz"
        name = f"{arm}_raw_trace_jsonl"
        require(gzip.decompress(blob(DELIVERY_SHA, path)) == raw_sources[name], "TRACK_DELIVERED_BLOB", path)
        record(section, name, sources[name], raw_sources[name], f"{DELIVERY_SHA}:{path}",
               f"gzip-decoded git blob in {git_dir}")

    protocol = read(b / "protocol.json")
    manifest, preflight = (json.loads(raw_sources[k]) for k in ("historical_manifest", "original_preflight"))
    spec = json.loads(raw_sources["spec"])
    require(sources["frozen_runner"] == preflight["runner_sha256"] ==
            manifest["artifacts"]["runner"]["sha256"] == spec["program_sha256"] ==
            protocol["frozen_scientific_files"]["runner"] and
            sources["frozen_adapter"] == spec["adapter_sha256"] == protocol["runtime"]["permit.py"],
            "FROZEN_ENTRY")
    for name, expected in protocol["frozen_scientific_files"].items():
        file_bytes(root / HIST / name, expected)
    snapshot_path = root / HIST / "source_snapshot.tar.gz"
    with tarfile.open(snapshot_path, "r:gz") as snapshot:
        for member in (str(PKG / path) for path in EVALUATOR_MEMBERS):
            expected = manifest["source_files"][member]["sha256"]
            record("original_evaluator.source_snapshot", member, expected,
                   snapshot.extractfile(member).read(), f"{snapshot_path}!{member}", "tar member")
            file_bytes(root / member, expected)

    original, vote = (json.loads(raw_sources[k]) for k in ("original_evidence", "original_vote"))
    supplement = read(delivery / "supplement-v1/evidence.json")
    supplement_vote = read(delivery / "supplement-v1/review.json")
    supplements_path = exp / "supplement"
    for name, local in (("review.json", supplement_vote), ("evidence.json", supplement),
                        ("observations.json", plan["first_pair_supplement"]),
                        ("window-decisions.json", plan["window_decision_audit"])):
        path = supplements_path / name
        data = blob(DELIVERY_SHA, path)
        require(json.loads(data) == local, "SUPPLEMENT_GIT_BINDING", path)
        records.append(dict(kind="delivery_blob", path=f"{DELIVERY_SHA}:{path}",
                            git_dir=str(git_dir), sha256=sha(data), bytes=len(data)))
    require(vote == plan["first_pair_original_refusal"] and
            original["result_digest"] == vote["result_digest"] == plan["first_pair_original_subject"]
            == receipt["original_result_digest"] == BLOCK_SHA and vote["decision"] == "block" and
            supplement_vote == plan["first_pair_review"] and
            supplement["result_digest"] == supplement_vote["result_digest"] == receipt["result_digest"]
            == ACCEPT_SHA and supplement_vote["decision"] == "accept", "PAIR1_DECISIONS")

    run_permit = read(b / "pairs/pair-1/authorization.json")
    delivered_permit = json.loads(blob(DELIVERY_SHA, exp / "authorization.json"))
    require(all(run_permit[k] == delivered_permit[k] for k in ("pair", "remote_sha", "stage_id")) and
            all(d["permit_digest"] == COMMON_SHA
                for d in (original, supplement, receipt, spec, run_permit, delivered_permit))
            and original["input_sha256"] == supplement["input_sha256"] == spec["input_sha256"],
            "PAIR1_INPUT_AND_EXECUTION_BINDING")
    db_path = b / "ledger/ledger.sqlite3"
    with closing(sqlite3.connect(db_path.as_uri() + "?mode=ro&immutable=1", uri=True)) as conn:
        permits = conn.execute("select pair,fingerprint,permit_json from permits").fetchall()
        attempts = conn.execute("select pair,arm,charged_at,ended_at,result from attempts order by pair,arm").fetchall()
    require(len(permits) == 1 and permits[0][0] == 1 and json.loads(permits[0][2]) == spec
            and permits[0][1] == sha(permits[0][2].encode()) and
            [(row[0], row[1]) for row in attempts] == [(1, "A"), (1, "B")] and
            all(d["charged"] == 2 and d["remaining"] == 4 for d in (original, supplement)),
            "READONLY_LEDGER_BINDING")
    delivered_ledger = json.loads(blob(DELIVERY_SHA, exp / "ledger.json"))
    require(delivered_ledger["charged"] == 2 and delivered_ledger["remaining"] == 4,
            "DELIVERED_LEDGER_COUNTS")
    traces = {}
    for _, arm, start, end, ledger_raw in attempts:
        raw = raw_sources[f"{arm}_raw_trace_jsonl"]
        trace = [json.loads(line) for line in raw.splitlines()]
        traces[arm] = trace
        ledger = json.loads(ledger_raw)
        prior = original["arms"][arm]
        historical = plan["first_pair_supplement"]["terminal"][arm]
        final = trace[-1]
        require(prior == supplement["arms"][arm] and
                (start, end, ledger) == (prior["charged_at"], prior["ended_at"], prior["result"])
                and ledger["input_sha256"] == spec["input_sha256"][arm] and
                ledger["permit_digest"] == COMMON_SHA and ledger["trace_sha256"] == sha(raw) and
                final["kind"] == "END" and len(trace) == historical["end_line"] and
                final["reason"] == ledger["outcome"] == historical["end_reason"] and
                final["time_abs_s"] == trace[-2]["end_abs_s"] == historical["end_time_abs_s"] and
                ledger["solver_calls"] == ledger["retries"] == 0, "PAIR1_ARM_LEDGER_AND_END", arm)
        records.append(dict(kind="pair1_ledger", path=str(db_path), arm=arm, input_sha256=ledger["input_sha256"],
                            common_execution_sha256=COMMON_SHA, trace_sha256=sha(raw),
                            end_abs_s=final["time_abs_s"], outcome=final["reason"], end_line=len(trace),
                            charged_at=start, ended_at=end, original_steps=ledger["steps"],
                            original_wall_s=ledger["elapsed_s"], original_solver_calls=0, original_retries=0))
    records.append(dict(kind="pair1_decisions", delivery_commit=DELIVERY_SHA, parent_commit=BASE_SHA,
                        original_block=BLOCK_SHA, supplement_accept=ACCEPT_SHA,
                        charged=2, remaining=4, pairs_used=1, research_starts=2))
    return records, plan, protocol, preflight["inputs"]["CENTER_RELATIVE"], json.loads(raw_sources["original_model_config"]), traces


TICK, BIAS = 12, -0.10449231824660699
PERMIT_FIELDS = dict(version=1, pair=2, scene="analytic_heave_roll", baseline="CENTER_RELATIVE",
                     seed=0, policy="early_roll_rate_bias", first_tick=TICK, last_tick=TICK,
                     roll_rate_bias_rad_s=BIAS)
TEXT_FIELDS = {"hypothesis", "evidence", "stop_conditions"}
REQUEST_FIELDS = {"epoch", "sequence", "time_abs_s", "identity", "old_id", "u"}
PREVIOUS_FIELDS = {"epoch", "sequence", "adopted_abs_s", "identity", "u"}
KIN_TOL = 1e-15
BIAS_TOL = 1e-13


def validate_permit(permit):
    require(type(permit) is dict and permit.keys() == PERMIT_FIELDS.keys() | TEXT_FIELDS, "PERMIT_SCHEMA")
    for key, expected in PERMIT_FIELDS.items():
        actual = permit[key]
        if key == "roll_rate_bias_rad_s":
            require(replay.finite(actual) and 0 < abs(actual) <= 1.5, "PERMIT_BIAS_DOMAIN", key)
        else:
            require(type(actual) is type(expected), "PERMIT_TYPE", key)
        require(actual == expected, "PERMIT_VALUE", key)
    require(all(type(permit[k]) is str and permit[k].strip() for k in TEXT_FIELDS), "PERMIT_TEXT")


def read_permit(folder):
    path = folder / "pair-permit.json"
    require(list(folder.glob("**/*permit*.json")) == [path] and not path.is_symlink(),
            "PERMIT_UNIQUENESS", folder)
    permit = json.loads(file_bytes(path), object_pairs_hook=unique_fields)
    validate_permit(permit)
    return permit


def sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def near(a, b, reason, where=None, tolerance=KIN_TOL):
    require(math.isclose(a, b, rel_tol=0, abs_tol=tolerance), reason, f"{where} {a!r} vs {b!r}")


def same_vector(a, b, reason, where):
    require(len(a) == len(b), reason, where)
    for actual, expected in zip(a, b):
        near(actual, expected, reason, where)


def fixed_inputs(frozen, config, rows):
    require(tuple(frozen["control_units"]) == replay.UNITS, "FIXED_CONTROL_UNITS")
    scene = frozen["scene"]
    require((frozen["epoch"], frozen["epoch_origin_s"], frozen["tc_abs_s"],
             frozen["mission_deadline_abs_s"], scene["planning_step_s"], scene["plant_step_s"])
            == (replay.EPOCH, replay.ORIGIN, replay.TC, replay.DEADLINE, replay.TICK, .005) and
            (scene["id"], scene["seed"], frozen["arm"], frozen["old_outcome"])
            == ("analytic_heave_roll", 0, "CENTER_RELATIVE", "TIMEOUT"), "FIXED_INPUT_TIME_AND_SCENE")
    limits = config["constraints"]
    require(tuple(limits["control_lower"]) == replay.LOWER and tuple(limits["control_upper"]) == replay.UPPER
            and tuple(limits["control_slew_scale"]) == replay.DELTA, "FROZEN_CONTROL_LIMITS")
    previous = frozen["previous"]
    packed = [v for k in ("p_com_ned_m", "v_com_ned_mps", "quaternion_wxyz", "omega_body_frd_radps")
              for v in frozen["actual_state"][k]]
    start = rows[0]
    require(start["kind"] == "START" and start["arm"] == frozen["arm"] and
            start["time_abs_s"] == replay.TC and (start["previous_identity"], start["previous"])
            == (previous["identity"], previous["u"]) and
            start["state"] == {"packed": packed, "contacted": False} and
            packed[10:] == previous["u"][1:] and min(start["metrics"]["gap_m"]) > 0,
            "FROZEN_AIRBORNE_HANDOFF")


def adopted_rows(rows):
    return [(i, row) for i, row in enumerate(rows, 1) if row["kind"] == "ADOPT"]


def coordinates(row):
    gaps = row["metrics"]["gap_m"]
    return dict(foot_gap_m=gaps, minimum_m=min(gaps), spread_m=max(gaps)-min(gaps),
                min_feet=[i for i, g in enumerate(gaps) if g == min(gaps)],
                max_feet=[i for i, g in enumerate(gaps) if g == max(gaps)])


def historical(traces, frozen, config, plan, proxy):
    a, b = traces["A"], traces["B"]
    require(a[:133] == b[:133], "PAIR1_PREINTERVENTION_MATCH")
    adopts = {}
    for arm, rows in traces.items():
        adopted = adopted_rows(rows)
        require(len(adopted) == (20 if arm == "A" else 16), "PAIR1_ADOPTION_COUNT", arm)
        prior_id, prior = frozen["previous"]["identity"], frozen["previous"]["u"]
        for tick, (line, row) in enumerate(adopted):
            source = "SEALED_FIXED" if tick < 16 else "SYNTHETIC_CAPTURE"
            identity = f"{source}:{tick+20}"
            now = replay.TC + tick * replay.TICK
            require(row["source"] == source and row["epoch"] == row["source_epoch"] == replay.EPOCH
                    and row["sequence"] == tick+20 and row["time_abs_s"] == row["created_abs_s"] == now
                    and row["identity"] == identity and (row["old_id"], row["old"]) == (prior_id, prior),
                    "PAIR1_HISTORICAL_ADOPTION_CHAIN", f"{arm}:{line}")
            prior_id, prior = identity, row["u"]
        for tick, line in ((11, 123), (12, 134), (13, 145), (15, 167)):
            require(adopted[tick][0] == line, "PAIR1_HISTORICAL_ADOPTION_LINE", arm)
        adopts[arm] = [dict(line=line, tick=row["sequence"]-20,
                            **{k: row[k] for k in ("epoch", "sequence", "time_abs_s", "identity", "old_id", "old", "u")})
                       for line, row in adopted[11:14]]
    delta = sub(b[133]["u"], a[133]["u"])
    require(delta == (0., 0.04673091640127113, 0., 0.) and
            a[133]["u"][1] == -.038495313517239546 and b[133]["u"][1] == .008235602884031586
            and b[144]["old"] == b[133]["u"] and b[144]["u"] == a[144]["u"]
            and b[144]["u"][1] == -.03688873097732798, "PAIR1_APPLIED_AND_RECOVERY")
    ag, bg = coordinates(a[144]), coordinates(b[144])
    foot_delta = b[166]["metrics"]["gap_m"][0] - a[166]["metrics"]["gap_m"][0]
    near(foot_delta, .000275195, "PAIR1_TARGET_FOOT_EFFECT", 167, tolerance=5e-10)
    require(bg["minimum_m"] > ag["minimum_m"] and bg["spread_m"] < ag["spread_m"] and
            min(b[-2]["metrics"]["gap_m"]) > 0 and all(r.get("event") is None for r in b),
            "PAIR1_HISTORICAL_GAP_OUTCOME")

    supplement = plan["first_pair_supplement"]
    event_rows = [(i, r) for i, r in enumerate(a, 1) if r.get("event") is not None]
    require(len(event_rows) == 1, "PAIR1_EVENT_COUNT")
    line, event_step = event_rows[0]
    event = event_step["event"]
    gates = supplement["first_touch_gates"]["A"]
    metrics = event["metrics"]
    captures = [(i, r) for i, r in adopted_rows(a) if r["source"] == "SYNTHETIC_CAPTURE"]
    capture_line, capture = captures[0]
    ev_time = event["time_abs_s"]
    require(line == gates["step_line"] == 177 and not event["left"]["contacted"]
            and event_step["event_provenance"] == "ORIGINAL_EVALUATOR_EVENT" and event["foot"] == gates["foot"] == 0
            and ev_time == gates["event_abs_s"] == 1001.7999013725895 and ev_time < capture["time_abs_s"] == 1001.8
            and capture_line == line+1 and capture["old"] == event_step["u"] and
            capture["before"] == event_step["next_or_trial"], "PAIR1_ACTUAL_EVENT_AND_CAPTURE")
    allowance = 1e-10
    require(gates["terminal42_original_allowance"] == allowance and
            min(metrics["terminal42"]) == gates["terminal42_min"] == proxy["event_terminal42_min_margin"]
            and min(metrics["terminal42"]) >= -allowance and proxy["event_terminal42_at_original_sample_allowance"]
            and metrics["gap_m"] == gates["gap_m"] and all(gates["original_first_touch_gate_checks"].values()),
            "PAIR1_EVENT_ORIGINAL_GATES")
    require(gates["footprint_margins"] == metrics["path39"][1:5]
            and metrics["vn_mps"][0] < 0 and gates["first_foot_impact_gate"] == "PASS",
            "PAIR1_FIRST_FOOT_ORIGINAL_GATES")
    for channel, key in (("vn_mps", "measured_vn_mps"), ("vt_mps", "measured_vt_mps")):
        same_vector(metrics[channel], gates[key], "PAIR1_EVENT_VELOCITY_BINDING", channel)
    limits = gates["original_thresholds"]
    require(all(config["constraints"][k] == v for k, v in limits.items())
            and limits == dict(terminal_normal_speed_lower_mps=-.05, terminal_normal_speed_upper_mps=.02,
                               terminal_tangential_speed_max_mps=.15, impact_impulse_max_ns=.1,
                               impact_energy_max_j=.005, impact_separating_speed_max_mps=.02)
            and all(-.05 <= x <= .02 for x in metrics["vn_mps"]) and all(x <= .15 for x in metrics["vt_mps"]),
            "PAIR1_ORIGINAL_VELOCITY_LIMITS")
    proxies = proxy["event_per_foot_impact_proxies"]
    require(proxies == gates["per_foot_impact_proxies"] and len(proxies) == 4 and
            all(p["foot"] == i and p["impulse_proxy_ns"] <= .1 and p["energy_proxy_j"] <= .005
                and p["separating_speed_proxy_mps"] <= .02 for i, p in enumerate(proxies)),
            "PAIR1_ORIGINAL_IMPACT_PROXIES")
    samples = [sample for row in a for sample in row.get("quiet_points", [])]
    require(len(samples) == proxy["quiet_samples"] == proxy["false_quiet_samples"] == 294
            and all(sample[1] is False for sample in samples) and
            not any(row.get("quiet_points") for row in b), "PAIR1_QUIET_SAMPLES")
    steps = [r for r in a if r["kind"] == "STEP" and r["end_abs_s"] >= ev_time]
    loads = [(r["end_abs_s"], [i for i, f in enumerate(r["metrics"]["fn_model_n"]) if f > 0]) for r in steps]
    changes = [list(v) for i, v in enumerate(loads) if i == 0 or loads[i-1][1] != v[1]]
    rebound = next(r["end_abs_s"] for r in steps if min(r["metrics"]["gap_m"]) > 0)
    near(changes[-1][0], 1001.820, "PAIR1_UNLOAD_TIME", tolerance=2e-12)
    near(rebound, 1001.830, "PAIR1_REBOUND_TIME", tolerance=2e-12)
    require([feet for _, feet in changes] == [[0], [0, 1], []] and
            not any(len(feet) == 4 for _, feet in loads), "PAIR1_SUPPORT_HISTORY")
    observation = supplement["observation"]
    require(observation["A"]["first_rebound_abs_s"] == rebound and
            observation["A"]["sampled_100ms"] == "NOT_MET" and
            observation["A"]["sampled_1s"] == observation["B"]["sampled_1s"] ==
            observation["B"]["sampled_100ms"] == "NOT_OBSERVED" and
            all(r["continuous_certificate"] == "UNKNOWN" and r["realtime_qualified"] == "NOT_EVALUATED"
                for r in observation.values()), "PAIR1_SAMPLED_DWELL")
    window = plan["window_decision_audit"]
    all_adopts = dict(A=adopted_rows(a), B=adopted_rows(b))
    for arm, control_rows in all_adopts.items():
        timing = [[i, r["time_abs_s"], r["created_abs_s"], r["forecast_available_abs_s"], r["source"],
                   r["sequence"], r["before"]["contacted"], r["metrics"]["gap_m"], r["metrics"]["vn_mps"],
                   r["metrics"]["vt_mps"]] for i, r in control_rows]
        require(window["arms"][arm]["rows"] == timing and all(
            not ({"forecast_issued_abs_s", "forecast_payload"} & r.keys()) for _, r in control_rows),
            "PAIR1_WINDOW_TRACE_BINDING", arm)
    require(window["decision"] == dict(actual_window_action="NOT_OBSERVED", adjusted_margin=None,
                adjusted_window="UNKNOWN", fully_observed_window_candidates=0, nominal_margin=None,
                nominal_window="UNKNOWN") and all(r["forecast_available_abs_s"] is None
                for rows in all_adopts.values() for _, r in rows[:16]) and
                all(r["forecast_available_abs_s"] == r["time_abs_s"] for _, r in captures),
                "PAIR1_WINDOW_UNKNOWN")
    return dict(kind="pair1_historical_readback", adoptions=adopts, applied_B_minus_A=delta,
                line_145_A=ag, line_145_B=bg, line_167_A=coordinates(a[166]),
                line_167_B=coordinates(b[166]), line_167_B_minus_A_foot0_m=foot_delta,
                B_end_gap_m=b[-2]["metrics"]["gap_m"], B_first_touch=None,
                first_touch=dict(line=line, foot=0, time_abs_s=ev_time, left=event["left"],
                                 gates=gates, **coordinates(event)),
                A_capture=dict(line=capture_line, identity=capture["identity"], time_abs_s=capture["time_abs_s"]),
                load_changes=changes, rebound_abs_s=rebound, quiet=observation,
                window=dict(window["decision"], fixed_no_available=32, capture_only_available=4))


def geometry(frozen, config, rows, plan, old_bias):
    """Compare matrix and quaternion kinematics on archived air-side left states."""
    def cross(a, b):
        x, y, z = a
        u, v, w = b
        return (y*w-z*v, z*u-x*w, x*v-y*u)

    def dot(a, b):
        return math.fsum(x*y for x, y in zip(a, b))

    def add(a, b):
        return tuple(x+y for x, y in zip(a, b))

    def scale(s, a):
        return tuple(s*x for x in a)

    def matrix_rotate(q):
        w, x, y, z = q
        matrix = ((1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)),
                  (2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)),
                  (2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)))
        return lambda v: tuple(dot(row, v) for row in matrix)

    def quaternion_rotate(q):
        def apply(v):
            t = scale(2, cross(q[1:], v))
            return add(add(v, scale(q[0], t)), cross(q[1:], t))
        return apply

    def extrema(gaps):
        return dict(min_feet=[i for i, g in enumerate(gaps) if g == min(gaps)],
                    max_feet=[i for i, g in enumerate(gaps) if g == max(gaps)],
                    spread_m=max(gaps)-min(gaps))

    model = config["model"]
    arms = [sub(foot, model["r_bg_body_m"]) for foot in model["support_points_body_m"]]
    physics = plan["context"]["frozen_physics"]
    require(model["r_bg_body_m"] == [0.02, -0.01, 0.03] and
            [list(a) for a in arms] == physics["arms_from_com_frd_m"] and len(arms) == 4, "FOOT_GEOMETRY")
    for arm, x, y in zip(arms, (-.145, .105, -.145, .105), (-.122, -.122, .142, .142)):
        same_vector(arm, (x, y, .197), "FOOT_COM_ARM", arm)

    results = []
    for tick, line in ((12, 134), (14, 156), (15, 167)):
        left, adopt = rows[line-2:line]
        packed = left["next_or_trial"]["packed"]
        u = adopt["u"][1:]
        t_abs = replay.TC + tick*replay.TICK
        require(left["kind"] == "STEP" and adopt["kind"] == "ADOPT" and
                left["end_abs_s"] == adopt["time_abs_s"] == t_abs and
                left["identity"] == adopt["old_id"] and left["u"] == adopt["old"]
                and left["next_or_trial"] == adopt["before"] and not adopt["before"]["contacted"]
                and adopt["state"] == {"packed": packed[:10]+u, "contacted": False}
                and packed[10:] == adopt["old"][1:], "GEOMETRY_SAME_LEFT_STATE", line)
        require(adopt["forecast_available_abs_s"] is None and
                not ({"forecast_issued_abs_s", "forecast_payload"} & adopt.keys()),
                "HISTORICAL_FORECAST_FIELDS", line)

        q = packed[6:10]
        near(dot(q, q), 1.0, "HAMILTON_UNIT_QUATERNION", line)
        t = t_abs - frozen["epoch_origin_s"]
        heave, wh, ph = frozen["scene"]["heave"]
        roll, wr, pr = frozen["scene"]["roll"]
        phi, phi_dot = roll*math.sin(wr*t+pr), roll*wr*math.cos(wr*t+pr)
        n = (0., math.sin(phi), -math.cos(phi))
        n_dot = (0., phi_dot*math.cos(phi), phi_dot*math.sin(phi))
        p = sub(packed[:3], (0., 0., heave*math.sin(wh*t+ph)))
        v = sub(packed[3:6], (0., 0., heave*wh*math.cos(wh*t+ph)))
        ex, ey = (1., 0., 0.), (0., -math.cos(phi), -math.sin(phi))
        rotate_matrix, rotate_quaternion = matrix_rotate(q), quaternion_rotate(q)
        rn = quaternion_rotate((q[0], *scale(-1, q[1:])))(n)

        def feet(rotate, omega):
            gaps, normal, tangent = [], [], []
            for arm in arms:
                z = add(p, rotate(arm))
                dz = add(v, rotate(cross(omega, arm)))
                gaps.append(dot(n, z))
                normal.append(dot(n_dot, z)+dot(n, dz))
                tangent.append(math.hypot(dot(ex, dz), dot(ey, dz)))
            return dict(gap_m=gaps, vn_mps=normal, vt_mps=tangent)

        matrix = feet(rotate_matrix, u)
        quat = feet(rotate_quaternion, u)
        before = feet(rotate_quaternion, packed[10:])
        for name in ("gap_m", "vn_mps", "vt_mps"):
            same_vector(matrix[name], quat[name], "INDEPENDENT_GEOMETRY", (tick, name))
            same_vector(matrix[name], adopt["metrics"][name], "ADOPTED_GEOMETRY", (tick, name))
            same_vector(before[name], left["metrics"][name], "LEFT_GEOMETRY", (tick, name))

        gains = [dot(rn, cross(ex, a)) for a in arms]
        same_vector(gains, [dot(n, rotate_matrix(cross(ex, a))) for a in arms],
                    "ROLL_GAIN_TWO_WAYS", tick)
        pairs = []
        for i in range(4):
            for j in range(i):
                d = sub(arms[i], arms[j])
                normal_term = dot(n_dot, rotate_matrix(d))
                angular_term = dot(n, rotate_matrix(cross(u, d)))
                gap, rate = quat["gap_m"][i]-quat["gap_m"][j], quat["vn_mps"][i]-quat["vn_mps"][j]
                near(gap, dot(n, rotate_matrix(d)), "FOOT_GAP_DIFFERENCE", (tick, i, j))
                near(rate, normal_term+angular_term, "FOOT_GAP_RATE_DIFFERENCE", (tick, i, j))
                pairs.append(dict(feet=[i, j], gap_difference_m=gap, difference_rate_mps=rate,
                                  normal_term_mps=normal_term, angular_term_mps=angular_term))
        ext = extrema(quat["gap_m"])
        require(ext["min_feet"] == [0] and ext["max_feet"] == [3], "SAME_LEFT_EXTREMA", tick)
        gain, rate = gains[3]-gains[0], quat["vn_mps"][3]-quat["vn_mps"][0]
        if tick != 15:
            prior = next(cell for cell in physics["analysis_ticks"] if cell["tick"] == tick)
            require(prior["left_state_p_v_q_w"] == packed and prior["id"] == adopt["identity"]
                    and prior["prior_id"] == adopt["old_id"] and prior["original_u"] == adopt["u"]
                    and prior["prior_u"] == adopt["old"], "PLANNING_SAME_LEFT_IDENTITIES", tick)
            same_vector(rn, prior["deck_up_in_body_frd"], "PLANNING_NORMAL", tick)
            same_vector(gains, prior["derivative_m_per_rad"], "PLANNING_GAINS", tick)
            near(gain, prior["range_gain_m_per_rad"], "PLANNING_RANGE_GAIN", tick)
            near(rate, prior["range_rate_mps"], "PLANNING_RANGE_RATE", tick)
            near(ext["spread_m"], prior["range_m"], "PLANNING_RANGE", tick)

        pulse = BIAS if tick == TICK else 0.
        same_left_b = feet(rotate_quaternion, (u[0]+pulse, *u[1:]))
        rate_delta = sub(same_left_b["vn_mps"], quat["vn_mps"])
        same_vector(rate_delta, scale(pulse, gains), "AFFINE_FOOT_RATE", tick)
        linear_a = add(quat["gap_m"], scale(replay.TICK, quat["vn_mps"]))
        linear_b = add(quat["gap_m"], scale(replay.TICK, same_left_b["vn_mps"]))
        results.append(dict(kind="local_geometry", tick=tick, line_left=line-1, line_adopt=line,
                            epoch=replay.EPOCH, time_abs_s=t_abs, model_time_s=t,
                            A_left_p_v_q_w=packed, A_new_omega_body_frd_rad_s=u,
                            normal_ned=n, normal_dot_ned_rad_s=n_dot, normal_frd=rn,
                            foot_arms_frd_m=arms, snapshot_matrix=matrix, snapshot_quaternion=quat,
                            before_command=before, pairwise=pairs, extrema=ext, A_range_rate_mps=rate,
                            h_m_per_rad=gains, range_gain_m_per_rad=gain,
                            pulse_roll_rad_s=pulse, same_left_B=same_left_b,
                            pulse_foot_rate_delta_mps=rate_delta,
                            linear_50ms_A=dict(foot_gap_m=linear_a, **extrema(linear_a)),
                            linear_50ms_B=dict(foot_gap_m=linear_b, **extrema(linear_b))))
    first, sign, target = results
    low = first["h_m_per_rad"][0]
    near(low, .11653843903440689, "LOW_FOOT_GAIN")
    near(first["h_m_per_rad"][2], -.14736179233553695, "HIGH_FOOT_GAIN")
    near(first["range_gain_m_per_rad"], -.26390023136994384, "TICK12_RANGE_GAIN")
    near(first["A_range_rate_mps"], .012332299650424955, "TICK12_RANGE_RATE")
    near(sign["range_gain_m_per_rad"], -.26386445135528297, "TICK14_RANGE_SIGN")
    g0, vn0 = (rows[166]["metrics"][key][0] for key in ("gap_m", "vn_mps"))
    require((g0, vn0) == (.0005494364932616454, -.011886417943131415), "TICK15_CALIBRATION")
    closure = -.005*abs(vn0)
    bias = (closure-g0)/(.050*low)
    near(bias, BIAS, "UNIQUE_TANGENT_BIAS", tolerance=BIAS_TOL)
    effects = scale(.050*BIAS, first["h_m_per_rad"])
    spread_effect = first["linear_50ms_B"]["spread_m"]-first["linear_50ms_A"]["spread_m"]
    near(spread_effect, effects[3]-effects[0], "LINEARIZED_SPREAD_AND_EXTREMA")
    near(g0+effects[0], closure, "TARGET_TANGENT_NOT_EVENT")
    results.append(dict(kind="preregistered_tangent", historical_target_tick=target["tick"],
                        g0_m=g0, vn0_mps=vn0, tangent_target_m=closure, bias_recomputed_rad_s=bias,
                        bias_registered_rad_s=BIAS, pulse_foot_delta_m=effects, pulse_spread_delta_m=spread_effect,
                        observed_pair1_foot0_delta_m=old_bias["line_167_B_minus_A_foot0_m"],
                        estimated_pair1_foot0_delta_m=.050*low*old_bias["applied_B_minus_A"][1],
                        geometry_abs_tolerance=KIN_TOL, bias_abs_tolerance_rad_s=BIAS_TOL,
                        reverse_extrapolation_error_bound=None, support_gap_spread_necessary_m=.004,
                        reachability="UNKNOWN", realtime="NOT_EVALUATED"))
    return results


def project_command(executable, previous, request):
    output = subprocess.check_output([str(executable), *map(repr, (*previous, *request))],
                                     timeout=2, text=True).split()
    return None if output == ["REJECTED"] else tuple(map(float, output))


def command_vector(value, where):
    require(isinstance(value, (list, tuple)) and len(value) == 4 and all(map(replay.finite, value)),
            "NONFINITE_COMMAND", where)
    return tuple(value)


def project_schedule(schedule, previous, permit, project):
    """Produce the conditional airborne command schedule from frozen command inputs."""
    validate_permit(permit)
    require(previous.keys() == PREVIOUS_FIELDS, "FORBIDDEN_COMMAND_INPUT", "initial predecessor")
    require((previous["identity"], previous["epoch"], previous["sequence"], previous["adopted_abs_s"])
            == ("TERMINAL_U0:19", replay.EPOCH, 19, 1000.95) and len(schedule) == 16,
            "FIXED_INITIAL_PREDECESSOR")
    initial = command_vector(previous["u"], "initial predecessor")
    rows = []
    for arm in ("A", "B"):
        prior_id, prior = previous["identity"], initial
        for tick, fixed in enumerate(schedule):
            require(fixed.keys() == REQUEST_FIELDS, "FORBIDDEN_COMMAND_INPUT", tick)
            now = replay.TC + replay.TICK*tick
            metadata = dict(epoch=replay.EPOCH, sequence=20+tick, time_abs_s=now,
                            identity=f"SEALED_FIXED:{20+tick}", old_id=prior_id)
            require(all(type(fixed[k]) is type(v) and fixed[k] == v for k, v in metadata.items()),
                    "FIXED_ADOPTION_IDENTITY", (arm, tick))
            base = command_vector(fixed["u"], tick)
            pulse = permit["roll_rate_bias_rad_s"] if arm == "B" and tick == permit["first_tick"] else 0.
            request = (base[0], base[1]+pulse, *base[2:])
            independent = replay.adjudicate(prior, request)
            actual = project(prior, request)
            require(actual == independent["projected"], "PROJECTOR_INDEPENDENT_MISMATCH", (arm, tick))
            require(actual == request, "COMMAND_OUTSIDE_FROZEN_LIMITS", (arm, tick))
            channels = independent["final_channels"]
            require(all(not c["reasons"] for c in channels), "FROZEN_BOX_OR_SLEW", (arm, tick))
            a = rows[tick]["projected"] if arm == "B" else actual
            rows.append(dict(kind="projected_fixed_adoption", arm=arm, tick=tick, **metadata,
                             model_time_s=now-replay.ORIGIN, hold_s=replay.TICK, prior=prior, base=base,
                             request=request, projected=actual, input_source="SEALED_FIXED",
                             projection_minus_request=sub(actual, request), projected_minus_A=sub(actual, a),
                             adopted_minus_prior=sub(actual, prior),
                             box_lower=tuple(c["box_margin_lower_upper"][0] for c in channels),
                             box_upper=tuple(c["box_margin_lower_upper"][1] for c in channels),
                             slew_lower=tuple(c["slew_margin_lower_upper"][0] for c in channels),
                             slew_upper=tuple(c["slew_margin_lower_upper"][1] for c in channels)))
            prior_id, prior = metadata["identity"], actual
    return rows


def audit_schedule(rows, frozen, trace):
    require(len(rows) == 32, "PROJECTED_ROW_COUNT")
    actual_a = adopted_rows(trace)[:16]
    for arm, offset in (("A", 0), ("B", 16)):
        prior_id, prior = frozen["previous"]["identity"], tuple(frozen["previous"]["u"])
        for tick, fixed in enumerate(frozen["schedule"]):
            row = rows[offset+tick]
            require((row["arm"], row["tick"], row["epoch"], row["sequence"], row["time_abs_s"], row["identity"])
                    == (arm, tick, fixed["epoch"], fixed["sequence"], fixed["time_abs_s"], fixed["identity"]),
                    "AUDIT_ADOPTION_IDENTITY", (arm, tick))
            require((row["old_id"], row["prior"]) == (prior_id, prior), "WRONG_ARM_PREDECESSOR", (arm, tick))
            a = tuple(actual_a[tick][1]["u"])
            require(tuple(fixed["u"]) == a and actual_a[tick][1]["identity"] == row["identity"],
                    "HISTORICAL_BASELINE_ADOPTION", tick)
            command = row["projected"]
            require(all(command[i] == a[i] for i in (0, 2, 3)), "COMMAND_COMPONENT_CHANGE", (arm, tick))
            expected_roll = a[1]+(BIAS if arm == "B" and tick == TICK else 0.)
            require(command[1] == expected_roll, "ROLL_CHANGE_OUTSIDE_DECLARATION", (arm, tick))
            prior_id, prior = row["identity"], command
    a, b, recovery = rows[12], rows[28], rows[29]
    require(a["projected"] == (14.725105471079253, -.038495313517239546,
                              .00019759630430992488, .00038535298271614267) and
            a["old_id"] == "SEALED_FIXED:31" and a["prior"][1] == -.03993591860529935 and
            b["identity"] == "SEALED_FIXED:32" and b["projected"][1] == -.14298763176384655 and
            recovery["prior"] == b["projected"] and recovery["projected"][1] == -.03688873097732798,
            "PULSE_OR_ONE_TICK_RECOVERY")
    near(b["adopted_minus_prior"][1], -.10305171315854719, "PULSE_INCREMENT")
    near(recovery["adopted_minus_prior"][1], .10609890078651855, "RECOVERY_INCREMENT")


def pin_records(root, t3, adapter):
    records = []
    scopes = {"ROOT": root, "T3": t3, "ADAPTER": adapter.parent}
    seen = set()
    for line in (HERE / "pins.sha256").read_text().splitlines():
        expected, name = line.split("  ", 1)
        scope, relative = name.split("/", 1)
        require(name not in seen and not Path(relative).is_absolute() and
                not set(Path(relative).parts) & {"..", ".git", ".codex", ".aws", "stream_predictions.csv"},
                "INVALID_OR_DUPLICATE_PIN", name)
        seen.add(name)
        path = scopes[scope] / relative
        data = file_bytes(path, expected)
        records.append(dict(path=str(path), sha256=sha(data), bytes=len(data)))
    return dict(kind="direct_pins", count=len(records), inputs=records)


def regression_records(scratch, traces, commands):
    reports = scratch / "sealed-regressions"
    legacy = file_bytes(REGRESSION / "evidence.json")
    old_pair = file_bytes(PAIR1 / "evidence.jsonl")
    records = []
    for name, original, tests, pins in (
            ("regression", legacy, 15, 41), ("pair", old_pair, 9, 31)):
        extension = "json" if name == "regression" else "jsonl"
        require(all(file_bytes(reports / f"{name}-{i}.{extension}") == original for i in (1, 2)),
                "REGRESSION_BYTE_READBACK", name)
        records.append(dict(kind="sealed_regression", name=name, archive_sha256=sha(original),
                            repeats=2, pins_checked=pins, tests_passed=tests))
    for tick, line, expected_query, cell in zip((12, 14), (134, 156),
            (17.69914614057072, 17.74826774967593), json.loads(legacy)["cells"]):
        actual, previous = traces["A"][line-1], cell["historical"]
        keys = cell["provenance"]["historical_fields"]
        require(cell["historical_decision_abs_s"] == actual["time_abs_s"] and
                previous["A"]["fixed_identity"] == actual["identity"] and
                list(commands[tick]["projected"]) == actual["u"] and
                previous["A"]["component_delta_fixed_minus_historical"] == [0., 0., 0., 0.] and
                previous["B"] == dict(callback_invoked=False, reason="HISTORICAL_NO_FORECAST",
                                      request=None, status="ABSTAIN") and
                actual["forecast_available_abs_s"] is None and
                keys["forecast_available_abs_s"] == dict(presence="EXPLICIT_NULL", value=None) and
                all(k not in actual and keys[k] == dict(presence="MISSING_KEY")
                    for k in ("forecast_issued_abs_s", "forecast_payload")) and
                cell["synthetic_material"]["B"]["projected"][0] == expected_query,
                "SINGLE_CYCLE_HISTORICAL_REPLAY", tick)
        records.append(dict(kind="single_cycle_historical_readback", tick=tick, line=line,
                            identity=actual["identity"], historical_A_delta=[0., 0., 0., 0.],
                            forecast_available_abs_s=None, forecast_issued_presence="MISSING_KEY",
                            forecast_payload_presence="MISSING_KEY", historical_B=previous["B"],
                            query_fixture_thrust_n=expected_query, query_fixture_only=True))
    return records


def prepare(root, t3, git_dir, adapter, projector, scratch):
    records, plan, protocol, frozen, config, traces = source_bindings(root, t3, git_dir, adapter)
    records.append(pin_records(root, t3, adapter))
    require(set(protocol["contract"]["required_fields"]) == PERMIT_FIELDS.keys() | TEXT_FIELDS,
            "PROTOCOL_REQUIRED_FIELDS")
    permit = read_permit(HERE)
    records.append(dict(kind="preregistration", sha256=sha(file_bytes(HERE / "pair-permit.json")),
                        permit_fields=PERMIT_FIELDS, arm_clock="1001.000+0.050i", deadline_abs_s=replay.DEADLINE,
                        conditional_on_airborne=True))
    fixed_inputs(frozen, config, traces["A"])
    records.append(dict(kind="shared_frozen_inputs", source="preflight.inputs.CENTER_RELATIVE",
                        canonical_sha256=sha(canonical(frozen)), epoch=frozen["epoch"],
                        origin_abs_s=frozen["epoch_origin_s"], start_abs_s=frozen["tc_abs_s"],
                        fixed_end_abs_s=replay.TC+16*replay.TICK, original_deadline_abs_s=replay.DEADLINE,
                        airborne_actual_state=frozen["actual_state"], first_predecessor=frozen["previous"],
                        scene=frozen["scene"], target_offset_deck_m=frozen["target_offset_deck_m"],
                        channels=replay.CHANNELS, units=replay.UNITS,
                        lower=replay.LOWER, upper=replay.UPPER, slew_per_tick=replay.DELTA))
    proxy = read(root / HIST / "review/capture_audit.json")["CENTER_RELATIVE"]
    history = historical(traces, frozen, config, plan, proxy)
    kinematics = geometry(frozen, config, traces["A"], plan, history)
    require(projector.resolve() == (scratch / "project").resolve() and projector.is_file(),
            "PROJECTION_EXECUTABLE_ISOLATION")

    def project(previous, request):
        return project_command(projector, previous, request)

    rows = project_schedule(frozen["schedule"], frozen["previous"], permit, project)
    audit_schedule(rows, frozen, traces["A"])
    regression = regression_records(scratch, traces, rows)
    symbol_bytes = file_bytes(scratch / "project.symbols")
    require(b"TerminalNominalModel::pack_control(" in symbol_bytes and
            not any(s in symbol_bytes.lower() for s in (
                b"episode::", b"terminalcontinuousplant", b"postcapture", b"integrat",
                b"solver", b"terminalnominalmodel::step", b"terminalnominalmodel::evaluate")),
            "PROJECTOR_LINK_ISOLATION")
    isolation = dict(kind="isolated_offline_execution", projector_symbols_sha256=sha(symbol_bytes),
                     projector_scope="pack_control and original window_safety::project",
                     episodes=0, plant_steps=0, contact_integration_steps=0, solver_calls=0,
                     closed_loops=0, launches=0, formal_experiments=0, budget_increment=0,
                     reachability="UNKNOWN", realtime="NOT_EVALUATED")
    return dict(sources=records, plan=plan, plan_path=t3 / BATCH / "planning-evidence" / f"{PLAN_SHA}.json",
                frozen=frozen, config=config, traces=traces, permit=permit, history=history,
                geometry=kinematics, project=staticmethod(project), command_rows=rows,
                regressions=regression, isolation=isolation)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ("root", "t3", "git_dir", "adapter"):
        parser.add_argument(name, type=Path)
    args = parser.parse_args()
    try:
        sources, *_ = source_bindings(args.root, args.t3, args.git_dir, args.adapter)
        pins = pin_records(args.root, args.t3, args.adapter)
    except (OSError, ValueError, sqlite3.Error, tarfile.TarError) as exc:
        sys.exit(str(exc))
    print(f"PASS {len(sources)} source records, {pins['count']} direct archive and build pins")


if __name__ == "__main__":
    main()

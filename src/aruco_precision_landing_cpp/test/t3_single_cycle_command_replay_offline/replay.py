#!/usr/bin/env python3
"""Replay two sealed fixed-command decisions without advancing any model."""
import argparse
from dataclasses import asdict, dataclass, replace
import hashlib
import json
import math
from pathlib import Path
import sys
from typing import Callable

HERE = Path(__file__).resolve().parent
PAIR = "build/contact_dynamic_causal_pair_20261201"
ARM = "CENTER_RELATIVE"
TRACE = f"{PAIR}/{ARM}.jsonl"
MANIFEST = f"{PAIR}/manifest.json"
SUMS = f"{PAIR}/SHA256SUMS"
RECEIPT = f"{PAIR}/{ARM}.receipt.json"
STARTED = f"{PAIR}/pair.started.json"
PREFLIGHT = f"{PAIR}/preflight.json"
WINDOW_PAIR = "build/contact_window_rl_interface_20261201/portable-runtime/pair"
FROZEN = f"{WINDOW_PAIR}/frozen_input.json"
WINDOW_TRACE = f"{WINDOW_PAIR}/{ARM}.jsonl"
CONTROLS = f"build/contact_dynamic_signed_crossing_20261201/{ARM}.candidate.json"
TEST = "src/aruco_precision_landing_cpp/test"
SAFETY = f"{TEST}/contact_window_interface_offline/window_safety.hpp"
RUNNER = f"{TEST}/contact_dynamic_causal_pair_offline/runner.cpp"
PUBLISHER = f"{TEST}/contact_window_interface_offline/window_cli.cpp"
ORIGIN, TC, DEADLINE, EPOCH, TICK = 1000.0, 1001.0, 1002.0, 20260923, 0.05
CELLS = ((1001.600, 32, 134), (1001.700, 34, 156))
CHANNELS = ("collective_thrust", "roll_rate", "pitch_rate", "yaw_rate")
UNITS = ("N", "rad/s", "rad/s", "rad/s")
LOWER, UPPER, DELTA = (0., -1.5, -1.5, -1.5), (30., 1.5, 1.5, 1.5), (3., .15, .15, .15)
PROBE_OFFSET = (3.25, -.02, .03, -.04)
Command = tuple[float, float, float, float]


class ReplayError(Exception):
    def __init__(self, reason, location):
        super().__init__(f"{reason} @ {location}")
        self.location = location


def require(condition, reason, location):
    if not condition:
        raise ReplayError(reason, location)


def digest(data):
    return hashlib.sha256(data).hexdigest()


def render(value):
    return json.dumps(value, sort_keys=True, indent=2, allow_nan=False) + "\n"


def finite(value):
    try:
        return type(value) in (int, float) and math.isfinite(value)
    except OverflowError:
        return False


def vector(values, length, location):
    require(isinstance(values, (list, tuple)) and len(values) == length and all(map(finite, values)),
            "INVALID_VECTOR", location)
    return tuple(values)


def load_archive(root):
    """Check the seal before reading the two target rows or the publisher payload."""
    pins = dict(line.split("  ", 1)[::-1] for line in (HERE / "pins.sha256").read_text().splitlines())
    files = {}

    def checked(path):
        try:
            data = (root / path).read_bytes()
        except OSError as exc:
            raise ReplayError(f"PIN_UNREADABLE ({type(exc).__name__})", path) from exc
        require(digest(data) == pins[path], "PIN_MISMATCH", path)
        files[path] = data

    for path in (MANIFEST, SUMS, RECEIPT, STARTED, PREFLIGHT):
        checked(path)
    manifest, receipt = (json.loads(files[path]) for path in (MANIFEST, RECEIPT))
    sums = dict(line.split("  ", 1)[::-1] for line in files[SUMS].decode().splitlines())
    for path in (RECEIPT, STARTED, PREFLIGHT, TRACE, f"{PAIR}/CONTACT_POINT.jsonl"):
        require(pins[path] == sums.get(path) == manifest["artifacts"][Path(path).name]["sha256"],
                "SEAL_DIGEST_DISAGREEMENT", path)
    require(receipt["arm"] == ARM and receipt["process_rc"] == 0
            and receipt["files"][Path(TRACE).name] == pins[TRACE],
            "ARM_RECEIPT_DISAGREEMENT", RECEIPT)
    for path in (FROZEN, WINDOW_TRACE, CONTROLS):
        require(manifest["frozen_input_sha256"].get(path) == pins[path],
                "FROZEN_SOURCE_DIGEST_DISAGREEMENT", path)
    for path in (RUNNER, SAFETY, PUBLISHER, f"{TEST}/contact_dynamic_causal_pair_offline/experiment.py",
                 f"{TEST}/contact_dynamic_causal_pair_offline/readback.py",
                 f"{TEST}/contact_postcapture_offline/contact_postcapture_evaluator.cpp",
                 "src/aruco_precision_landing_cpp/src/terminal_nominal_model.cpp"):
        require(manifest["source_files"][path]["sha256"] == pins[path],
                "SEALED_CODE_DIGEST_DISAGREEMENT", path)
    for path in pins:
        if path not in files:
            checked(path)
    started, preflight = (json.loads(files[path]) for path in (STARTED, PREFLIGHT))
    require({k: v for k, v in started.items() if k != "started_utc"} == preflight
            and started["started_utc"] <= receipt["started_utc"]
            and started["runner_sha256"] == manifest["artifacts"]["runner"]["sha256"],
            "REGISTRATION_MISMATCH", STARTED)
    frozen = json.loads(files[FROZEN])
    registered = started["inputs"][ARM]
    require((registered["arm"], registered["epoch"], registered["epoch_origin_s"],
             registered["tc_abs_s"], registered["mission_deadline_abs_s"]) ==
            (ARM, EPOCH, ORIGIN, TC, DEADLINE)
            and (frozen["epoch"], frozen["epoch_origin_s"], frozen["precontact_terminal_time_abs_s"],
                 frozen["mission_deadline_abs_s"]) == (EPOCH, ORIGIN, TC, DEADLINE)
            and registered["scene"] == frozen["scene"]
            and registered["target_offset_deck_m"] == frozen["target_offset_deck_m"]
            and registered["scene"]["planning_step_s"] == TICK
            and registered["scene"]["plant_step_s"] == .005
            and registered["scene"]["id"] == "analytic_heave_roll"
            and registered["scene"]["seed"] == 0
            and tuple(registered["control_units"]) == UNITS and len(registered["schedule"]) == 16,
            "FROZEN_INPUT_MISMATCH", f"{STARTED}#/inputs/{ARM}")
    return pins, files, frozen, registered


@dataclass(frozen=True, slots=True)
class Material:
    p_ned_m: tuple[float, ...]
    v_ned_mps: tuple[float, ...]
    normal_ned: tuple[float, ...]


@dataclass(frozen=True, slots=True)
class Publication:
    publisher: str
    identity: str
    epoch: int
    previous_identity: str
    issued_abs_s: float | None
    available_abs_s: float | None
    valid_from_abs_s: float
    valid_to_abs_s: float
    target_abs_s: float
    payload: Material | str


@dataclass(frozen=True, slots=True)
class DecisionInput:
    decision_abs_s: float
    epoch: int
    sequence: int
    left_state: tuple[float, ...]
    previous_identity: str
    previous_adopted_abs_s: float
    previous_command: Command
    test_decision_abs_s: float | None = None
    publication: Publication | None = None


@dataclass(frozen=True, slots=True)
class Cell:
    common: DecisionInput
    fixed_identity: str
    fixed_command: Command
    adopted_identity: str
    adopted_command: Command
    provenance: dict


@dataclass(frozen=True, slots=True)
class Abstain:
    reason: str


Candidate = Callable[[DecisionInput], Command | Abstain]


def location(file, pointer="", line=None):
    result = {"file": file, "pointer": pointer}
    if line is not None:
        result["line"] = line
    return result


def field(row, key):
    if key not in row:
        return {"presence": "MISSING_KEY"}
    value = row[key]
    return {"presence": "EXPLICIT_NULL" if value is None else "PRESENT", "value": value}


def read_cell(lines, registered, sealed, spec):
    """Read only the selected ADOPT, its predecessor and their connecting STEPs."""
    now, sequence, number = spec
    prior_number = number - 11

    def read(n):
        try:
            row = json.loads(lines[n - 1])
        except (IndexError, ValueError) as exc:
            raise ReplayError("UNREADABLE_ROW", f"{TRACE}:{n}") from exc
        require(isinstance(row, dict), "ROW_IS_NOT_OBJECT", f"{TRACE}:{n}")
        return row

    def fixed(s):
        index = s - 20
        row = registered["schedule"][index]
        loc = f"{STARTED}#/inputs/{ARM}/schedule/{index}"
        require(row == {"epoch": EPOCH, "sequence": s, "time_abs_s": TC + index * TICK,
                        "identity": f"SEALED_FIXED:{s}", "old_id": f"SEALED_FIXED:{s-1}",
                        "u": sealed["controls"][index]},
                "REGISTERED_FIXED_IDENTITY_OR_VECTOR_MISMATCH", loc)
        vector(row["u"], 4, loc + "/u")
        return row

    def adoption(n, expected):
        row = read(n)
        loc = f"{TRACE}:{n}"
        require(tuple(row.get(k) for k in ("kind", "source", "source_epoch", "created_abs_s")) ==
                ("ADOPT", "SEALED_FIXED", EPOCH, expected["time_abs_s"])
                and all(row.get(k) == expected[k] for k in
                        ("time_abs_s", "epoch", "sequence", "identity", "old_id")),
                "ADOPT_IDENTITY_MISMATCH", loc)
        require(field(row, "forecast_available_abs_s")["presence"] == "EXPLICIT_NULL",
                "FIXED_ADOPT_FORECAST_SEMANTICS_MISMATCH", loc)
        return row

    request, prior_fixed = fixed(sequence), fixed(sequence - 1)
    prior = adoption(prior_number, prior_fixed)
    row = adoption(number, request)
    loc = f"{TRACE}:{number}"
    require(row["time_abs_s"] == now, "WRONG_DECISION_CLOCK", loc)
    previous = vector(prior["u"], 4, f"{TRACE}:{prior_number}/u")
    adopted = vector(row["u"], 4, loc + "/u")
    require(previous == tuple(prior_fixed["u"]) and row["old"] == prior["u"]
            and row["old_id"] == prior["identity"],
            "PREDECESSOR_COMMAND_MISMATCH", loc)
    state = prior["state"]
    for n in range(prior_number + 1, number):
        step = read(n)
        k = n - prior_number - 1
        hold = prior["time_abs_s"]
        end = now if k == 9 else hold + (k + 1) * .005
        require(step.get("kind") == "STEP" and step["identity"] == prior["identity"]
                and step["u"] == prior["u"] and step["old"] == prior["old"]
                and step["start_abs_s"] == (hold if k == 0 else hold + k * .005)
                and step["end_abs_s"] == end and step["dt_s"] == .005
                and step["before"] == state and step["failure"] == ""
                and step["event"] is None and step["next_or_trial"]["contacted"] is False,
                "LEFT_STATE_CHAIN_MISMATCH", f"{TRACE}:{n}")
        state = step["next_or_trial"]
    require(row["before"] == state and state["contacted"] is False,
            "LEFT_STATE_MISMATCH", loc + "/before")
    packed = vector(state["packed"], 13, loc + "/before/packed")
    require(packed[10:] == previous[1:] and abs(math.sqrt(sum(q*q for q in packed[6:10])) - 1.) <= 1e-8
            and row["state"] == {"contacted": False, "packed": list(packed[:10] + adopted[1:])},
            "FIXED_IDEAL_RATE_OR_STATE_MISMATCH", loc)
    common = DecisionInput(now, EPOCH, sequence, packed, prior["identity"], prior["time_abs_s"], previous)
    schedule_ptr = f"/inputs/{ARM}/schedule/{sequence-20}"
    return Cell(common, request["identity"], tuple(request["u"]), row["identity"], adopted, {
        "registered_fixed_input": {**location(STARTED, schedule_ptr), "value": request,
                                   "preflight": location(PREFLIGHT, schedule_ptr),
                                   "sealed_command": location(CONTROLS, f"/controls/{sequence-20}")},
        "upstream_init": location(FROZEN),
        "left_state": {**location(TRACE, "/before", number), "value": state,
                       "accepted_endpoint": location(TRACE, "/next_or_trial", number-1),
                       "connecting_step_lines": [prior_number+1, number-1],
                       "runner_source": location(RUNNER, line=216),
                       "runner_visibility": "INTERNAL_CAUSAL_STATE_BEFORE_ADOPTION",
                       "online_estimator_visibility": "NO_AVAILABILITY_EVIDENCE"},
        "predecessor": {**location(TRACE, "", prior_number),
                        "pointers": ["/epoch", "/sequence", "/identity", "/time_abs_s", "/u"],
                        "epoch": prior["epoch"], "sequence": prior["sequence"],
                        "identity": prior["identity"], "adopted_abs_s": prior["time_abs_s"], "u": previous,
                        "current_old": location(TRACE, "/old", number)},
        "adopted": {**location(TRACE, "", number),
                    "values": {k: row[k] for k in ("epoch", "sequence", "identity", "old_id",
                                                   "source", "source_epoch", "created_abs_s",
                                                   "time_abs_s", "u")}},
        "historical_fields": {
            "forecast_available_abs_s": field(row, "forecast_available_abs_s"),
            "forecast_issued_abs_s": field(row, "forecast_issued_abs_s"),
            "forecast_payload": field(row, "forecast_payload"),
            "left_state_available_abs_s": field(row, "left_state_available_abs_s"),
            "frozen_scene": {**location(FROZEN, "/scene"), "presence": "PRESENT",
                             "availability": "NO_HISTORICAL_FORECAST_AVAILABILITY_EVIDENCE"},
            "frozen_plan_future_value_example": {
                **location(STARTED, f"/inputs/{ARM}/schedule/{sequence-19}/u"),
                "presence": "PRESENT", "value": registered["schedule"][sequence-19]["u"],
                "availability": "NO_HISTORICAL_FORECAST_AVAILABILITY_EVIDENCE"},
        },
    })


def verified_material(lines, frozen, pins):
    """Read the publisher's logged one-node material projection with its reported clock."""
    init, query_request, report = (json.loads(lines[n - 1]) for n in (1, 3, 4))
    forecast = frozen["forecast"]
    now = frozen["decision_time_abs_s"]
    require(init["request"] == frozen and query_request["request"] == {"action": "query"}
            and report["status"] == "QUERY" and report["episode_id"] == frozen["episode_id"]
            and report["decision_time_abs_s"] == now == 1000.
            and report["forecast_issued_at"] == forecast["issued_at"] == now
            and report["forecast_available_at"] == forecast["available_at"] == now
            and forecast["valid_from"] == now
            and report["forecast_valid_to"] == forecast["valid_to"] == now + 1.
            and report["forecast_sequence"] == forecast["sequence"] == 1
            and report["forecast_source"] == forecast["source"] == "KNOWN_MOTION_SYNTHETIC"
            and report["uncertainty"] == forecast["uncertainty"] == "UNCALIBRATED_KNOWN_ANALYTIC",
            "SYNTHETIC_PUBLISHER_EVIDENCE_MISMATCH", f"{WINDOW_TRACE}:4")
    material = Material(*(vector(report["material"][k], 3, f"{WINDOW_TRACE}:4/material/{k}")
                          for k in ("p_ned_m", "v_ned_mps", "normal_ned")))
    publication = Publication(report["forecast_source"], f"{report['episode_id']}:forecast:1",
                              frozen["epoch"], "", forecast["issued_at"], forecast["available_at"],
                              forecast["valid_from"], forecast["valid_to"], now, material)
    return publication, {
        "payload": {**location(WINDOW_TRACE, "/material", 4), "sha256": pins[WINDOW_TRACE]},
        "payload_identity_basis": [location(WINDOW_TRACE, "/episode_id", 4),
                                   location(WINDOW_TRACE, "/forecast_sequence", 4)],
        "publication_metadata": {**location(FROZEN, "/forecast"), "sha256": pins[FROZEN],
                                 "value": forecast},
        "publisher_source": {**location(PUBLISHER), "sha256": pins[PUBLISHER],
                             "entry_lines": {"qualified": 98, "query_material": 253, "input": 458}},
        "test_settings": {"decision_abs_s": now, "clock": "ORIGINAL_SYNTHETIC_QUERY_CLOCK",
                          "predecessor_binding": "INJECTED_FROM_EACH_REPLAY_CELL",
                          "payload_scope": "ONE_LOGGED_MATERIAL_NODE_AT_TEST_CLOCK",
                          "full_packet_and_future_physical_nodes": "MISSING_FROM_REPLAY_SOURCE"},
        "material_layout": {"p_ned_m": "material point in local NED (m)",
                            "v_ned_mps": "material point velocity in local NED (m/s)",
                            "normal_ned": "deck-up unit normal expressed in local NED"},
    }


def publication_gate(common, test_now, message):
    if test_now is None:
        return "HISTORICAL_NO_FORECAST" if message is None else "TEST_INJECTION_IN_HISTORICAL_MODE"
    if message is None:
        return "MISSING_PUBLICATION"
    if not finite(test_now):
        return "INVALID_TEST_DECISION_CLOCK"
    if (type(message) is not Publication or type(message.epoch) is not int
            or any(type(label) is not str or not label for label in
                   (message.identity, message.publisher, message.previous_identity))):
        return "INVALID_PUBLICATION_IDENTITY"
    if message.epoch != common.epoch:
        return "WRONG_PUBLICATION_EPOCH"
    if message.previous_identity != common.previous_identity:
        return "WRONG_PUBLICATION_PREDECESSOR"
    if not finite(message.issued_abs_s):
        return "MISSING_OR_INVALID_ISSUE_CLOCK"
    if message.issued_abs_s > test_now:
        return "NOT_YET_ISSUED"
    if not finite(message.available_abs_s):
        return "MISSING_OR_INVALID_AVAILABILITY_CLOCK"
    if message.available_abs_s < message.issued_abs_s:
        return "AVAILABLE_BEFORE_ISSUE"
    if message.available_abs_s > test_now:
        return "LATE_PUBLICATION"
    times = (test_now, message.valid_from_abs_s, message.valid_to_abs_s, message.target_abs_s)
    if not all(map(finite, times)):
        return "INVALID_PUBLICATION_DOMAIN"
    now, start, end, target = times
    if not start <= now <= end:
        return "DECISION_OUTSIDE_VALID_DOMAIN"
    # A future target is visible if its containing packet has already arrived.
    if not max(now, start) <= target <= end:
        return "TARGET_OUTSIDE_VALID_DOMAIN"
    payload = message.payload
    if message.publisher == "KNOWN_MOTION_SYNTHETIC":
        if target != now:
            return "MATERIAL_NODE_OUTSIDE_SOURCE_CLOCK"
        if not (message.issued_abs_s == message.available_abs_s == start == now == ORIGIN and end == TC):
            return "SYNTHETIC_SOURCE_DOMAIN_MISMATCH"
        return None
    if (message.publisher == "OFFLINE_TEST_MARKER" and type(payload) is str
            and payload == "NO_PHYSICAL_MEANING"):
        return None
    return "UNSUPPORTED_PUBLICATION_PAYLOAD"


def verify_test_material(root, common, message):
    """Bind the test wrapper to the pinned QUERY and return its canonical values."""
    try:
        pins, files, frozen, _ = load_archive(root)
        source, _ = verified_material(files[WINDOW_TRACE].decode().splitlines(), frozen, pins)
    except (ReplayError, KeyError, ValueError, IndexError, TypeError):
        return None, "SYNTHETIC_SOURCE_UNAVAILABLE"
    # The predecessor labels the test injection. All other values come from the QUERY.
    verified = replace(source, previous_identity=common.previous_identity)
    if replace(message, payload=verified.payload) != verified:
        return None, "SYNTHETIC_SOURCE_METADATA_MISMATCH"
    payload = message.payload
    if (type(payload) is not Material
            or not all(type(v) is tuple and len(v) == 3 and all(map(finite, v))
                       for v in (payload.p_ned_m, payload.v_ned_mps, payload.normal_ned))
            or render(asdict(payload)) != render(asdict(verified.payload))):
        return None, "SYNTHETIC_SOURCE_PAYLOAD_MISMATCH"
    return verified, None


def channel_checks(command, previous):
    results = []
    for name, unit, value, old, low, high, delta in zip(
            CHANNELS, UNITS, command, previous, LOWER, UPPER, DELTA):
        box = slew = None
        if not finite(value):
            reasons = ["NONFINITE_REQUEST"]
        else:
            change = value - old
            box, slew = (value-low, high-value), (delta+change, delta-change)
            reasons = [reason for failed, reason in zip(
                (value < low, value > high, change < -delta, change > delta),
                ("BOX_LOWER", "BOX_UPPER", "SLEW_LOWER", "SLEW_UPPER")) if failed]
        results.append({"channel": name, "unit": unit, "box_margin_lower_upper": box,
                        "slew_margin_lower_upper": slew, "reasons": reasons})
    return results


def adjudicate(previous, request):
    """Apply the frozen C++ projector and retain pre- and post-projection margins."""
    result = {"request": request, "projected": None, "raw_channels": None, "final_channels": None}
    if not isinstance(request, tuple) or len(request) != 4 or any(
            type(value) not in (int, float) for value in request):
        return dict(result, request=None, status="REJECTED", reason="INVALID_REQUEST_SHAPE_OR_TYPE")
    if len(previous) != 4 or any(not finite(value) or not low <= value <= high
                                 for value, low, high in zip(previous, LOWER, UPPER)):
        return dict(result, status="REJECTED", reason="INVALID_PREVIOUS_COMMAND")
    checks = channel_checks(request, previous)
    result["raw_channels"] = checks
    if not all(map(finite, request)):
        result["request"] = tuple(value if finite(value) else str(value) for value in request)
        return dict(result, status="REJECTED", reason="NONFINITE_REQUEST")
    projected, inward_rounding = [], []
    for name, old, value, low, high, delta in zip(CHANNELS, previous, request, LOWER, UPPER, DELTA):
        reachable_low, reachable_high = max(low, old-delta), min(high, old+delta)
        if value < reachable_low:
            final = reachable_low
        elif value > reachable_high:
            final = reachable_high
        else:
            final = value
        if abs(final-old) > delta:
            final = math.nextafter(final, old)
            inward_rounding.append(name)
        projected.append(final)
    final_checks = channel_checks(projected, previous)
    if any(c["reasons"] for c in final_checks):
        return dict(result, status="REJECTED", reason="PROJECTION_RECHECK_FAILED",
                    attempted_projection=tuple(projected), attempted_channels=final_checks)
    result.update(projected=tuple(projected), final_channels=final_checks, inward_rounding=inward_rounding)
    if tuple(projected) == request:
        return dict(result, status="UNCHANGED", reason="WITHIN_BOX_AND_SLEW")
    return dict(result, status="PROJECTED", reason="BOX_SLEW_PROJECTION")


def request_command(common, provider: Candidate):
    requested = provider(common)
    if isinstance(requested, Abstain):
        return {"status": "ABSTAIN", "reason": requested.reason, "request": None}
    return adjudicate(common.previous_command, requested)


def run_cycle(cell, candidate: Candidate, *, test_now=None, message=None, root=None):
    """Compare A with its historical ADOPT and invoke B using the same frozen inputs."""
    gate = publication_gate(cell.common, test_now, message)
    publication = None
    if gate is None:
        if message.publisher == "KNOWN_MOTION_SYNTHETIC":
            archive_root = HERE.parents[3] if root is None else root
            publication, gate = verify_test_material(archive_root, cell.common, message)
        else:
            publication = message
    common = replace(cell.common, test_decision_abs_s=test_now, publication=publication)
    shared = asdict(common)
    a = request_command(common, lambda _: cell.fixed_command)
    difference = tuple(a_value - logged for a_value, logged in zip(a["request"], cell.adopted_command))
    a_match = (a["status"] == "UNCHANGED" and cell.fixed_identity == cell.adopted_identity
               and all(value == 0. for value in difference))
    if not a_match:
        b = {"status": "ABSTAIN", "reason": "BASELINE_RECONCILIATION_FAILED", "request": None}
        invoked = False
    elif gate is not None:
        b = {"status": "ABSTAIN", "reason": gate, "request": None}
        invoked = False
    else:
        b = request_command(common, candidate)
        invoked = True
    return {
        "shared_inputs": shared, "shared_inputs_sha256": digest(render(shared).encode()),
        "A": {"fixed_identity": cell.fixed_identity, "historical_adopt_identity": cell.adopted_identity,
              "component_delta_fixed_minus_historical": difference, "exact_numeric_match": a_match,
              "comparison": "STRICT_BINARY64_EQUALITY_NO_EPSILON", "constraints": a},
        "B": {"callback_invoked": invoked, **b},
    }


def probe_candidate(inputs):
    """Use a distinctive test-only offset with no solver or contact-derived inputs."""
    return tuple(old + offset for old, offset in zip(inputs.previous_command, PROBE_OFFSET))


def timing_marker(common):
    return Publication("OFFLINE_TEST_MARKER", "future-target-marker", common.epoch,
                       common.previous_identity, 999.75, 1000., 1000., 1001., 1001.,
                       "NO_PHYSICAL_MEANING")


def evidence(root):
    pins, files, frozen, registered = load_archive(root)
    lines = files[TRACE].decode().splitlines()
    sealed = json.loads(files[CONTROLS])
    require(sealed["arm"] == ARM and sealed["status"] == "SEALED" and len(sealed["controls"]) == 16,
            "SEALED_CONTROL_SEQUENCE_MISMATCH", CONTROLS)
    result = {
        "schema_version": 1, "pins_sha256": pins, "status": "REPRODUCED",
        "epoch": EPOCH, "epoch_origin_s": ORIGIN, "scene": frozen["scene"]["id"], "seed": 0,
        "clock_layout": {"units": "s", "historical": "absolute replay clock",
                         "adopt_time": "fixed command actually accepted on this grid",
                         "created_time": "command created by runner on the adoption grid",
                         "left_state_time": "accepted STEP endpoint before current ADOPT",
                         "test_publication": "independent synthetic query or timing-marker clock"},
        "limits": {"channels": CHANNELS, "units": UNITS, "frame": ["scalar"] + ["body_frd"] * 3,
                   "box_lower": LOWER, "box_upper": UPPER, "slew_per_adoption": DELTA,
                   "adoption_interval_s": TICK, "increment_source": location(SAFETY, line=29),
                   "projector_source": location(SAFETY, line=23),
                   "fixed_adoption_rule_source": location(RUNNER, line=53)},
        "left_state_layout": [
            {"slice": [0, 3], "name": "COM position", "units": "m", "frame": "local_ned"},
            {"slice": [3, 6], "name": "COM velocity", "units": "m/s", "frame": "local_ned"},
            {"slice": [6, 10], "name": "Hamilton wxyz", "units": "1", "frame": "body_frd_to_local_ned"},
            {"slice": [10, 13], "name": "body angular velocity", "units": "rad/s", "frame": "body_frd"}],
        "budgets_used": {"solver_calls": 0, "plant_steps": 0, "episodes": 0, "formal_experiments": 0,
                         "candidate_closed_loop_executions": 0, "research_count": "2/8"},
        "test_probe": {"offset_from_previous": PROBE_OFFSET,
                       "purpose": "DISTINGUISH_RAW_REQUEST_FROM_FIXTURE_PROJECTION"},
        "cells": [],
    }
    try:
        material, source = verified_material(files[WINDOW_TRACE].decode().splitlines(), frozen, pins)
        result["synthetic_source"] = {
            **source, "input_binding": "PINNED_QUERY_METADATA_AND_EXACT_MATERIAL_VALUES"}
    except (ReplayError, KeyError, ValueError, IndexError, TypeError) as exc:
        material = None
        result["synthetic_source"] = {"status": "BLOCKED", "reason": str(exc),
                                      "location": location(WINDOW_TRACE, "/material", 4),
                                      "physical_payload_provenance": "UNKNOWN"}
        result["status"] = "INCOMPLETE"
    for spec in CELLS:
        now, _, n = spec
        record = {"historical_decision_abs_s": now, "support_entry_reachability": "UNKNOWN",
                  "candidate_closed_loop_executions": 0}
        result["cells"].append(record)
        try:
            cell = read_cell(lines, registered, sealed, spec)
            historical = run_cycle(cell, probe_candidate)
            record.update(provenance=cell.provenance, historical=historical)
            require(historical["A"]["exact_numeric_match"], "FIXED_REPLAY_MISMATCH", f"{TRACE}:{n}")
            record["actual_execution"] = {"historical_fixed_identity": cell.adopted_identity,
                                          "historical_adopt": location(TRACE, "/identity", n),
                                          "candidate_identity": None}
            marker = timing_marker(cell.common)
            record["future_target_marker"] = run_cycle(cell, probe_candidate, test_now=1000., message=marker)
            if material is not None:
                message = replace(material, previous_identity=cell.common.previous_identity)
                record["synthetic_material"] = run_cycle(
                    cell, probe_candidate, test_now=1000., message=message, root=root)
                record["synthetic_material_rejections"] = probes = {}
                for label, changed, reason in (
                    ("late", replace(message, available_abs_s=1000.0001), "LATE_PUBLICATION"),
                    ("replaced_position", replace(message, payload=replace(
                        message.payload, p_ned_m=(999., 0., 0.))), "SYNTHETIC_SOURCE_PAYLOAD_MISMATCH"),
                ):
                    outcome = run_cycle(cell, probe_candidate, test_now=1000., message=changed, root=root)
                    probes[label] = {"submitted_publication": asdict(changed), "B": outcome["B"]}
                    require(outcome["B"] == {"callback_invoked": False, "status": "ABSTAIN",
                                             "reason": reason, "request": None},
                            f"TEST_PUBLICATION_REJECTION_MISMATCH ({label})", f"{TRACE}:{n}")
            else:
                record["synthetic_material"] = {"status": "BLOCKED", "reason": "SYNTHETIC_SOURCE_UNAVAILABLE"}
            record["interface"] = {
                "historical": historical["B"]["reason"],
                "synthetic_material": record["synthetic_material"].get("B", {}).get("status", "BLOCKED"),
                "future_target_marker": record["future_target_marker"]["B"]["status"],
            }
            for key in ("future_target_marker", "synthetic_material"):
                if key == "synthetic_material" and material is None:
                    continue
                require(record[key]["B"]["status"] == "PROJECTED",
                        f"TEST_CALLBACK_OR_COMMAND_MISMATCH ({key})", f"{TRACE}:{n}")
            record["status"] = "REPRODUCED" if material is not None else "INCOMPLETE"
        except (ReplayError, KeyError, ValueError, IndexError, TypeError) as exc:
            record.update(status="BLOCKED", reason=str(exc), location=location(TRACE, "", n),
                          raw_adopt=lines[n-1] if len(lines) >= n else None)
            source = getattr(exc, "location", "")
            if source.startswith(f"{TRACE}:"):
                affected = int(source.split(":")[1].split("/")[0])
                if affected != n and affected <= len(lines):
                    record["raw_conflicting_trace_row"] = {
                        "location": location(TRACE, "", affected), "raw": lines[affected-1]}
            result["status"] = "INCOMPLETE"
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, required=True)
    args = parser.parse_args()
    try:
        result = evidence(args.root.resolve())
    except (ReplayError, KeyError, ValueError, IndexError, TypeError) as exc:
        result = {"status": "BLOCKED", "reason": str(exc)}
    sys.stdout.write(render(result))
    return 0 if result["status"] == "REPRODUCED" else 1


if __name__ == "__main__":
    sys.exit(main())

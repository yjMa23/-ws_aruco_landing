"""Bounded archive readback, callback wiring and command boundary tests."""
from dataclasses import FrozenInstanceError, asdict, replace
import hashlib
import json
import math
from pathlib import Path
import unittest
from unittest.mock import patch

import replay

ROOT = Path(__file__).resolve().parents[4]
BOX_LOW = (0., -1.5, -1.5, -1.5)
BOX_HIGH = (30., 1.5, 1.5, 1.5)
SLEW = (3., .15, .15, .15)
TARGETS = ((1001.6, 123, 134, 32), (1001.7, 145, 156, 34))


class ReplayTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pins, cls.files, cls.frozen, cls.registered = replay.load_archive(ROOT)
        cls.lines = cls.files[replay.TRACE].decode().splitlines()
        cls.sealed = json.loads(cls.files[replay.CONTROLS])
        cls.rows = [json.loads(line) for line in cls.lines]
        source_lines = cls.files[replay.WINDOW_TRACE].decode().splitlines()
        cls.material, _ = replay.verified_material(source_lines, cls.frozen, cls.pins)
        cls.cells = [replay.read_cell(cls.lines, cls.registered, cls.sealed, spec)
                     for spec in replay.CELLS]

    def test_independent_history_reconciliation_and_absence(self):
        started = json.loads((ROOT / replay.STARTED).read_text())["inputs"]["CENTER_RELATIVE"]
        frozen_commands = json.loads((ROOT / replay.CONTROLS).read_text())["controls"]
        self.assertEqual(started["scene"]["planning_step_s"], .05)
        for cell, (now, prior_n, target_n, seq) in zip(self.cells, TARGETS):
            with self.subTest(now=now):
                matches = [(n, row) for n, row in enumerate(self.rows, 1)
                           if row["kind"] == "ADOPT" and row["time_abs_s"] == now]
                self.assertEqual([n for n, _ in matches], [target_n])
                adopted = matches[0][1]
                prior = self.rows[prior_n-1]
                final_step = self.rows[target_n-2]
                fixed = started["schedule"][seq-20]
                self.assertEqual(adopted["old_id"], prior["identity"])
                self.assertEqual(prior["sequence"] + 1, seq)
                self.assertEqual(prior["epoch"], adopted["epoch"])
                self.assertEqual(adopted["old"], prior["u"])
                self.assertEqual(adopted["before"], final_step["next_or_trial"])
                self.assertFalse(adopted["before"]["contacted"])
                self.assertEqual(fixed["u"], frozen_commands[seq-20])
                self.assertEqual(fixed["identity"], adopted["identity"])
                self.assertEqual(fixed["u"], adopted["u"])
                outcome = replay.run_cycle(cell, self.fail)
                self.assertEqual(outcome["shared_inputs"]["left_state"], tuple(adopted["before"]["packed"]))
                self.assertEqual(outcome["shared_inputs"]["previous_command"], tuple(prior["u"]))
                self.assertIsNone(outcome["shared_inputs"]["publication"])
                self.assertEqual(outcome["B"], {"status": "ABSTAIN", "reason": "HISTORICAL_NO_FORECAST",
                                                "callback_invoked": False, "request": None})
                self.assertTrue(outcome["A"]["exact_numeric_match"])
                self.assertEqual(outcome["A"]["component_delta_fixed_minus_historical"], (0.,)*4)
                self.assertMargins(outcome["A"]["constraints"]["raw_channels"], adopted["u"], prior["u"])
                self.assertEqual(outcome["A"]["constraints"]["projected"], tuple(adopted["u"]))
                self.assertMargins(outcome["A"]["constraints"]["final_channels"], adopted["u"], prior["u"])
                self.assertIn("forecast_available_abs_s", adopted)
                self.assertIsNone(adopted["forecast_available_abs_s"])
                self.assertNotIn("forecast_payload", adopted)
                self.assertNotIn("forecast_issued_abs_s", adopted)
                fields = cell.provenance["historical_fields"]
                self.assertEqual(fields["forecast_available_abs_s"], {"presence": "EXPLICIT_NULL", "value": None})
                self.assertEqual(fields["forecast_payload"], {"presence": "MISSING_KEY"})
                self.assertTrue(frozen_commands[seq-19])
                self.assertEqual(fields["frozen_plan_future_value_example"]["availability"],
                                 "NO_HISTORICAL_FORECAST_AVAILABILITY_EVIDENCE")

    def test_callback_receives_only_frozen_values_from_separate_clocks(self):
        report = json.loads((ROOT / replay.WINDOW_TRACE).read_text().splitlines()[3])
        for cell, (now, prior_n, n, seq) in zip(self.cells, TARGETS):
            with self.subTest(now=now):
                prior, adopted = self.rows[prior_n-1], self.rows[n-1]
                observed = []
                fixed_test_request = (15., .01, -.02, .03)

                def candidate(value):
                    observed.append(value)
                    return fixed_test_request

                pub = replace(self.material, previous_identity=prior["identity"])
                result = replay.run_cycle(cell, candidate, test_now=1000., message=pub)
                self.assertEqual(len(observed), 1)
                self.assertEqual(asdict(observed[0]), {
                    "decision_abs_s": now, "epoch": 20260923, "sequence": seq,
                    "left_state": tuple(adopted["before"]["packed"]),
                    "previous_identity": prior["identity"], "previous_adopted_abs_s": prior["time_abs_s"],
                    "previous_command": tuple(prior["u"]), "test_decision_abs_s": 1000.,
                    "publication": {"publisher": "KNOWN_MOTION_SYNTHETIC",
                                    "identity": "heave-roll-offset:forecast:1", "epoch": 20260923,
                                    "previous_identity": prior["identity"], "issued_abs_s": 1000.,
                                    "available_abs_s": 1000., "valid_from_abs_s": 1000.,
                                    "valid_to_abs_s": 1001., "target_abs_s": 1000.,
                                    "payload": {key: tuple(report["material"][key]) for key in
                                                ("p_ned_m", "v_ned_mps", "normal_ned")}},
                })
                value = observed[0]
                self.assertIsNot(value.publication, pub)
                self.assertIsNot(value.publication.payload, pub.payload)
                with self.assertRaises(FrozenInstanceError):
                    value.previous_command = (0.,)*4
                with self.assertRaises(FrozenInstanceError):
                    value.publication.payload.p_ned_m = (0.,)*3
                self.assertEqual(asdict(value), result["shared_inputs"])
                self.assertEqual(result["shared_inputs_sha256"],
                                 hashlib.sha256(replay.render(asdict(value)).encode()).hexdigest())
                self.assertEqual(result["B"]["request"], fixed_test_request)
                self.assertEqual(result["B"]["projected"], fixed_test_request)
                self.assertEqual(result["A"], replay.run_cycle(cell, self.fail)["A"])
                abstained = replay.run_cycle(cell, lambda _: replay.Abstain("TEST_CANDIDATE_ABSTAINS"),
                                             test_now=1000., message=pub)
                self.assertEqual(abstained["B"], {"callback_invoked": True, "status": "ABSTAIN",
                                                 "reason": "TEST_CANDIDATE_ABSTAINS", "request": None})
                late = replay.run_cycle(cell, candidate, test_now=1000.,
                                        message=replace(pub, available_abs_s=1000.0001))
                self.assertEqual(len(observed), 1)
                self.assertIsNone(late["shared_inputs"]["publication"])
                self.assertEqual(late["B"]["reason"], "LATE_PUBLICATION")
                self.assertIsNone(late["B"]["request"])

    def test_material_wrapper_cannot_substitute_source_values_or_identity(self):
        for cell in self.cells:
            pub = replace(self.material, previous_identity=cell.common.previous_identity)
            received = []

            def candidate(value):
                received.append(value)
                return (15., 0., 0., 0.)

            cases = [
                (replace(pub, payload=replace(pub.payload, p_ned_m=(999., 0., 0.))),
                 "SYNTHETIC_SOURCE_PAYLOAD_MISMATCH"),
                (replace(pub, payload=replace(pub.payload, v_ned_mps=(0., 0., 0.))),
                 "SYNTHETIC_SOURCE_PAYLOAD_MISMATCH"),
                (replace(pub, payload=replace(pub.payload, normal_ned=(0., 0., -1.))),
                 "SYNTHETIC_SOURCE_PAYLOAD_MISMATCH"),
                (replace(pub, payload=replace(pub.payload, p_ned_m=list(pub.payload.p_ned_m))),
                 "SYNTHETIC_SOURCE_PAYLOAD_MISMATCH"),
                (replace(pub, payload=replace(pub.payload, p_ned_m=(-0.,) + pub.payload.p_ned_m[1:])),
                 "SYNTHETIC_SOURCE_PAYLOAD_MISMATCH"),
                (replace(pub, identity="forged:forecast:1"), "SYNTHETIC_SOURCE_METADATA_MISMATCH"),
                (replace(pub, available_abs_s=1000.0001), "LATE_PUBLICATION"),
            ]
            for message, reason in cases:
                with self.subTest(clock=cell.common.decision_abs_s, message=message):
                    result = replay.run_cycle(cell, candidate, test_now=1000., message=message)
                    self.assertEqual(received, [])
                    self.assertIsNone(result["shared_inputs"]["publication"])
                    self.assertEqual(result["B"], {"callback_invoked": False, "status": "ABSTAIN",
                                                   "reason": reason, "request": None})

    def test_material_pin_is_rechecked_at_the_single_cycle_entry(self):
        read_bytes = Path.read_bytes

        def tamper(path):
            data = read_bytes(path)
            if path == ROOT / replay.WINDOW_TRACE:
                return data + b"\n"
            return data

        for cell in self.cells:
            pub = replace(self.material, previous_identity=cell.common.previous_identity)
            with patch.object(Path, "read_bytes", tamper):
                result = replay.run_cycle(cell, self.fail, test_now=1000., message=pub, root=ROOT)
            self.assertEqual(result["B"], {"callback_invoked": False, "status": "ABSTAIN",
                                           "reason": "SYNTHETIC_SOURCE_UNAVAILABLE", "request": None})
            self.assertIsNone(result["shared_inputs"]["publication"])

    def test_publication_gates_and_future_target(self):
        for cell in self.cells:
            marker = replay.timing_marker(cell.common)
            received = []

            def candidate(value):
                received.append(value)
                return (15., 0., 0., 0.)

            good = replay.run_cycle(cell, candidate, test_now=1000., message=marker)
            self.assertEqual(len(received), 1)
            self.assertEqual(received[0].publication, marker)
            self.assertEqual(received[0].publication.target_abs_s, 1001.)
            self.assertEqual(received[0].publication.available_abs_s, received[0].test_decision_abs_s)
            self.assertEqual(good["B"]["request"], (15., 0., 0., 0.))
            self.assertEqual(good["B"]["projected"], (15., 0., 0., 0.))
            cases = [
                (replace(marker, available_abs_s=1000.0001), "LATE_PUBLICATION"),
                (replace(marker, issued_abs_s=1000.0001), "NOT_YET_ISSUED"),
                (replace(marker, issued_abs_s=None), "MISSING_OR_INVALID_ISSUE_CLOCK"),
                (replace(marker, available_abs_s=None), "MISSING_OR_INVALID_AVAILABILITY_CLOCK"),
                (replace(marker, available_abs_s=999.5), "AVAILABLE_BEFORE_ISSUE"),
                (replace(marker, epoch=20260924), "WRONG_PUBLICATION_EPOCH"),
                (replace(marker, previous_identity="SEALED_FIXED:19"), "WRONG_PUBLICATION_PREDECESSOR"),
                (replace(marker, valid_from_abs_s=1000.5), "DECISION_OUTSIDE_VALID_DOMAIN"),
                (replace(marker, target_abs_s=1001.0001), "TARGET_OUTSIDE_VALID_DOMAIN"),
                (replace(marker, payload="unverified material"), "UNSUPPORTED_PUBLICATION_PAYLOAD"),
                (None, "MISSING_PUBLICATION"),
            ]
            for message, reason in cases:
                with self.subTest(clock=cell.common.decision_abs_s, reason=reason):
                    denied = replay.run_cycle(cell, candidate, test_now=1000., message=message)
                    self.assertEqual(len(received), 1)
                    self.assertIsNone(denied["shared_inputs"]["publication"])
                    self.assertEqual(denied["B"], {"callback_invoked": False, "status": "ABSTAIN",
                                                   "reason": reason, "request": None})
                    self.assertEqual(denied["A"], good["A"])
            self.assertEqual(replay.run_cycle(cell, self.fail, message=marker)["B"]["reason"],
                             "TEST_INJECTION_IN_HISTORICAL_MODE")

    def mutated(self, changes):
        lines = self.lines.copy()
        for n, patch in changes.items():
            lines[n-1] = json.dumps(dict(self.rows[n-1], **patch))
        return lines

    def test_future_first_touch_and_evaluation_do_not_change_either_arm(self):
        for i, (cell, spec) in enumerate(zip(self.cells, replay.CELLS)):
            n = spec[2]
            changes = {n: {"metrics": {"offline_sentinel": 50}},
                       n-1: {"metrics": {"offline_sentinel": 60}},
                       177: {"event": {"time_abs_s": 999., "foot": 3}, "metrics": {"quiet": True}},
                       178: {"u": [999.]*4, "forecast_available_abs_s": 999.},
                       (145 if i == 0 else 167): {"u": [998.]*4, "metrics": None}}
            mutated = replay.read_cell(self.mutated(changes), self.registered, self.sealed, spec)
            self.assertEqual(replay.run_cycle(cell, self.fail), replay.run_cycle(mutated, self.fail))
            seen = []

            def candidate(value):
                seen.append(value)
                return replay.probe_candidate(value)

            kwargs = {"test_now": 1000., "message": replay.timing_marker(cell.common)}
            self.assertEqual(replay.run_cycle(cell, candidate, **kwargs),
                             replay.run_cycle(mutated, candidate, **kwargs))
            self.assertEqual(len(seen), 2)
            self.assertEqual(seen[0], seen[1])

    def test_archive_identity_chain_and_fixed_comparison_fail_closed(self):
        for spec in replay.CELLS:
            n = spec[2]
            for line, patch, reason in [
                (n, {"old_id": "SEALED_FIXED:0"}, "ADOPT_IDENTITY_MISMATCH"),
                (n-11, {"epoch": 1}, "ADOPT_IDENTITY_MISMATCH"),
                (n, {"forecast_available_abs_s": 1000.}, "FIXED_ADOPT_FORECAST_SEMANTICS_MISMATCH"),
                (n-1, {"end_abs_s": 1000.}, "LEFT_STATE_CHAIN_MISMATCH"),
            ]:
                with self.subTest(line=line, reason=reason):
                    with self.assertRaisesRegex(replay.ReplayError, reason + f".*:{line}"):
                        replay.read_cell(self.mutated({line: patch}), self.registered, self.sealed, spec)
            actual = self.rows[n-1]["u"].copy()
            actual[0] += .125
            mismatch = replay.read_cell(self.mutated({n: {"u": actual}}), self.registered, self.sealed, spec)
            result = replay.run_cycle(mismatch, self.fail)
            self.assertEqual(result["A"]["component_delta_fixed_minus_historical"], (-.125, 0., 0., 0.))
            self.assertFalse(result["A"]["exact_numeric_match"])
            self.assertEqual(result["B"]["reason"], "BASELINE_RECONCILIATION_FAILED")

    def test_digest_failure_precedes_archive_extraction(self):
        read_bytes = Path.read_bytes
        reads = []

        def tamper(path):
            reads.append(path)
            if path == ROOT / replay.RECEIPT:
                return b"{}"
            return read_bytes(path)

        with patch.object(Path, "read_bytes", tamper):
            with self.assertRaisesRegex(replay.ReplayError, "PIN_MISMATCH.*CENTER_RELATIVE.receipt.json"):
                replay.load_archive(ROOT)
        self.assertNotIn(ROOT / replay.TRACE, reads)

    def test_local_failure_retains_conflicting_row_without_replacing_cell(self):
        lines = self.mutated({123: {"epoch": 1}})
        files = {**self.files, replay.TRACE: "\n".join(lines).encode()}
        with patch.object(replay, "load_archive", return_value=(self.pins, files, self.frozen, self.registered)):
            result = replay.evidence(ROOT)
        first, second = result["cells"]
        self.assertEqual(result["status"], "INCOMPLETE")
        self.assertEqual(first["status"], "BLOCKED")
        self.assertIn("ADOPT_IDENTITY_MISMATCH", first["reason"])
        self.assertEqual(first["raw_adopt"], self.lines[133])
        self.assertEqual(first["raw_conflicting_trace_row"]["raw"], lines[122])
        self.assertEqual(first["raw_conflicting_trace_row"]["location"]["line"], 123)
        self.assertEqual(second["status"], "REPRODUCED")

    def test_missing_material_retains_history_and_marker_only(self):
        report = self.files[replay.WINDOW_TRACE].decode().splitlines()
        report[3] = json.dumps({"status": "QUERY"})
        files = {**self.files, replay.WINDOW_TRACE: "\n".join(report).encode()}
        with patch.object(replay, "load_archive", return_value=(self.pins, files, self.frozen, self.registered)):
            result = replay.evidence(ROOT)
        self.assertEqual(result["status"], "INCOMPLETE")
        self.assertEqual(result["synthetic_source"]["status"], "BLOCKED")
        self.assertEqual(result["synthetic_source"]["physical_payload_provenance"], "UNKNOWN")
        self.assertEqual(result["synthetic_source"]["location"]["line"], 4)
        for record in result["cells"]:
            self.assertTrue(record["historical"]["A"]["exact_numeric_match"])
            self.assertEqual(record["historical"]["B"]["reason"], "HISTORICAL_NO_FORECAST")
            self.assertEqual(record["synthetic_material"]["reason"], "SYNTHETIC_SOURCE_UNAVAILABLE")
            self.assertEqual(record["future_target_marker"]["B"]["status"], "PROJECTED")

    def test_candidate_requests_never_cross_cells(self):
        first, second = self.cells
        marker = replay.timing_marker(first.common)
        attempted = replay.run_cycle(first, lambda _: (30., 1., 1., 1.), test_now=1000., message=marker)
        self.assertEqual(attempted["B"]["status"], "PROJECTED")
        self.assertNotEqual(attempted["B"]["projected"], second.common.previous_command)
        result = replay.run_cycle(second, self.fail, test_now=1000., message=marker)
        self.assertEqual(result["B"]["reason"], "WRONG_PUBLICATION_PREDECESSOR")
        self.assertEqual(result["shared_inputs"]["previous_command"], tuple(self.rows[144]["u"]))
        second_marker = replay.timing_marker(second.common)
        second_after = replay.run_cycle(second, replay.probe_candidate, test_now=1000., message=second_marker)
        second_alone = replay.run_cycle(
            replay.read_cell(self.lines, self.registered, self.sealed, replay.CELLS[1]),
            replay.probe_candidate, test_now=1000., message=second_marker)
        self.assertEqual(second_after, second_alone)

    def assertMargins(self, channels, values, previous):
        self.assertEqual([c["unit"] for c in channels], ["N", "rad/s", "rad/s", "rad/s"])
        for channel, value, old, low, high, d in zip(channels, values, previous, BOX_LOW, BOX_HIGH, SLEW):
            self.assertEqual(channel["box_margin_lower_upper"], (value-low, high-value))
            self.assertEqual(channel["slew_margin_lower_upper"], (d-(old-value), d-(value-old)))

    def test_box_boundaries_and_box_only_projection_per_channel_and_side(self):
        signed_zero = replay.adjudicate((0., 0., 0., 0.), (-0., 0., 0., 0.))
        self.assertEqual(math.copysign(1., signed_zero["projected"][0]), -1.)
        for i in range(4):
            for direction, bound, reason in [(-1, BOX_LOW[i], "BOX_LOWER"),
                                              (1, BOX_HIGH[i], "BOX_UPPER")]:
                with self.subTest(channel=i, direction=direction):
                    previous = (12., 0., 0., 0.)
                    previous = previous[:i] + (bound,) + previous[i+1:]
                    boundary = replay.adjudicate(previous, previous)
                    self.assertEqual(boundary["status"], "UNCHANGED")
                    self.assertEqual(boundary["projected"], previous)
                    self.assertEqual(boundary["raw_channels"][i]["box_margin_lower_upper"][direction > 0], 0.)
                    excess = 1. if i == 0 else .03125
                    request = previous[:i] + (bound+direction*excess,) + previous[i+1:]
                    verdict = replay.adjudicate(previous, request)
                    self.assertEqual(verdict["status"], "PROJECTED")
                    self.assertEqual(verdict["request"], request)
                    self.assertEqual(verdict["projected"], previous)
                    self.assertEqual(verdict["raw_channels"][i]["reasons"], [reason])
                    self.assertEqual(verdict["final_channels"][i]["reasons"], [])
                    self.assertMargins(verdict["raw_channels"], request, previous)
                    self.assertMargins(verdict["final_channels"], previous, previous)

    def test_slew_boundaries_and_slew_only_projection_per_channel_and_side(self):
        previous = (12., 0., 0., 0.)
        for i, allowed in enumerate(SLEW):
            for direction, reason in [(-1, "SLEW_LOWER"), (1, "SLEW_UPPER")]:
                with self.subTest(channel=i, direction=direction):
                    expected = previous[:i] + (previous[i]+direction*allowed,) + previous[i+1:]
                    boundary = replay.adjudicate(previous, expected)
                    self.assertEqual(boundary["status"], "UNCHANGED")
                    self.assertEqual(boundary["projected"], expected)
                    self.assertEqual(boundary["raw_channels"][i]["slew_margin_lower_upper"][direction > 0], 0.)
                    request = previous[:i] + (previous[i]+direction*2*allowed,) + previous[i+1:]
                    verdict = replay.adjudicate(previous, request)
                    self.assertEqual(verdict["status"], "PROJECTED")
                    self.assertEqual(verdict["request"], request)
                    self.assertEqual(verdict["projected"], expected)
                    self.assertEqual(verdict["raw_channels"][i]["reasons"], [reason])
                    self.assertMargins(verdict["raw_channels"], request, previous)
                    self.assertMargins(verdict["final_channels"], expected, previous)

    def test_callbacks_project_against_each_actual_predecessor_with_binary64_recheck(self):
        expected_thrust = (17.69914614057072, 17.74826774967593)
        for index, (cell, expected) in enumerate(zip(self.cells, expected_thrust)):
            old = cell.common.previous_command
            request = (old[0]+3.25, old[1]-.02, old[2]+.03, old[3]-.04)
            result = replay.run_cycle(cell, replay.probe_candidate, test_now=1000.,
                                      message=replay.timing_marker(cell.common))["B"]
            self.assertEqual(result["request"], request)
            self.assertEqual(result["projected"], (expected,) + request[1:])
            self.assertEqual(result["raw_channels"][0]["reasons"], ["SLEW_UPPER"])
            self.assertEqual(result["final_channels"][0]["reasons"], [])
            self.assertEqual(result["inward_rounding"], [] if index == 0 else ["collective_thrust"])
            self.assertMargins(result["raw_channels"], request, old)
            self.assertMargins(result["final_channels"], result["projected"], old)
            pub = replace(self.material, previous_identity=cell.common.previous_identity)
            received = []

            def candidate(value):
                received.append(value)
                return replay.probe_candidate(value)

            material_result = replay.run_cycle(cell, candidate, test_now=1000., message=pub)
            self.assertEqual(len(received), 1)
            self.assertEqual(received[0].publication, pub)
            self.assertEqual(asdict(received[0]), material_result["shared_inputs"])
            self.assertEqual(material_result["B"], result)
        self.assertGreater((self.cells[1].common.previous_command[0] + 3.)
                           - self.cells[1].common.previous_command[0], 3.)

    def test_nonfinite_callback_requests_whole_command_rejected(self):
        for i in range(4):
            cell = self.cells[i % 2]
            for value, display in [(float("nan"), "nan"), (float("inf"), "inf"), (-float("inf"), "-inf")]:
                with self.subTest(channel=i, value=display):
                    good = cell.common.previous_command
                    bad = good[:i] + (value,) + good[i+1:]
                    result = replay.run_cycle(cell, lambda _: bad, test_now=1000.,
                                              message=replay.timing_marker(cell.common))["B"]
                    self.assertEqual(result["request"], good[:i] + (display,) + good[i+1:])
                    self.assertEqual(result["status"], "REJECTED")
                    self.assertEqual(result["reason"], "NONFINITE_REQUEST")
                    self.assertIsNone(result["projected"])
                    self.assertIsNone(result["final_channels"])
                    self.assertEqual(result["raw_channels"][i]["reasons"], ["NONFINITE_REQUEST"])
                    self.assertIsNone(result["raw_channels"][i]["box_margin_lower_upper"])
                    self.assertIsNone(result["raw_channels"][i]["slew_margin_lower_upper"])


if __name__ == "__main__":
    unittest.main()

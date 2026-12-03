"""Run the preregistration tests against only the compiled command projector."""

import argparse
from copy import deepcopy
from dataclasses import replace
import json
from pathlib import Path
import subprocess
import sys
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import offline
from offline import replay


class PairTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.pins, cls.plan, cls.frozen, cls.config, raw = offline.verify_sources(args.root, args.t3)
        cls.lines = raw.decode().splitlines()
        cls.rows = [json.loads(line) for line in cls.lines]
        cls.permit = offline.read_permit(offline.HERE / "pair-permit.json")
        cls.evidence = {}

    @staticmethod
    def project(previous, requested):
        values = [repr(value) for value in (*previous, *requested)]
        proc = subprocess.run([str(args.project), *values], check=True, capture_output=True,
                              text=True, timeout=2)
        if proc.stdout == "REJECTED\n":
            return None
        result = tuple(map(float, proc.stdout.split()))
        offline.require(len(result) == 4 and all(map(replay.finite, result)),
                        "PROJECTOR_OUTPUT")
        return result

    def test_all_16_commands(self):
        commands = offline.fixed_commands(self.frozen, self.rows, self.config, self.permit, self.project)
        self.assertEqual(len(commands), 16)
        self.assertEqual([c["tick"] for c in commands if any(c["planned_delta"])], [12])
        self.assertEqual([c["historical_adopt_line"] for c in commands], list(range(2, 168, 11)))
        cached = self.frozen["previous"]["u"]
        last_a = last_b = tuple(cached)
        for row in commands:
            for arm, old in ((row["A"], last_a), (row["B"], last_b)):
                self.assertEqual(arm["previous"], old)
                for stage, value in (("raw", arm["request"]), ("final", arm["projected"])):
                    for i, (u, prev, channel) in enumerate(zip(value, old, arm[f"{stage}_channels"])):
                        low, high, step = replay.LOWER[i], replay.UPPER[i], replay.DELTA[i]
                        box, slew = channel["box_margin_lower_upper"], channel["slew_margin_lower_upper"]
                        self.assertEqual(box, (u - low, high - u))
                        self.assertAlmostEqual(slew[0], u - (prev - step), delta=4e-15)
                        self.assertAlmostEqual(slew[1], (prev + step) - u, delta=4e-15)
                        self.assertGreaterEqual(min(*box, *slew), 0)
                        self.assertEqual(channel["reasons"], [])
            last_a, last_b = row["A"]["projected"], row["B"]["projected"]
        for expected in self.plan["schedule_replay_rad_s"]:
            row = commands[expected["tick"]]
            self.assertEqual(row["identity"], expected["id"])
            self.assertEqual(row["time_abs_s"], expected["time_abs_s"])
            self.assertEqual(row["A"]["projected"][1], expected["A"])
            self.assertEqual(row["B"]["request"][1], expected["B_requested"])
            self.assertEqual(row["B"]["projected"][1], expected["B_projected"])
            self.assertEqual(row["planned_delta"][1], expected["delta"])
            for name in ("A", "B"):
                arm = row[name]
                self.assertEqual(arm["previous"][1], expected[f"{name}_previous"])
                for constraint in ("box", "slew"):
                    margin = arm["final_channels"][1][f"{constraint}_margin_lower_upper"]
                    for value, side in zip(margin, ("minus", "plus")):
                        self.assertAlmostEqual(value, expected[f"{name}_{constraint}_{side}"], delta=1e-15)
        self.assertEqual(commands[13]["B"]["previous"], commands[12]["B"]["projected"])
        self.assertNotEqual(commands[13]["A"]["previous"], commands[13]["B"]["previous"])
        self.evidence["commands"] = commands

    def test_same_state_kinematics(self):
        geometry = offline.same_state(self.frozen, self.config, self.rows, self.plan)
        pulse, crosscheck = geometry["analysis_ticks"]
        self.assertEqual(pulse["tick"], 12)
        self.assertAlmostEqual(pulse["first_order_relative_m"], -0.0006166149825212478, delta=1e-15)
        self.assertEqual(crosscheck["tick"], 14)
        self.assertNotIn("B_same_left", crosscheck)
        self.evidence["geometry"] = geometry

    def test_historical_contact_outcomes_preserved(self):
        summary = {}
        for arm, trace, foot in (("CENTER_RELATIVE", self.rows, 0), ("CONTACT_POINT", None, 1)):
            if trace is None:
                source = args.root / offline.PAIR / f"{arm}.jsonl"
                trace = [json.loads(line) for line in source.read_text().splitlines()]
            events = [r["event"] for r in trace if r.get("event_provenance") == "ORIGINAL_EVALUATOR_EVENT"]
            self.assertEqual(len(events), 1)
            event = events[0]
            self.assertEqual(event["foot"], foot)
            self.assertFalse(event["left"]["contacted"])
            steps = [r for r in trace if r["kind"] == "STEP" and r["end_abs_s"] >= event["time_abs_s"]]
            # 复用原 readback 分类条件，保留归档的 binary64 事件时间。
            separated = [r for r in steps if min(r["metrics"]["gap_m"]) > 1e-7
                         and all(f == 0 for f in r["metrics"]["fn_model_n"])]
            rebound = next(r for r in separated if max(r["metrics"]["vn_mps"]) > 0)
            self.assertAlmostEqual(separated[0]["end_abs_s"], 1001.83, delta=1e-12)
            self.assertAlmostEqual(rebound["end_abs_s"], 1001.83, delta=1e-12)
            self.assertTrue(all(r["metrics"]["fn_model_n"][2:] == [0., 0.] for r in steps))
            observed = trace[-1]["time_abs_s"] - event["time_abs_s"]
            self.assertTrue(.1 <= observed < 1.)
            points = [quiet for row in steps for _, quiet in row["quiet_points"]]
            self.assertTrue(points and all(quiet is False for quiet in points))
            summary[arm] = dict(time_abs_s=event["time_abs_s"], foot=foot,
                                vn_mps=event["metrics"]["vn_mps"][foot],
                                vt_mps=event["metrics"]["vt_mps"][foot],
                                rebound_all_clear_abs_s=rebound["end_abs_s"],
                                feet_2_3_positive_force=False, sampled_100ms="NOT_MET",
                                sampled_1s="NOT_OBSERVED")
        self.assertEqual(summary["CENTER_RELATIVE"]["time_abs_s"], 1001.7999013725895)
        self.evidence["history"] = summary

    def test_wrong_slot_sign_and_nonfinite_permit(self):
        cases = dict(wrong_slot=(dict(first_tick=14, last_tick=14), "PERMIT_VALUE"),
                     wrong_last=(dict(last_tick=13), "PERMIT_VALUE"),
                     opposite_sign=(dict(roll_rate_bias_rad_s=-offline.BIAS), "PERMIT_VALUE"),
                     zero=(dict(roll_rate_bias_rad_s=0.), "PERMIT_BIAS_DOMAIN"),
                     out_of_box=(dict(roll_rate_bias_rad_s=1.6), "PERMIT_BIAS_DOMAIN"),
                     nan=(dict(roll_rate_bias_rad_s=float("nan")), "PERMIT_BIAS_DOMAIN"),
                     inf=(dict(roll_rate_bias_rad_s=float("inf")), "PERMIT_BIAS_DOMAIN"),
                     boolean=(dict(first_tick=True), "PERMIT_TYPE"),
                     integral_float=(dict(pair=1.), "PERMIT_TYPE"),
                     extra=(dict(extra="fixture"), "PERMIT_SCHEMA"))
        for case, (patch, reason) in cases.items():
            with self.subTest(case=case), self.assertRaisesRegex(ValueError, reason):
                offline.validate_permit(dict(self.permit, **patch))
        self.evidence["permit_rejections"] = {case: reason for case, (_, reason) in cases.items()}

    def test_wrong_epoch_schedule_predecessor_sequence_and_actual_predecessor(self):
        cases = {"epoch": 20260924, "old_id": "SEALED_FIXED:30", "sequence": 33,
                 "time_abs_s": 1001.65}
        for key, value in cases.items():
            frozen = deepcopy(self.frozen)
            frozen["schedule"][12][key] = value
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "FIXED_ADOPTION_IDENTITY @ 12"):
                offline.fixed_commands(frozen, self.rows, self.config, self.permit, self.project)
        rows = self.rows.copy()
        rows[133] = dict(rows[133], old=self.frozen["schedule"][10]["u"])
        with self.assertRaisesRegex(ValueError, "HISTORICAL_ADOPTION_CHAIN @ 134"):
            offline.fixed_commands(self.frozen, rows, self.config, self.permit, self.project)
        self.evidence["identity_rejections"] = dict(schedule=list(cases), historical_previous_line=134)

    def test_box_and_slew_project_both_sides(self):
        cases = (
            ("box_lower", (1., -1.45, -1.45, -1.45), (-4., -2., -2., -2.), replay.LOWER),
            ("box_upper", (29., 1.45, 1.45, 1.45), (34., 2., 2., 2.), replay.UPPER),
            ("slew_lower", (15., 0., 0., 0.), (10., -.5, -.5, -.5), (12., -.15, -.15, -.15)),
            ("slew_upper", (15., 0., 0., 0.), (20., .5, .5, .5), (18., .15, .15, .15)),
        )
        results = {}
        for name, prior, request, expected in cases:
            with self.subTest(case=name):
                result = replay.adjudicate(prior, request)
                self.assertEqual(self.project(prior, request), expected)
                self.assertEqual(result["projected"], expected)
                self.assertEqual(result["status"], "PROJECTED")
                self.assertTrue(all(name.upper() in c["reasons"] for c in result["raw_channels"]))
                self.assertTrue(all(not c["reasons"] for c in result["final_channels"]))
                results[name] = dict(prior=prior, request=request, projected=expected)
        self.evidence["bound_projection"] = results

    def test_projected_difference_can_persist_into_next_tick(self):
        u11, u12, u13 = (tuple(r["u"]) for r in self.frozen["schedule"][11:14])
        request = (u12[0], u12[1] - .5, *u12[2:])
        projected = self.project(u11, request)
        self.assertEqual(projected, replay.adjudicate(u11, request)["projected"])
        self.assertEqual(projected[1], u11[1] - .15)
        self.assertLess(projected[1], u12[1])
        following = self.project(projected, u13)
        self.assertEqual(following, replay.adjudicate(projected, u13)["projected"])
        self.assertEqual(following[1], projected[1] + .15)
        self.assertLess(following[1], u13[1])
        self.assertEqual(self.project(u12, u13), u13)
        self.evidence["synthetic_carry"] = dict(tick12_request=request, tick12_projected=projected,
                                              tick13_request=u13, tick13_projected=following,
                                              tick13_delta=offline.sub(following, u13))

    def test_nonfinite_request_or_invalid_previous_rejected(self):
        good = (15., 0., 0., 0.)
        invalid = [float("nan"), float("inf"), -float("inf")]
        for i in range(4):
            for value in invalid:
                command = good[:i] + (value,) + good[i+1:]
                self.assertIsNone(self.project(good, command))
                self.assertEqual(replay.adjudicate(good, command)["reason"], "NONFINITE_REQUEST")
                self.assertIsNone(self.project(command, good))
                self.assertEqual(replay.adjudicate(command, good)["reason"], "INVALID_PREVIOUS_COMMAND")
        for prior in ((-1., 0., 0., 0.), (15., 0., 0., 1.51)):
            self.assertIsNone(self.project(prior, good))
        self.evidence["nonfinite_cases"] = dict(requests=12, predecessors=12, out_of_box_predecessors=2)

    def test_historical_abstention_and_separate_synthetic_clock(self):
        pins, files, frozen, registered = replay.load_archive(args.root)
        sealed = json.loads(files[replay.CONTROLS])
        material, _ = replay.verified_material(files[replay.WINDOW_TRACE].decode().splitlines(), frozen, pins)
        results = []
        for cell_spec, thrust in zip(replay.CELLS, (17.69914614057072, 17.74826774967593)):
            cell = replay.read_cell(self.lines, registered, sealed, cell_spec)
            calls = []

            def callback(inputs):
                calls.append(inputs)
                return replay.probe_candidate(inputs)

            withheld = replay.run_cycle(cell, callback)
            self.assertEqual(withheld["B"], dict(status="ABSTAIN", reason="HISTORICAL_NO_FORECAST",
                                               callback_invoked=False, request=None))
            self.assertEqual(calls, [])
            self.assertEqual(withheld["A"]["component_delta_fixed_minus_historical"], (0.,)*4)
            publication = replace(material, previous_identity=cell.common.previous_identity)
            available = replay.run_cycle(cell, callback, test_now=1000., message=publication, root=args.root)
            self.assertEqual(len(calls), 1)
            self.assertEqual(available["B"]["projected"][0], thrust)
            inward = available["B"]["inward_rounding"]
            self.assertEqual(inward, [] if cell_spec[1] == 32 else ["collective_thrust"])
            self.assertEqual(self.project(cell.common.previous_command, available["B"]["request"]),
                             available["B"]["projected"])
            denied_reasons = {}
            for field in ("available_abs_s", "p_ned_m", "v_ned_mps", "normal_ned"):
                reason = "LATE_PUBLICATION" if field == "available_abs_s" else "SYNTHETIC_SOURCE_PAYLOAD_MISMATCH"
                if field == "available_abs_s":
                    bad = replace(publication, available_abs_s=1000.0001)
                else:
                    values = getattr(publication.payload, field)
                    changed = (values[0] + 0.001, *values[1:])
                    bad = replace(publication, payload=replace(publication.payload, **{field: changed}))
                denied = replay.run_cycle(cell, callback, test_now=1000., message=bad, root=args.root)
                self.assertEqual(denied["B"], dict(status="ABSTAIN", reason=reason,
                                                callback_invoked=False, request=None))
                self.assertEqual(len(calls), 1)
                denied_reasons[field] = reason
            results.append(dict(historical_time_abs_s=cell_spec[0], historical_B=withheld["B"],
                                synthetic_decision_abs_s=1000., synthetic_callbacks=len(calls),
                                synthetic_projected_thrust_n=thrust, inward_rounding=inward,
                                denied_before_callback=denied_reasons))
        self.evidence["forecast_regression"] = results


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("t3", type=Path)
    parser.add_argument("project", type=Path)
    args = parser.parse_args()
    args.project = args.project.resolve()

    def audit(event, payload):
        if event == "subprocess.Popen":
            offline.require(payload[0] == str(args.project), "OFFLINE_PROCESS_BOUNDARY")
        if event in {"os.system", "os.exec", "os.posix_spawn", "socket.connect"}:
            raise ValueError("OFFLINE_PROCESS_BOUNDARY")

    sys.addaudithook(audit)
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(PairTest)
    tests = [test.id().rsplit(".", 1)[-1] for test in suite]
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if not result.wasSuccessful():
        sys.exit("BLOCKED_OFFLINE_CHECK")
    sections = PairTest.evidence
    summary = dict(kind="verification", status="OFFLINE_PASSED", reviewed_remote_sha=offline.REMOTE,
                   planning_evidence_sha256=offline.PLAN_SHA, pins=len(PairTest.pins),
                   old_replay_pins=41, tests=tests, permit_sha256=offline.digest(
                       (offline.HERE / "pair-permit.json").read_bytes()),
                   process_gate="compiled command-only project probe",
                   use="prospective command arithmetic; observed history comes from frozen trace",
                   counters=dict(formal_experiments=0, episode_starts=0, episode_constructions=0,
                                 plant_steps=0, contact_integrations=0, solver_calls=0,
                                 charged=0, remaining=6, reviewed_numbered_arms=0))
    print(offline.canonical(summary).decode())
    for section in sorted(sections):
        if section != "commands":
            print(offline.canonical(dict(kind=section, data=sections[section])).decode())
    for row in sections["commands"]:
        print(offline.canonical(dict(kind="planned_command", data=row)).decode())

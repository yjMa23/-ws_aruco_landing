"""Regress the source refusal and the purely declarative Pair 2 command."""
from copy import deepcopy
from pathlib import Path
import re
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import offline as pair


class OfflineTest(unittest.TestCase):
    def expect_rejection(self, reason, function, *args, variant=None):
        with self.assertRaisesRegex(ValueError, rf"^{re.escape(reason)}(?: @|$)") as failure:
            function(*args)
        self.checks.append(dict(kind="test", test=self._testMethodName, variant=variant, expected=reason,
                                actual=str(failure.exception).split(" @ ", 1)[0]))

    def test_original_reference_only(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            reference = folder / "old-reference.json"
            reference.write_bytes(pair.canonical({"planning_evidence_sha256": pair.PLAN_SHA}))
            referenced = pair.read(reference)["planning_evidence_sha256"]
            self.expect_rejection("BLOCKED_PLANNING_EVIDENCE_SOURCE", pair.planning,
                                  folder / f"{referenced}.json")

    def test_noncanonical_planning(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "planning.json"
            path.write_bytes(self.plan_path.read_bytes() + b"\n")
            self.expect_rejection("PLANNING_CANONICAL_BYTES", pair.planning, path)

    def test_plan_and_raw_source_bindings(self):
        self.assertEqual(pair.planning(self.plan_path), self.plan)
        sources = {(r["field"], r["key"], r["sha256"]) for r in self.sources if r["kind"] == "source"}
        fields = {
            "context.frozen_physics.source_sha256": self.plan["context"]["frozen_physics"]["source_sha256"],
            "first_pair_supplement.sources": self.plan["first_pair_supplement"]["sources"],
        }
        for field, sources_in_plan in fields.items():
            self.assertTrue({(field, key, value) for key, value in sources_in_plan.items()} <= sources)

    def test_unique_numeric_candidate(self):
        self.assertIs(type(self.permit["roll_rate_bias_rad_s"]), float)
        self.assertEqual(self.permit["roll_rate_bias_rad_s"], pair.BIAS)
        self.assertAlmostEqual(self.geometry[-1]["bias_recomputed_rad_s"], pair.BIAS, delta=1e-13)
        self.assertGreater(self.geometry[-1]["pulse_spread_delta_m"], 0)
        self.assertEqual([r["tick"] for r in self.geometry[:-1]], [12, 14, 15])

    def test_historical_applied_and_gap(self):
        self.assertEqual(self.history["applied_B_minus_A"][1], 0.04673091640127113)
        self.assertGreater(self.history["line_167_B_minus_A_foot0_m"], 0)
        self.assertGreater(self.history["line_145_B"]["minimum_m"], self.history["line_145_A"]["minimum_m"])
        self.assertLess(self.history["line_145_B"]["spread_m"], self.history["line_145_A"]["spread_m"])
        self.assertEqual(self.history["first_touch"]["foot"], 0)
        self.assertEqual(self.history["quiet"]["A"]["original_quiet_samples"], 294)
        self.assertIsNone(self.history["B_first_touch"])

    def test_projection_and_own_predecessor(self):
        self.assertEqual(len(self.command_rows), 32)
        a, b = self.command_rows[:16], self.command_rows[16:]
        self.assertEqual([i for i in range(16) if a[i]["projected"] != b[i]["projected"]], [12])
        self.assertEqual(b[12]["projected"][1], -0.14298763176384655)
        self.assertAlmostEqual(b[12]["adopted_minus_prior"][1], -0.10305171315854719, delta=1e-15)
        self.assertEqual(b[13]["prior"], b[12]["projected"])
        self.assertEqual(b[13]["projected"][1], -0.03688873097732798)
        self.assertAlmostEqual(b[13]["adopted_minus_prior"][1], 0.10609890078651855, delta=1e-15)

    def test_wrong_sign(self):
        self.expect_rejection("PERMIT_VALUE", pair.validate_permit,
                              dict(self.permit, roll_rate_bias_rad_s=-pair.BIAS))

    def test_wrong_unit(self):
        self.expect_rejection("PERMIT_SCHEMA", pair.validate_permit,
                              dict(self.permit, roll_rate_bias_deg_s=pair.BIAS))
        self.expect_rejection("PERMIT_BIAS_DOMAIN", pair.validate_permit,
                              dict(self.permit, roll_rate_bias_rad_s=f"{pair.BIAS} deg/s"))
        wrong = dict(self.frozen, control_units=["N", "deg/s", "rad/s", "rad/s"])
        self.expect_rejection("FIXED_CONTROL_UNITS", pair.fixed_inputs, wrong, self.config, self.traces["A"])

    def test_wrong_tick(self):
        self.expect_rejection("PERMIT_VALUE", pair.validate_permit,
                              dict(self.permit, first_tick=14, last_tick=14))

    def test_wrong_epoch_and_skipped_sequence(self):
        for field, value in (("epoch", 20260924), ("sequence", 33)):
            schedule = deepcopy(self.frozen["schedule"])
            schedule[12][field] = value
            self.expect_rejection("FIXED_ADOPTION_IDENTITY", pair.project_schedule,
                                  schedule, self.frozen["previous"], self.permit, self.project, variant=field)

    def test_other_arm_predecessor(self):
        rows = deepcopy(self.command_rows)
        rows[29]["prior"] = rows[12]["projected"]
        self.expect_rejection("WRONG_ARM_PREDECESSOR", pair.audit_schedule, rows, self.frozen, self.traces["A"])

    def test_nonfinite_and_limit(self):
        for value in (float("nan"), float("inf"), 1.500001):
            self.expect_rejection("PERMIT_BIAS_DOMAIN", pair.validate_permit,
                                  dict(self.permit, roll_rate_bias_rad_s=value), variant=str(value))
        for value, reason in ((float("nan"), "NONFINITE_COMMAND"), (2.0, "COMMAND_OUTSIDE_FROZEN_LIMITS"),
                              (0.5, "COMMAND_OUTSIDE_FROZEN_LIMITS")):
            schedule = deepcopy(self.frozen["schedule"])
            schedule[12]["u"][1] = value
            self.expect_rejection(reason, pair.project_schedule,
                                  schedule, self.frozen["previous"], self.permit, self.project, variant=str(value))

    def test_other_component_changed(self):
        for channel in (0, 2, 3):
            schedule = deepcopy(self.frozen["schedule"])
            schedule[12]["u"][channel] += 0.00001
            rows = pair.project_schedule(schedule, self.frozen["previous"], self.permit, self.project)
            self.expect_rejection("COMMAND_COMPONENT_CHANGE", pair.audit_schedule,
                                  rows, self.frozen, self.traces["A"], variant=pair.replay.CHANNELS[channel])

    def test_ground_truth_and_forecast_dependency(self):
        for field in ("ground_truth", "forecast", "historical_first_touch", "query"):
            schedule = deepcopy(self.frozen["schedule"])
            schedule[12][field] = 0
            self.expect_rejection("FORBIDDEN_COMMAND_INPUT", pair.project_schedule,
                                  schedule, self.frozen["previous"], self.permit, self.project, variant=field)

    def test_duplicate_permit(self):
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            path = folder / "pair-permit.json"
            path.write_bytes(pair.canonical(self.permit))
            (folder / "second-permit.json").write_bytes(path.read_bytes())
            self.expect_rejection("PERMIT_UNIQUENESS", pair.read_permit, folder)
        with tempfile.TemporaryDirectory() as directory:
            folder = Path(directory)
            (folder / "pair-permit.json").write_bytes(b'{"pair":2,' + pair.canonical(self.permit)[1:])
            self.expect_rejection("DUPLICATE_JSON_FIELD", pair.read_permit, folder)


def main():
    root, t3, git_dir, adapter, projector, scratch = map(Path, sys.argv[1:])
    if not sys.flags.isolated or not sys.dont_write_bytecode or not scratch.resolve().is_relative_to("/tmp"):
        sys.exit("Run with python3 -I -B and a scratch path under /tmp")
    data = pair.prepare(root, t3, git_dir, adapter, projector, scratch)
    checks = []
    for key, value in data.items():
        setattr(OfflineTest, key, value)
    OfflineTest.checks = checks
    suite = unittest.defaultTestLoader.loadTestsFromTestCase(OfflineTest)
    names = [test._testMethodName for test in suite]
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    if not result.wasSuccessful():
        sys.exit(1)
    verified_negatives = {test["test"] for test in checks}
    for name in names:
        if name not in verified_negatives:
            checks.append(dict(kind="test", test=name, expected="PASS", actual="PASS"))
    records = [*data["sources"], data["history"], *data["geometry"], *data["command_rows"],
               *data["regressions"], data["isolation"], *checks]
    for record in records:
        print(pair.canonical(record).decode("ascii"))


if __name__ == "__main__":
    main()

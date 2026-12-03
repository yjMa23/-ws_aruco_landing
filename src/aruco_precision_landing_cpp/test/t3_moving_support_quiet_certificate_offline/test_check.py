import unittest

from check import I, decide, propagate, validate_steps


class AnalyticFixtures(unittest.TestCase):
    def test_interior_crossing(self):
        # t(1-t) is zero at both nodes and exceeds 1/8 at the midpoint.
        def margin(t):
            return I(0.125) - t * (1 - t)
        self.assertEqual(decide(margin(I(0))), "PASS")
        self.assertEqual(decide(margin(I(1))), "PASS")
        self.assertEqual(decide(margin(I(0.5))), "FAIL")

    def test_strict_equality(self):
        self.assertEqual(decide(I(0), strict=True), "FAIL")
        self.assertEqual(decide(I(0)), "PASS")

    def test_hold_and_accumulation(self):
        error = [I(0)]
        for slope in (1, -2):
            box, error = propagate(error, I(0.125), lambda _: [I(slope)])
            self.assertLess(box[0].lo, 0.125)
            self.assertGreater(box[0].hi, 0.125)
        self.assertLessEqual(error[0].lo, -0.125)
        self.assertGreaterEqual(error[0].hi, -0.125)

    def test_missing_node_and_identity(self):
        rows = [{"start_epoch_s": 0, "end_epoch_s": 1, "identity": "a"},
                {"start_epoch_s": 1, "end_epoch_s": 2, "identity": "b"}]
        validate_steps(rows, 0, ["a", "b"])
        with self.assertRaisesRegex(ValueError, "COVERAGE"):
            validate_steps(rows[:1], 0, ["a", "b"])
        with self.assertRaisesRegex(ValueError, "IDENTITY"):
            validate_steps(rows, 0, ["a", "a"])


class PublicationRejections(unittest.TestCase):
    def test_changed_event_and_observation(self):
        from check import PAIR, ROOT, pair_result, rows

        arm = "CENTER_RELATIVE"
        path = ROOT / PAIR / f"{arm}.jsonl"
        for line, field, value, diagnostic in (
            (177, "event_provenance", "INJECTED", "PAIR_EVENT_IDENTITY"),
            (222, "time_abs_s", 1002.1, "PAIR_SCOPE"),
            (221, "quiet_points", [], "PAIR_DENOMINATOR"),
        ):
            with self.subTest(field=field):
                data = rows(path)
                data[line - 1][1][field] = value
                with self.assertRaisesRegex(ValueError, diagnostic):
                    pair_result(arm, data)

    def test_archive_chain_and_denominators(self):
        from check import injected, pair_result

        _, steps, commands, samples = injected()
        self.assertEqual((len(steps), len(commands), len(samples)), (40, 4, 207))
        for arm, expected in (("CENTER_RELATIVE", 294), ("CONTACT_POINT", 286)):
            row = pair_result(arm)
            self.assertEqual(row["sampled_total"], expected)
            self.assertEqual(row["continuous_100ms"], "EXCLUDED_IN_SEALED_RECORD")


class FrozenBoundaryRegressions(unittest.TestCase):
    def test_nonunit_rotation_and_raw_qdot(self):
        from check import FrozenEquations, injected

        cfg, steps, _, _ = injected()
        row = steps[0][1]
        rhs = FrozenEquations(cfg)
        state = list(map(I, row["before"]["packed"]))
        scaled = state[:6] + [I(q.lo * 2) for q in state[6:10]] + state[10:]
        deck = rhs.deck(I(row["start_epoch_s"]))
        base, _, _ = rhs.evaluate(state, row["u"], deck)
        result, _, _ = rhs.evaluate(scaled, row["u"], deck)
        for j, (a, b) in enumerate(zip(base, result)):
            with self.subTest(component=j):
                expected = a * 2 if 6 <= j < 10 else a
                self.assertLessEqual(max(expected.lo, b.lo), min(expected.hi, b.hi))

    def test_actual_boundary_uses_step_clock_and_both_commands(self):
        from check import FrozenEquations, applied_boundary_checks, injected

        cfg, steps, adoptions, _ = injected()
        rhs = FrozenEquations(cfg)
        checks = applied_boundary_checks(cfg, steps, adoptions, [], None)
        self.assertEqual(len(checks), 8)
        distinct = 0
        for j, ((_, adoption), pair) in enumerate(zip(adoptions, zip(checks[::2], checks[1::2]))):
            line, step = steps[10*j]
            t = step["start_epoch_s"]
            for side, key, record in zip(("left", "right"), ("old", "u"), pair):
                self.assertEqual((record["step_line"], record["epoch_s"], record["side"]),
                                 (line, t, side))
                x = list(map(I, step["before"]["packed"]))
                expected, _, _ = rhs.evaluate(x, step[key], rhs.deck(I(t)))
                self.assertEqual(record["recorded_state_point"]["derivative"],
                                 [v.bounds() for v in expected])
                self.assertEqual(record["continuous_state"]["reason"],
                                 "PROPAGATION_NOT_RUN")
                if t != adoption["epoch_s"]:
                    other, _, _ = rhs.evaluate(x, step[key], rhs.deck(I(adoption["epoch_s"])))
                    distinct += expected != other
        self.assertGreater(distinct, 0)

    def test_actual_boundary_reports_propagation_coverage_per_side(self):
        from check import applied_boundary_checks, continuous, injected

        cfg, steps, adoptions, _ = injected()
        segments, failure = continuous(cfg, steps, adoptions)
        self.assertEqual(failure["reason"], "FOOT0_GAP_OR_FOOTPRINT_SWITCH")
        checks = applied_boundary_checks(cfg, steps, adoptions, segments, failure)
        for record in checks[:2]:
            state = record["continuous_state"]
            self.assertEqual(state["status"], "COVERED")
            self.assertEqual({g["verdict"] for g in state["gates"].values()}, {"PASS"})
        for record in checks[2:]:
            self.assertEqual(record["recorded_state_point"]["status"], "COVERED")
            state = record["continuous_state"]
            self.assertEqual(state["status"], "UNKNOWN")
            self.assertEqual(state["reason"], "NO_PROPAGATED_STATE")
            self.assertEqual(state["blocking_segment"]["line"], failure["line"])

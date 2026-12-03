"""Small in-memory fixtures. No fixture constructs or advances the proxy plant."""
import gzip
import json
import unittest
import zlib

from check import (adoption_differences, crosscheck_supplement, decode_trace, forecast_attempt,
                   gate, margin_status, match_adopt, normalized_gate, unmatched_adoption, window_status)


class AdoptionTest(unittest.TestCase):
    def setUp(self):
        self.context = {"pair": 1, "arm": "B", "scene": "test", "seed": 0,
                        "epoch": 3, "episode": "fixture"}
        self.key = {"time_abs_s": 1001.6, "epoch": 3, "identity": "SEALED_FIXED:32",
                    "sequence": 32, "old_id": "SEALED_FIXED:31"}
        self.previous = {"identity": "SEALED_FIXED:31", "u": [15., 0., 0., 0.]}
        self.row = {**self.key, "source_epoch": 3, "source": "SEALED_FIXED",
                    "old": self.previous["u"].copy(), "u": [15., .125, 0., 0.]}

    def match(self, **changes):
        args = dict(expected_context=self.context, observed_context=self.context,
                    expected=self.key, row=self.row, previous=self.previous)
        match_adopt(**{**args, **changes})

    def test_same_arm_and_exact_key(self):
        self.match()
        for key, value in (("time_abs_s", 1001.600000000001), ("source_epoch", 4),
                           ("identity", "SEALED_FIXED:33"), ("sequence", 33)):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "identity mismatch"):
                self.match(row={**self.row, key: value})

    def test_wrong_arm_pair_and_episode(self):
        for key, value in (("arm", "A"), ("pair", 2), ("seed", 1), ("episode", "different")):
            with self.subTest(key=key), self.assertRaisesRegex(ValueError, "cross-"):
                self.match(observed_context={**self.context, key: value})

    def test_wrong_predecessor_command_or_identity(self):
        with self.assertRaisesRegex(ValueError, "predecessor"):
            self.match(row={**self.row, "old": [14.9, 0., 0., 0.]})
        with self.assertRaisesRegex(ValueError, "predecessor"):
            self.match(previous={**self.previous, "identity": "SEALED_FIXED:30"})

    def test_registered_intervention_is_not_adoption_error(self):
        baseline = [15., 0., 0., 0.]
        actual = self.row["u"]
        request = baseline.copy()
        request[1] += .125
        self.assertNotEqual(actual, baseline)
        result = adoption_differences(actual, request, self.previous["u"])
        self.assertEqual(result["conditional_projection"], request)
        for name in ("actual_minus_request", "projection_minus_request", "actual_minus_projection"):
            self.assertEqual(result[name], [0.]*4)

    def test_projection_and_postprojection_difference(self):
        result = adoption_differences([15., .125, 0., 0.], [15., .25, 0., 0.],
                                      self.previous["u"])
        self.assertEqual(result["conditional_projection"], [15., .15, 0., 0.])
        self.assertEqual(result["actual_minus_request"][1], -.125)
        self.assertAlmostEqual(result["projection_minus_request"][1], -.10)
        self.assertAlmostEqual(result["actual_minus_projection"][1], -.025)

    def test_rejected_end_differs_from_missing_adopt(self):
        end = {"reason": "ADOPTION_REJECTED", "time_abs_s": 1001.6}
        self.assertEqual(unmatched_adoption(end, 1001.6), "NOT_ADOPTED")
        self.assertEqual(unmatched_adoption(end, 1001.65), "UNKNOWN")
        self.assertEqual(unmatched_adoption(None, 1001.6), "UNKNOWN")


class EvidenceTest(unittest.TestCase):
    def test_gzip_and_jsonl_end_must_both_be_complete(self):
        records = b'{"kind":"START"}\n{"kind":"END"}\n'
        blob = gzip.compress(records, mtime=0)
        self.assertEqual(decode_trace(blob, json.loads, 128)[0], records)
        for invalid in (blob[:-2], blob+b"trailing", blob+blob,
                        gzip.compress(records[:-1], mtime=0),
                        gzip.compress(b'{"kind":"START"}\n', mtime=0)):
            with self.subTest(invalid=invalid), self.assertRaises((ValueError, zlib.error)):
                decode_trace(invalid, json.loads, 128)
        with self.assertRaisesRegex(ValueError, "oversized"):
            decode_trace(blob, json.loads, 16)

    def test_supplement_cannot_supply_missing_original_adoption(self):
        supplement = {"arms": {"A": {"sha256": "fixture", "rows": [[2]]}}}
        with self.assertRaisesRegex(ValueError, "supplement/trace"):
            crosscheck_supplement(supplement, "A", [], "fixture")

    def test_analytic_availability_cannot_supply_publication(self):
        fixed = forecast_attempt({"source": "SEALED_FIXED", "forecast_available_abs_s": None})
        capture = forecast_attempt({"source": "SYNTHETIC_CAPTURE", "forecast_available_abs_s": 1001.8})
        self.assertEqual(fixed["first_joint_missing_field"], "ADOPT.forecast_available_abs_s")
        self.assertEqual(capture["first_forecast_block"], "forecast_publication.publication_id")
        self.assertEqual(capture["first_joint_missing_field"], "ADOPT.request")
        self.assertEqual(capture["joint_pairs"], 0)
        self.assertIsNone(capture["residuals"])

    def test_no_bound_cannot_certify_window(self):
        measured = gate("normal_speed", -.01, -.05, .02, unit="m/s", source="/fixture")
        self.assertEqual(measured["original_point"], "PASS")
        self.assertEqual(measured["robust"], "UNKNOWN")
        self.assertEqual(window_status([measured, {"robust": "PASS"}]), "UNKNOWN")
        self.assertEqual(window_status([]), "UNKNOWN")

    def test_closed_speed_gate_and_strict_closing(self):
        self.assertEqual(margin_status(-.0625, -.125, .125, [-.0625, .1875]), "PASS")
        self.assertEqual(margin_status(-.0625, -.125, .125, [-.0625, .188]), "NOT_GUARANTEED")
        self.assertEqual(margin_status(-.0625, high=0., error=[0., .0625], strict_upper=True),
                         "NOT_GUARANTEED")
        self.assertEqual(window_status([{"robust": "PASS"}, {"robust": "NOT_GUARANTEED"}]),
                         "NOT_GUARANTEED")
        self.assertEqual(window_status([{"robust": "PASS"}, {"robust": "PASS"}]), "PASS")

    def test_evaluator_allowance_is_not_an_error_bound(self):
        measured = normalized_gate("terminal42", -8e-15, "/fixture")
        self.assertEqual(measured["original_point"], "PASS")
        self.assertEqual(measured["threshold"], [0., None])
        self.assertLess(measured["lower_margin"], 0.)
        self.assertIsNone(measured["error_bound"])
        self.assertEqual(measured["robust"], "UNKNOWN")

    def test_observed_violation_is_distinct_from_uncertainty(self):
        measured = gate("normal_speed", -.06, -.05, .02, unit="m/s", source="/fixture")
        self.assertLess(measured["lower_margin"], 0.)
        self.assertEqual(measured["original_point"], "OBSERVED_VIOLATION")
        self.assertEqual(measured["robust"], "UNKNOWN")


if __name__ == "__main__":
    unittest.main()

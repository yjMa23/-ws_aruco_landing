import copy
from fractions import Fraction
import math
import unittest

from check import (ARMS, REQUESTS, TRACKS, bind_left, bounds, capacity, gaps,
                   observation, pair_gap, pinned_inputs, rows, spread)


def screen():
    return {"status": "SCREENED", "s": 1001.75, "pairs": [
        {"i": 0, "j": 3, "gap_difference_m": [-.009, -.009], "change_upper_m": .002}],
        "four_gaps_4mm": "EXCLUDED", "relative_path_upper_rad": .01}


class ContractionTest(unittest.TestCase):
    def test_identity_and_common_translation(self):
        original = gaps([1, 2, 3, 4])
        translated = gaps([9, 10, 11, 12])
        self.assertEqual(pair_gap(original, 3, 0), -pair_gap(original, 0, 3))
        self.assertEqual(pair_gap(original, 3, 0), pair_gap(translated, 3, 0))
        self.assertEqual(spread(original), spread(translated))
        crossed = gaps([4, 2, 3, 1])
        self.assertEqual(pair_gap(crossed, 3, 0), -3)
        self.assertEqual(spread(crossed), 3)

    def test_units_and_outward_rounding(self):
        result = capacity(1001.5, 1001.75, 3, 0, screen())
        need = Fraction(.009) - Fraction(.004)
        self.assertEqual(result["remaining_s"], [.25, .25])
        self.assertEqual(result["required_contraction_m"], bounds(need, need))
        self.assertEqual(result["required_average_mps"], bounds(4 * need, 4 * need))
        lo, hi = bounds(Fraction(1, 3), Fraction(1, 3))
        self.assertLess(Fraction(lo), Fraction(1, 3))
        self.assertGreater(Fraction(hi), Fraction(1, 3))
        self.assertEqual(result["fixed_pair_screen"], "EXCLUDED")
        candidate = screen()
        candidate["pairs"][0]["change_upper_m"] = .005
        self.assertEqual(capacity(1001.5, 1001.75, 3, 0, candidate)["fixed_pair_screen"],
                         "NOT_EXCLUDED")

    def test_bad_time(self):
        for now in (1001.75, 1001.8, math.nan, math.inf, "1001.5"):
            with self.subTest(now=now), self.assertRaises(ValueError):
                capacity(now, 1001.75, 3, 0, screen())

    def test_bad_foot_identity_and_nonfinite(self):
        for i, j in ((4, 0), (-1, 0), (0, 0), (True, 0), ("3", 0)):
            with self.subTest(i=i, j=j), self.assertRaises(ValueError):
                pair_gap(gaps([0, 1, 2, 3]), i, j)
        for invalid in (math.nan, math.inf, -math.inf, True):
            with self.subTest(invalid=invalid), self.assertRaises(ValueError):
                gaps([0, 1, 2, invalid])
        with self.assertRaises(ValueError):
            rows(b'{"gap":NaN}')

    def test_contact_cutoff_and_fixed_pair_sign(self):
        track = [
            {"kind": "STEP", "end_abs_s": 1001.75, "metrics": {"gap_m": [3, 2, 1, 0]}},
            {"kind": "STEP", "end_abs_s": 1001.875, "metrics": {"gap_m": [3, 2, 1, 0]},
             "event": {"time_abs_s": 1001.875, "foot": 3, "metrics": {"gap_m": [2, 1, 1, 0]}}},
            {"kind": "STEP", "end_abs_s": 1002., "metrics": {"gap_m": [3, 2, 1, 0]}},
        ]
        for target, phase in ((1001.75, "BEFORE_FIRST_TOUCH"),
                              (1001.875, "AT_FIRST_TOUCH"),
                              (1002., "AFTER_FIRST_TOUCH")):
            with self.subTest(target=target):
                result = observation(track, target, 3, 0, Fraction(3))
                self.assertEqual(result["target_sample_phase"], phase)
                self.assertEqual(result["target_pair_gap_m"], -3)
                self.assertEqual(result["first_touch_left_pair_gap_m"], -2)
        for key, value in (("time_abs_s", math.nan), ("foot", True)):
            invalid = copy.deepcopy(track)
            invalid[1]["event"][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                observation(invalid, 1002., 3, 0, Fraction(3))

    def test_bad_archived_binding(self):
        data = pinned_inputs()
        arm = ARMS[0]
        track = rows(data[f"{TRACKS}/{arm}.jsonl"])
        request = next(r for r in rows(data[REQUESTS]) if r["arm"] == arm and r["decision_s"] == 1001.6)
        bind_left(request, track, arm)
        for section, key, value in (("previous", "identity", "wrong"),
                                     ("previous", "adopted_s", 1001.6),
                                     ("state", "epoch", 0),
                                     ("state", "contacted", True)):
            invalid = copy.deepcopy(request)
            invalid[section][key] = value
            with self.subTest(key=key), self.assertRaises(ValueError):
                bind_left(invalid, track, arm)


if __name__ == "__main__":
    unittest.main()

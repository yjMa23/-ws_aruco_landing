"""Development-only faults for exact row replay and raw LP admission."""
import copy
import json
import lzma
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


class RebuildRows(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binary = Path(sys.argv[1]).resolve()
        prefix = Path(sys.argv[2]).resolve()
        cls.frames = json.loads((prefix / "inputs/frames.json").read_text())
        cls.events = []
        with lzma.open(prefix / "native_raw.jsonl.xz", "rt") as source:
            for line in source:
                value = json.loads(line)
                cls.events.append(value)
                if value["record"] == "rhs_event":
                    break
        cls.pool = next(i for i, e in enumerate(cls.events) if e.get("row_pool"))
        cls.rhs = len(cls.events) - 1

    def invoke(self, mode, value, frames=None):
        with tempfile.TemporaryDirectory() as directory:
            args = [str(self.binary), mode]
            if mode == "--rebuild":
                path = Path(directory) / "frames.json"
                path.write_text(json.dumps(self.frames if frames is None else frames))
                args.append(str(path))
            return subprocess.run(args, input="".join(json.dumps(e) + "\n" for e in value),
                                  text=True, capture_output=True, timeout=30)

    def rejected(self, events, message, frames=None):
        result = self.invoke("--rebuild", events, frames)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn(message, result.stderr)
        self.assertEqual(result.stdout, "")

    def test_missing_consumed_row(self):
        events = copy.deepcopy(self.events[:self.pool + 1])
        event = events[-1]
        selected = next(row for support in event["supports"] for row in support["rows"])
        event["row_pool"] = [r for r in event["row_pool"] if r["id"] != selected]
        self.rejected(events, "consumed row missing")

    def test_wrong_version(self):
        events = copy.deepcopy(self.events)
        events[self.rhs]["rhs_revision"] += 1
        self.rejected(events, "RHS revision discontinuity")

    def test_changed_published_a_and_b(self):
        for field in ["a", "b"]:
            with self.subTest(field=field):
                events = copy.deepcopy(self.events[:self.pool + 1])
                row = events[-1]["row_pool"][0]
                if field == "a":
                    row["a"][0] += 1.
                else:
                    row["b"] += 1.
                self.rejected(events, "published A differs" if field == "a" else "published RHS differs")

    def test_out_of_order_and_future_frames(self):
        events = copy.deepcopy(self.events)
        events[1]["id"] = 1
        self.rejected(events, "frame record order")
        frames = copy.deepcopy(self.frames)
        frames[1]["time"] = frames[0]["time"]
        self.rejected(self.events, "noncausal observation clock", frames)

    def test_wrong_generation(self):
        events = copy.deepcopy(self.events)
        event = next(e for e in events if "axis_generation" in e)
        event["axis_generation"] += 1
        self.rejected(events, "event generation mismatch")

    def test_nonfinite_solver_input_and_bad_shape(self):
        for value in [{"problem": {"columns": 1, "a": [float("nan")], "b": [1.]}, "q": [1.]},
                      {"problem": {"columns": 1, "a": [1.], "b": []}, "q": [1.]}]:
            result = self.invoke("--solve", [value])
            self.assertNotEqual(result.returncode, 0)
            self.assertEqual(result.stdout, "")

    def test_native_success_and_failure_preserve_raw_results(self):
        values = [{"problem": {"columns": 1, "a": [1.], "b": [.5]}, "q": [1.]},
                  {"problem": {"columns": 1, "a": [1., -1.], "b": [0., -1.]}, "q": [1.]}]
        result = self.invoke("--solve", values)
        self.assertEqual(result.returncode, 0, result.stderr)
        good, bad = [json.loads(line) for line in result.stdout.splitlines()]
        self.assertTrue(good["result"]["valid"])
        self.assertFalse(bad["result"]["valid"])
        self.assertIsNone(bad["result"]["certified_bound"])
        self.assertEqual(bad["input"], values[1])
        for record in [good, bad]:
            for name in ["status", "iterations", "primal", "dual", "prepare_s", "solve_s", "certify_s", "total_s"]:
                self.assertIn(name, record["result"])

    def test_negative_nonfinite_and_failed_result_admission(self):
        result = subprocess.run([str(self.binary), "--self-test"], capture_output=True,
                                text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(json.loads(result.stdout), {"admission_checks": 5, "pass": True})


if __name__ == "__main__":
    unittest.main(argv=[sys.argv[0]])

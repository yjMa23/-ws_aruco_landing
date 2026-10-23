"""Collector failures retain raw and never overwrite an existing run."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest import mock
import run_screen


class RunTests(unittest.TestCase):
    def fixture(self, code):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        binary, inputs = root / "fake.py", root / "input.jsonl"
        binary.write_text("#!/usr/bin/env python3\n" + code)
        binary.chmod(0o755)
        inputs.write_text("{}\n" * 6)
        (root / "protocol_before_execution.json").write_text(json.dumps(dict(
            binary=str(binary), binary_sha256=run_screen.sha(binary), input=str(inputs),
            input_sha256=run_screen.sha(inputs), environment={})))
        return root

    def execute(self, root):
        return subprocess.run([sys.executable, str(Path(__file__).with_name("run_screen.py")),
                               "--run", str(root), "--output", str(root / "result"),
                               "--mode", "work"], capture_output=True, timeout=10)

    def test_success_and_complete_wall(self):
        root = self.fixture("import sys\nprint(sys.stdin.read())\n")
        result = self.execute(root)
        self.assertEqual(result.returncode, 0, result.stderr)
        receipt = json.loads((root / "result/outer_receipt.json").read_text())
        self.assertEqual(receipt["outer_wall_ns"], receipt["end_monotonic_ns"]-receipt["start_monotonic_ns"])
        self.assertGreater(receipt["outer_wall_ns"], 0)
        self.assertFalse(receipt["source_gate_pass"])
        self.assertEqual(receipt["raw_sha256"], run_screen.sha(root / "result/native_raw.jsonl"))

    def test_child_failure_retains_prefix(self):
        root = self.fixture("import sys\nprint('retained',flush=True)\nsys.exit(9)\n")
        self.assertNotEqual(self.execute(root).returncode, 0)
        self.assertEqual((root / "result/native_raw.jsonl").read_text(), "retained\n")
        self.assertEqual(json.loads((root / "result/outer_receipt.json").read_text())["exit_code"], 9)

    def test_existing_run_not_overwritten(self):
        root = self.fixture("print('retained')\n")
        self.assertEqual(self.execute(root).returncode, 0)
        before = (root / "result/native_raw.jsonl").read_bytes()
        self.assertNotEqual(self.execute(root).returncode, 0)
        self.assertEqual((root / "result/native_raw.jsonl").read_bytes(), before)

    def test_changed_input_rejected_before_spawn(self):
        root = self.fixture("print('must not execute')\n")
        (root / "input.jsonl").write_text("changed\n")
        self.assertNotEqual(self.execute(root).returncode, 0)
        self.assertFalse((root / "result/native_raw.jsonl").exists())

    def test_timeout_receipt_remains_unqualified(self):
        root = self.fixture("print('never actually executed')\n")
        with mock.patch.object(run_screen.subprocess, "run", side_effect=subprocess.TimeoutExpired("fake", 60)):
            with self.assertRaises(AssertionError):
                run_screen.run(root, root / "result", "work")
        receipt = json.loads((root / "result/outer_receipt.json").read_text())
        self.assertEqual(receipt["exit_code"], -1)
        self.assertIn("TimeoutExpired", receipt["failure"])
        self.assertFalse(receipt["source_gate_pass"])
        self.assertTrue((root / "result/native_raw.jsonl").is_file())


if __name__ == "__main__":
    unittest.main()

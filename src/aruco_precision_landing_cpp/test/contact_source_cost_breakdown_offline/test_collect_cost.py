"""Collector trust-boundary checks with a tiny framed producer, no solver."""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


FAKE = r'''#!/usr/bin/env python3
import json,os,sys
frames=[json.loads(line) for line in sys.stdin]
with open(os.environ['CONTACT_COST_PROFILE'],'x') as f: json.dump({'fake':True},f)
sys.stdout.buffer.write(b'CPJCB001')
def packet(value):
    b=json.dumps(value,separators=(',',':')).encode()
    sys.stdout.buffer.write(b'\1'+len(b).to_bytes(4,'little')+b)
if MODE=='truncated':
    sys.stdout.buffer.write(b'\1\xff');sys.exit(0)
if MODE=='bad_tag':
    sys.stdout.buffer.write(b'\2\1\0\0\0x');sys.exit(0)
for i,frame in enumerate(frames):
    packet(dict(record='frame',id=i,episode=0,tick=i,ready=False,proof_snapshot=i==100,
                parse_s=0.,append_s=0.,initialize_s=0.,predict_s=0.,continuous_s=0.))
    packet(dict(record='frame_timing',id=i,through_frame_json_flush_s=.001,
                includes_initialization=False,ready=False))
packet(dict(record='summary',frames=len(frames)))
sys.exit(7 if MODE=='native_fail' else 0)
'''


class CollectorTests(unittest.TestCase):
    def execute(self, mode, occupied=False):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        run = Path(temporary.name)
        binary = run / "fake_source.py"
        binary.write_text(FAKE.replace("MODE", repr(mode)))
        binary.chmod(0o755)
        inputs = run / "frames.json"
        inputs.write_text(json.dumps([{"id": i} for i in range(251)]))
        digest = lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
        (run / "protocol_before_execution.json").write_text(json.dumps(dict(
            binary=str(binary), binary_sha256=digest(binary), inputs=str(inputs),
            inputs_sha256=digest(inputs), frames=251)))
        if occupied:
            (run / "native_wire.bin.xz").write_bytes(b"retained old raw")
        result = subprocess.run([sys.executable, str(Path(__file__).with_name("collect_cost.py")),
                                 str(run)], capture_output=True, timeout=15)
        return run, result

    def test_all_samples_and_outer_exit(self):
        run, result = self.execute("ok")
        self.assertEqual(result.returncode, 0, result.stderr)
        report = json.loads((run / "native_wrapper.json").read_text())
        parent = json.loads((run / "parent_cost.json").read_text())
        outer = json.loads((run / "outer_receipt.json").read_text())
        self.assertEqual(report["frames"], 251)
        self.assertEqual(report["records"], 503)
        self.assertEqual(report["exit_code"], 0)
        self.assertGreaterEqual(parent["exclusive_residual_ns"], 0)
        self.assertGreater(outer["outer_wall_ns"], parent["measured_parent_wall_ns"])
        self.assertEqual(len((run / "timing_samples.csv").read_text().splitlines()), 252)
        self.assertTrue((run / "snapshots/0_100.json.xz").is_file())
        self.assertFalse(report["source_gate_pass"])

    def test_truncated_header_retained_and_rejected(self):
        run, result = self.execute("truncated")
        self.assertNotEqual(result.returncode, 0)
        report = json.loads((run / "native_wrapper.json").read_text())
        self.assertIsNotNone(report["reader_exception"])
        self.assertTrue((run / "native_wire.bin.xz").stat().st_size)
        self.assertNotEqual(json.loads((run / "outer_receipt.json").read_text())["exit_code"], 0)

    def test_unknown_tag_rejected(self):
        run, result = self.execute("bad_tag")
        self.assertNotEqual(result.returncode, 0)
        self.assertIsNotNone(json.loads((run / "native_wrapper.json").read_text())["reader_exception"])

    def test_native_failure_after_complete_stream_rejected(self):
        run, result = self.execute("native_fail")
        self.assertNotEqual(result.returncode, 0)
        report = json.loads((run / "native_wrapper.json").read_text())
        self.assertEqual(report["frames"], 251)
        self.assertEqual(report["exit_code"], 7)

    def test_exclusive_raw_open_failure_reaps_child(self):
        run, result = self.execute("ok", occupied=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertEqual((run / "native_wire.bin.xz").read_bytes(), b"retained old raw")
        report = json.loads((run / "native_wrapper.json").read_text())
        self.assertIn("FileExistsError", report["reader_exception"]["error"])
        self.assertNotEqual(json.loads((run / "outer_receipt.json").read_text())["exit_code"], 0)


if __name__ == "__main__":
    unittest.main()

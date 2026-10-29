"""Runner boundary checks use a small executable, never a landing task."""
from datetime import datetime, timedelta, timezone
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


HERE = Path(__file__).resolve().parent


class StaticRunnerTest(unittest.TestCase):
    def preflight(self, root, seconds=3600):
        (root / 'preflight.json').write_text(json.dumps({
            'deadline_utc': (datetime.now(timezone.utc) + timedelta(seconds=seconds)).isoformat()}))

    def run_runner(self, root, *arguments):
        self.assertTrue((HERE / 'run_static.py').is_file(), 'fixed STATIC runner is missing')
        return subprocess.run([sys.executable, str(HERE / 'run_static.py'), *arguments],
                              cwd=root, text=True, capture_output=True)

    def extension(self, root, **changes):
        start = datetime.now(timezone.utc) - timedelta(seconds=1)
        receipt = dict(status='PASS', run_root=str(root),
                       scope='USER_APPROVED_SIX_HOUR_REMAINING_ACCEPTANCE',
                       start_utc=start.isoformat(), deadline_utc=(start + timedelta(hours=6)).isoformat())
        receipt.update(changes)
        path = root / 'extension.json'
        path.write_text(json.dumps(receipt))
        return path

    def test_explicit_extension_preserves_original_receipt_and_registers_last_attempt(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.preflight(root, -1)
            original = (root / 'preflight.json').read_bytes()
            prefix = ''.join(json.dumps(dict(event='registered', mode='diagnostic', attempt=number)) + '\n'
                             for number in (1, 2))
            (root / 'attempts.jsonl').write_text(prefix)
            selected = self.extension(root)
            result = self.run_runner(root, '--mode', 'diagnostic', '--binary', '/usr/bin/true',
                                     '--output', str(root / 'last'), '--run-root', str(root),
                                     '--preflight', str(selected))
            self.assertEqual(result.returncode, 1, result.stdout + result.stderr)
            command = json.loads((root / 'last/command.json').read_text())
            ledger = (root / 'attempts.jsonl').read_text()
            registration = json.loads(ledger.splitlines()[-1])
            self.assertEqual(command['attempt'], 3)
            self.assertEqual(registration['attempt'], 3)
            self.assertTrue(ledger.startswith(prefix))
            self.assertEqual((root / 'preflight.json').read_bytes(), original)
            identity = command['authorization_preflight']
            self.assertEqual(identity, registration['authorization_preflight'])
            self.assertEqual(identity['path'], str(selected))
            self.assertEqual(identity['sha256'], hashlib.sha256(selected.read_bytes()).hexdigest())
            self.assertEqual(identity['scope'], 'USER_APPROVED_SIX_HOUR_REMAINING_ACCEPTANCE')
            self.assertEqual(command['deadline_utc'], identity['deadline_utc'])

    def test_invalid_explicit_preflight_cannot_start_or_register(self):
        for mutation in ('outside', 'root', 'status', 'scope', 'future', 'naive_start',
                         'naive_deadline', 'deadline', 'duration', 'missing', 'json', 'expired'):
            with self.subTest(mutation=mutation), tempfile.TemporaryDirectory() as directory:
                parent = Path(directory)
                root = parent / 'run_root'
                root.mkdir()
                selected = self.extension(root)
                receipt = json.loads(selected.read_text())
                if mutation == 'outside':
                    selected = parent / 'outside.json'
                elif mutation == 'root':
                    receipt['run_root'] = str(parent)
                elif mutation == 'status':
                    receipt['status'] = 'BLOCKED_STORAGE'
                elif mutation == 'scope':
                    receipt['scope'] = 'USER_APPROVED_TWO_HOUR_LOCAL_REPRODUCTION_AND_CONFIRMED_IMPLEMENTATION_FIX'
                elif mutation == 'future':
                    start = datetime.now(timezone.utc) + timedelta(hours=1)
                    receipt.update(start_utc=start.isoformat(), deadline_utc=(start + timedelta(hours=6)).isoformat())
                elif mutation in ('naive_start', 'naive_deadline'):
                    field = 'start_utc' if mutation == 'naive_start' else 'deadline_utc'
                    receipt[field] = datetime.fromisoformat(receipt[field]).replace(tzinfo=None).isoformat()
                elif mutation == 'deadline':
                    receipt['deadline_utc'] = 'invalid'
                elif mutation == 'duration':
                    receipt['deadline_utc'] = (datetime.fromisoformat(receipt['start_utc']) + timedelta(hours=7)).isoformat()
                elif mutation == 'missing':
                    del receipt['status']
                elif mutation == 'expired':
                    start = datetime.now(timezone.utc) - timedelta(hours=7)
                    receipt.update(start_utc=start.isoformat(), deadline_utc=(start + timedelta(hours=6)).isoformat())
                selected.write_text('invalid json' if mutation == 'json' else json.dumps(receipt))
                result = self.run_runner(root, '--mode', 'diagnostic', '--binary', '/usr/bin/true',
                                         '--output', str(root / 'rejected'), '--run-root', str(root),
                                         '--preflight', str(selected))
                self.assertIn('BLOCKED_BUDGET' if mutation == 'expired' else 'INVALID_PREFLIGHT',
                              result.stdout + result.stderr)
                self.assertFalse((root / 'rejected').exists())
                self.assertFalse((root / 'attempts.jsonl').exists())

    def test_explicit_extension_does_not_reset_attempt_limit(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            selected = self.extension(root)
            prefix = ''.join(json.dumps(dict(event='registered', mode='diagnostic', attempt=number)) + '\n'
                             for number in (1, 2, 3))
            (root / 'attempts.jsonl').write_text(prefix)
            result = self.run_runner(root, '--mode', 'diagnostic', '--binary', '/usr/bin/true',
                                     '--output', str(root / 'fourth'), '--run-root', str(root),
                                     '--preflight', str(selected))
            self.assertIn('FUNCTIONAL_ATTEMPT_LIMIT', result.stdout + result.stderr)
            self.assertFalse((root / 'fourth').exists())
            self.assertEqual((root / 'attempts.jsonl').read_text(), prefix)

    def test_strict_cannot_start_before_functional_evidence(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.preflight(root)
            result = self.run_runner(root, '--mode', 'strict', '--binary', '/not/a/binary',
                                     '--output', str(root / 'strict'))
            self.assertNotEqual(result.returncode, 0)
            self.assertIn('STRICT_REQUIRES_FUNCTIONAL_PASS', result.stdout + result.stderr)
            self.assertFalse((root / 'strict').exists())

    def test_child_failure_is_preserved_and_never_promoted(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.preflight(root)
            binary = root / 'tiny_fixture.py'
            binary.write_text('#!/usr/bin/env python3\nimport json\n'
                'json.dump({"first_blocker":"SOURCE_TEST_FAILURE",'
                '"diagnostic_command_applied_count":0},open("runner_result.json","x"))\n'
                'raise SystemExit(7)\n')
            binary.chmod(0o755)
            output = root / 'run'
            result = self.run_runner(root, '--mode', 'diagnostic', '--binary', str(binary),
                                     '--output', str(output), '--run-root', str(root))
            self.assertEqual(result.returncode, 7, result.stdout + result.stderr)
            report = json.loads((output / 'run_summary.json').read_text())
            self.assertTrue(report['offline_static_diagnostic_complete'])
            self.assertFalse(report['offline_static_functional_pass'])
            self.assertFalse(report['full_offline_goal_pass'])
            self.assertFalse(report['strict_timing_run_complete'])
            self.assertIsNone(report['static_realtime_gate_pass'])
            self.assertEqual(report['static_realtime_gate_status'], 'NOT_RUN')
            self.assertTrue(report['zero_compute_delay_assumption'])
            self.assertEqual(report['qualified_command_adopted_count'], 0)
            self.assertEqual(report['first_blocker'], 'SOURCE_TEST_FAILURE')
            self.assertEqual(report['exit_code'], 7)
            self.assertEqual(report['proof_worker_exit_code'], 0)
            self.assertFalse(report['proof_worker_terminated'])
            command = json.loads((output / 'command.json').read_text())
            self.assertFalse(Path(command['environment']['CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET']).exists())
            before = (output / 'run_summary.json').read_bytes()
            second = self.run_runner(root, '--mode', 'diagnostic', '--binary', str(binary),
                                     '--output', str(output), '--run-root', str(root))
            self.assertNotEqual(second.returncode, 0)
            self.assertEqual((output / 'run_summary.json').read_bytes(), before)

    def test_expired_budget_does_not_launch_or_register_attempt(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.preflight(root, -1)
            result = self.run_runner(root, '--mode', 'diagnostic', '--binary', '/usr/bin/true',
                                     '--output', str(root / 'expired'), '--run-root', str(root))
            self.assertIn('BLOCKED_BUDGET', result.stdout + result.stderr)
            self.assertFalse((root / 'expired').exists())
            self.assertFalse((root / 'attempts.jsonl').exists())

    def test_attempt_cap_is_durable(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.preflight(root)
            (root / 'attempts.jsonl').write_text(''.join(json.dumps({
                'event': 'registered', 'mode': 'diagnostic', 'attempt': number}) + '\n'
                for number in range(1, 4)))
            result = self.run_runner(root, '--mode', 'diagnostic', '--binary', '/usr/bin/true',
                                     '--output', str(root / 'fourth'), '--run-root', str(root))
            self.assertIn('FUNCTIONAL_ATTEMPT_LIMIT', result.stdout + result.stderr)
            self.assertFalse((root / 'fourth').exists())

    def test_running_deadline_requests_cooperative_seal(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.preflight(root, 1)
            binary = root / 'cooperative_fixture.py'
            binary.write_text('#!/usr/bin/env python3\nimport json,os,time\nfrom pathlib import Path\n'
                'stop=Path(os.environ["CONTACT_OBSERVED_STATIC_STOP_FILE"])\n'
                'while not stop.exists(): time.sleep(.02)\n'
                'json.dump({"first_blocker":json.loads(stop.read_text())["first_blocker"],'
                '"diagnostic_command_applied_count":0},open("runner_result.json","x"))\n'
                'raise SystemExit(1)\n')
            binary.chmod(0o755)
            output = root / 'run'
            result = self.run_runner(root, '--mode', 'diagnostic', '--binary', str(binary),
                                     '--output', str(output), '--run-root', str(root))
            self.assertEqual(result.returncode, 1)
            report = json.loads((output / 'run_summary.json').read_text())
            self.assertEqual(report['first_blocker'], 'BLOCKED_BUDGET')
            self.assertFalse(report['process_terminated'])
            self.assertEqual(report['evidence_status'], 'COMPLETE_PREFIX')
            self.assertTrue(report['offline_static_diagnostic_complete'])
            command = json.loads((output / 'command.json').read_text())
            self.assertEqual(command['environment']['TMPDIR'], str(root / 'tmp'))

    def test_missing_final_receipt_stays_unsealed(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            self.preflight(root)
            output = root / 'run'
            result = self.run_runner(root, '--mode', 'diagnostic', '--binary', '/usr/bin/true',
                                     '--output', str(output), '--run-root', str(root))
            self.assertEqual(result.returncode, 1)
            report = json.loads((output / 'run_summary.json').read_text())
            self.assertFalse(report['offline_static_diagnostic_complete'])
            self.assertEqual(report['evidence_status'], 'UNSEALED_PROCESS_EXIT')
            self.assertEqual(report['first_blocker'], 'PROCESS_EXITED_WITHOUT_RESULT')


if __name__ == '__main__':
    unittest.main()

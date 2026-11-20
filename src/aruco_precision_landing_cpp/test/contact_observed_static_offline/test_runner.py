"""Runner boundary checks use a small executable, never a landing task."""
from datetime import datetime, timedelta, timezone
from contextlib import redirect_stderr, redirect_stdout
import hashlib
import io
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import Mock, patch

import run_static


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

    def test_renewal_keeps_fourth_locked_until_complete_prerequisites(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            selected = self.extension(root, scope='USER_APPROVED_FOUR_ATTEMPT_RECOVERY_RENEWAL',
                                      full_functional_attempts_used=3, full_functional_attempts_limit=4)
            prefix = ''.join(json.dumps(dict(event='registered', mode='diagnostic', attempt=number)) + '\n'
                             for number in (1, 2, 3))
            (root / 'attempts.jsonl').write_text(prefix)
            result = self.run_runner(root, '--mode', 'diagnostic', '--binary', '/usr/bin/true',
                                     '--output', str(root / 'fourth'), '--run-root', str(root),
                                     '--preflight', str(selected))
            self.assertIn('FOURTH_PREREQUISITES_REQUIRED', result.stdout + result.stderr)
            self.assertFalse((root / 'fourth').exists())
            self.assertEqual((root / 'attempts.jsonl').read_text(), prefix)

    def test_renewal_cannot_grant_fifth_or_recount_gapped_ledger(self):
        for numbers, reason in [((1, 2, 3, 4), 'FUNCTIONAL_ATTEMPT_LIMIT'),
                                ((1, 2, 4), 'INVALID_ATTEMPT_LEDGER')]:
            with self.subTest(numbers=numbers), tempfile.TemporaryDirectory() as directory:
                root = Path(directory)
                selected = self.extension(root, scope='USER_APPROVED_FOUR_ATTEMPT_RECOVERY_RENEWAL',
                                          full_functional_attempts_used=3, full_functional_attempts_limit=4)
                prefix = ''.join(json.dumps(dict(event='registered', mode='diagnostic', attempt=number)) + '\n'
                                 for number in numbers)
                (root / 'attempts.jsonl').write_text(prefix)
                result = self.run_runner(root, '--mode', 'diagnostic', '--binary', '/usr/bin/true',
                                         '--output', str(root / 'rejected'), '--run-root', str(root),
                                         '--preflight', str(selected))
                self.assertIn(reason, result.stdout + result.stderr)
                self.assertFalse((root / 'rejected').exists())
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
            process = json.loads((output / 'process_result.json').read_text())
            self.assertEqual(process['exit_code'], 7)
            self.assertEqual(process['binary_sha256'], hashlib.sha256(binary.read_bytes()).hexdigest())
            self.assertEqual(process['log_sha256'], hashlib.sha256((output/'actual.log').read_bytes()).hexdigest())
            self.assertEqual(process['proof_worker_exit_code'], 0)
            self.assertFalse(process['proof_worker_terminated'])
            self.assertIn('started_utc', process)
            self.assertIn('finished_utc', process)
            evaluation = json.loads((output / 'functional_evaluation_process.json').read_text())
            self.assertEqual(evaluation['schema'], 'observed_static_evaluation_process_v1')
            self.assertEqual(evaluation['argv'][2], str(HERE/'evaluate_full_static.py'))
            self.assertFalse(report['phase_goal_complete'])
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

    def test_deadline_and_storage_supervision_seals_reader_without_reclassifying_pass(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            child = Mock(pid=123)
            child.poll.side_effect = [None, 0]
            child.wait.return_value = 0
            budget = Mock()
            with patch.object(run_static.time, 'sleep'):
                result = run_static.supervise_child(child, budget,
                    datetime.now(timezone.utc)-timedelta(seconds=1), root/'stop.json')
            self.assertEqual(result['exit_code'], 0)
            self.assertFalse(result['process_terminated'])
            self.assertEqual(result['stop_reason'], 'BLOCKED_BUDGET')
            self.assertEqual(json.loads((root/'stop.json').read_text())['first_blocker'], 'BLOCKED_BUDGET')
            budget.check.assert_called_once()

    def test_reader_seal_grace_forces_explicit_truncation_at_ninety_seconds(self):
        with tempfile.TemporaryDirectory() as directory:
            child = Mock(pid=123)
            child.poll.return_value = None
            child.wait.return_value = -15
            with patch.object(run_static.time, 'monotonic', side_effect=[0., 91.]), \
                    patch.object(run_static.os, 'killpg') as stop, patch.object(run_static.time, 'sleep'):
                result = run_static.supervise_child(child, Mock(),
                    datetime.now(timezone.utc)-timedelta(seconds=1), Path(directory)/'stop.json')
            self.assertTrue(result['process_terminated'])
            self.assertEqual(result['exit_code'], -15)
            stop.assert_called_once_with(123, run_static.signal.SIGTERM)

    def test_already_exited_child_still_cannot_seal_after_registered_deadline(self):
        with tempfile.TemporaryDirectory() as directory:
            child=Mock(); child.poll.return_value=0; child.wait.return_value=0
            stop=Path(directory)/'stop.json'
            result=run_static.supervise_child(child,Mock(),datetime.now(timezone.utc)-timedelta(seconds=1),stop)
            self.assertEqual(result['exit_code'],0)
            self.assertEqual(result['stop_reason'],'BLOCKED_BUDGET')
            self.assertFalse(result['process_terminated'])
            self.assertEqual(json.loads(stop.read_text())['first_blocker'],'BLOCKED_BUDGET')

    def test_new_scope_with_boolean_prerequisites_keeps_original_ledger_and_output_absent(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            selected = self.extension(root, scope='USER_APPROVED_FOUR_ATTEMPT_RECOVERY_RENEWAL',
                                      full_functional_attempts_used=3, full_functional_attempts_limit=4)
            prefix = ''.join(json.dumps(dict(event='registered', mode='diagnostic', attempt=number))+'\n'
                             for number in (1,2,3))
            (root/'attempts.jsonl').write_text(prefix)
            fake = root/'all_pass.json'; fake.write_text(json.dumps(dict(pass_=True)))
            result = self.run_runner(root, '--mode','diagnostic','--binary','/usr/bin/true',
                '--output',str(root/'fourth'),'--run-root',str(root),'--preflight',str(selected),
                '--prerequisites',str(fake))
            self.assertIn('INVALID_FOURTH_PREREQUISITES', result.stderr)
            self.assertFalse((root/'fourth').exists())
            self.assertEqual((root/'attempts.jsonl').read_text(),prefix)

    def mocked_admitted_run(self, root, mode, exit_code=0, output_name=None, attempt=4, functional_error=None,
                            receipt_changes=None, initial_sha=None, output_root=None):
        """只替换昂贵证据/子进程；真实main负责预算、登记和命令模式。"""
        import acceptance_admission
        scope=('USER_APPROVED_STATIC_ENDPOINT_RECOVERY' if attempt >= 8 else
              {4:'USER_APPROVED_FOUR_ATTEMPT_RECOVERY_RENEWAL',
               5:'USER_APPROVED_FIFTH_ATTEMPT_MIDPOINT_REPAIR',
               6:'USER_APPROVED_SIXTH_ATTEMPT_WITNESS_REPAIR',
               7:'USER_APPROVED_SEVENTH_ATTEMPT_STORAGE_EXPANSION'}[attempt])
        start = datetime.now(timezone.utc) - timedelta(seconds=1)
        selected = self.extension(root, scope=scope,
                                  start_utc=start.isoformat(),
                                  deadline_utc=(start+timedelta(hours=48 if attempt >= 8 else 24 if attempt == 7 else 6)).isoformat(),
                                  full_functional_attempts_used=attempt-1, full_functional_attempts_limit=attempt)
        ledger_bytes=(root/'attempts.jsonl').read_bytes()
        initial_sha=initial_sha or hashlib.sha256(b''.join(ledger_bytes.splitlines(keepends=True)[:7])).hexdigest()
        if attempt >= 8:
            receipt=json.loads(selected.read_text())
            receipt.update(authorization_initial_attempts_used=7,original_seven_ledger_sha256=initial_sha,
                prior_ledger_sha256=hashlib.sha256(b''.join(
                    ledger_bytes.splitlines(keepends=True)[:attempt-1])).hexdigest(),source_prefix_sequence=359)
            receipt.update(receipt_changes or {})
            selected.write_text(json.dumps(receipt))
        output = (output_root or root)/(output_name or (str(attempt) if mode == 'diagnostic' else 'strict'))
        frozen = dict(path=str(root/'gate.json'),sha256='a'*64,version_digest='b'*64,
                      binary_sha256=hashlib.sha256(Path('/usr/bin/true').read_bytes()).hexdigest())
        functional = dict(functional_case_identity='c'*64,functional_binary_sha256=frozen['binary_sha256'],
            functional_acceptance_path=str(root/'fourth/functional_acceptance.json'),
            functional_acceptance_sha256='d'*64)
        worker = Mock(); worker.poll.return_value=None; worker.wait.return_value=0
        child = Mock(); child.poll.return_value=exit_code; child.wait.return_value=exit_code
        launches = []
        def launch(argv, **kwargs):
            launches.append((argv, kwargs))
            if '--serve' in argv:
                Path(argv[-1]).touch()
                return worker
            (output/'runner_result.json').write_text(json.dumps(dict(first_blocker='ORIGINAL_SOURCE_FAILURE')))
            return child
        evaluation_process = dict(exit_code=0,process_terminated=False,stop_reason=None,reader_version_unchanged=True)
        evaluation = dict(strict_timing_run_complete=True,static_realtime_gate_pass=False)
        argv = ['run_static.py','--mode',mode,'--binary','/usr/bin/true','--run-root',str(root),
                '--output',str(output),'--preflight',str(selected),'--prerequisites',str(root/'gate.json')]
        if mode == 'strict': argv += ['--functional-case',str(root/'fourth')]
        errors = io.StringIO()
        with patch.object(acceptance_admission,'SEVEN_ATTEMPT_LEDGER_SHA256',initial_sha,create=True), \
                patch.object(sys,'argv',argv), patch.object(acceptance_admission,'verify_prerequisites',return_value=frozen) as gate, \
                patch.object(acceptance_admission,'verify_functional_case',return_value=functional,
                             side_effect=functional_error) as functional_gate, \
                patch.object(acceptance_admission,'verify_strict_report',return_value=evaluation), \
                patch.object(run_static,'version_unchanged',return_value=True), \
                patch.object(run_static,'evaluate_case',return_value=(evaluation_process,evaluation)) as evaluation_gate, \
                patch.object(run_static.subprocess,'Popen',side_effect=launch), \
                patch('storage_budget.StorageBudget') as budget, \
                redirect_stdout(io.StringIO()), redirect_stderr(errors):
            budget.return_value.check.return_value=dict(status='PASS')
            try: result = run_static.main()
            finally: self.mock_stderr = errors.getvalue()
        self.budget_call=budget.call_args
        self.evaluation_call=evaluation_gate.call_args
        self.gate_call=gate.call_args
        self.functional_call=functional_gate.call_args
        return result, output, launches

    def test_mocked_fourth_registers_once_and_fifth_never_launches(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            prefix = ''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n' for i in (1,2,3))
            (root/'attempts.jsonl').write_text(prefix)
            result, output, launches = self.mocked_admitted_run(root,'diagnostic',exit_code=7)
            self.assertEqual(result,7)
            self.assertEqual(len(launches),2)
            self.assertIn('--gtest_filter=ObservedStaticMission.CausalDiagnostic',launches[1][0])
            rows = [json.loads(line) for line in (root/'attempts.jsonl').read_text().splitlines()]
            self.assertEqual([row['attempt'] for row in rows],[1,2,3,4])
            self.assertTrue((root/'attempts.jsonl').read_text().startswith(prefix))
            with self.assertRaises(SystemExit) as rejected:
                self.mocked_admitted_run(root,'diagnostic',output_name='fifth')
            self.assertEqual(rejected.exception.code,2)
            self.assertIn('FUNCTIONAL_ATTEMPT_LIMIT',self.mock_stderr)
            self.assertEqual(len((root/'attempts.jsonl').read_text().splitlines()),4)

    def test_mocked_strict_uses_real_strict_entry_and_never_consumes_functional_attempt(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root/'attempts.jsonl').write_text(''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                                                    for i in (1,2,3,4)))
            result, output, launches = self.mocked_admitted_run(root,'strict',exit_code=1)
            self.assertEqual(result,1)
            self.assertIn('--gtest_filter=ObservedStaticMission.Strict',launches[1][0])
            self.assertEqual(launches[1][1]['env']['CONTACT_OBSERVED_STATIC_MODE'],'strict')
            command = json.loads((output/'command.json').read_text())
            self.assertFalse(command['zero_compute_delay_assumption'])
            self.assertEqual(command['functional_binary_sha256'],command['binary_sha256'])
            report = json.loads((output/'run_summary.json').read_text())
            self.assertTrue(report['strict_timing_run_complete'])
            self.assertFalse(report['static_realtime_gate_pass'])
            self.assertTrue(report['phase_goal_complete'])
            self.assertFalse(report['full_offline_goal_pass'])
            self.assertEqual(report['first_blocker'],'ORIGINAL_SOURCE_FAILURE')
            rows = [json.loads(line) for line in (root/'attempts.jsonl').read_text().splitlines()]
            self.assertEqual(len([row for row in rows if row['mode']=='diagnostic']),4)
            self.assertEqual(rows[-1]['mode'],'strict')
            with self.assertRaises(SystemExit): self.mocked_admitted_run(root,'strict',output_name='strict_again')
            self.assertIn('STRICT_ATTEMPT_LIMIT',self.mock_stderr)
            self.assertEqual(len((root/'attempts.jsonl').read_text().splitlines()),5)

    def test_frozen_binary_or_manifest_change_is_not_accepted_at_process_seal(self):
        import acceptance_admission
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            binary=root/'binary'; binary.write_bytes(b'original')
            gate=root/'gate.json'; gate.write_text(json.dumps(dict(version_members=[acceptance_admission.member(binary)])))
            identity=dict(path=str(gate),sha256=acceptance_admission.sha256(gate))
            original=acceptance_admission.sha256(binary)
            self.assertTrue(run_static.version_unchanged(binary,original,identity))
            binary.write_bytes(b'changed')
            self.assertFalse(run_static.version_unchanged(binary,original,identity))
            binary.write_bytes(b'original'); gate.write_text('{}')
            self.assertFalse(run_static.version_unchanged(binary,original,identity))



    def test_fifth_authorization_registers_once_and_rejects_sixth(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                           for i in range(1,5))
            (root/'attempts.jsonl').write_text(prefix)
            result,output,launches=self.mocked_admitted_run(root,'diagnostic',exit_code=7,attempt=5)
            self.assertEqual(result,7)
            self.assertEqual(len(launches),2)
            self.assertEqual(json.loads((output/'command.json').read_text())['attempt'],5)
            self.assertEqual(self.gate_call.kwargs,dict(attempt=5))
            self.assertEqual(self.gate_call.args[-1],hashlib.sha256(prefix.encode()).hexdigest())
            self.assertTrue((root/'attempts.jsonl').read_text().startswith(prefix))
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'diagnostic',output_name='sixth',attempt=5)
            self.assertIn('FUNCTIONAL_ATTEMPT_LIMIT',self.mock_stderr)
            self.assertEqual(len((root/'attempts.jsonl').read_text().splitlines()),5)

    def test_fifth_scope_rejects_wrong_count_expiry_or_missing_evidence(self):
        for used,limit,numbers,expired,reason in [
                (3,5,range(1,5),False,'INVALID_PREFLIGHT'),
                (4,6,range(1,5),False,'INVALID_PREFLIGHT'),
                (4,5,range(1,4),False,'INVALID_ATTEMPT_LEDGER'),
                (4,5,range(1,5),True,'BLOCKED_BUDGET'),
                (4,5,range(1,5),False,'FIFTH_PREREQUISITES_REQUIRED')]:
            with self.subTest(reason=reason),tempfile.TemporaryDirectory() as directory:
                root=Path(directory)
                selected=self.extension(root,scope='USER_APPROVED_FIFTH_ATTEMPT_MIDPOINT_REPAIR',
                    full_functional_attempts_used=used,full_functional_attempts_limit=limit)
                if expired:
                    receipt=json.loads(selected.read_text());start=datetime.now(timezone.utc)-timedelta(hours=7)
                    receipt.update(start_utc=start.isoformat(),deadline_utc=(start+timedelta(hours=6)).isoformat())
                    selected.write_text(json.dumps(receipt))
                prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n' for i in numbers)
                (root/'attempts.jsonl').write_text(prefix)
                result=self.run_runner(root,'--mode','diagnostic','--binary','/usr/bin/true',
                    '--output',str(root/'fifth'),'--run-root',str(root),'--preflight',str(selected))
                self.assertIn(reason,result.stderr)
                self.assertEqual((root/'attempts.jsonl').read_text(),prefix)
                self.assertFalse((root/'fifth').exists())

    def test_fifth_strict_requires_registered_fifth_and_remains_unique(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            (root/'attempts.jsonl').write_text(''.join(json.dumps(
                dict(event='registered',mode='diagnostic',attempt=i))+'\n' for i in range(1,5)))
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'strict',attempt=5)
            self.assertIn('STRICT_REQUIRES_FUNCTIONAL_PASS',self.mock_stderr)
            with (root/'attempts.jsonl').open('a') as out:
                out.write(json.dumps(dict(event='registered',mode='diagnostic',attempt=5))+'\n')
            result,output,launches=self.mocked_admitted_run(root,'strict',exit_code=1,attempt=5)
            self.assertEqual(result,1)
            self.assertEqual(self.functional_call.kwargs,dict(attempt=5))
            self.assertIn('--gtest_filter=ObservedStaticMission.Strict',launches[1][0])
            self.assertFalse(json.loads((output/'command.json').read_text())['zero_compute_delay_assumption'])
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'strict',output_name='strict_again',attempt=5)
            self.assertIn('STRICT_ATTEMPT_LIMIT',self.mock_stderr)


    def test_sixth_authorization_preserves_five_entries_and_rejects_seventh(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                           for i in range(1,6))
            (root/'attempts.jsonl').write_text(prefix)
            result,output,launches=self.mocked_admitted_run(root,'diagnostic',exit_code=7,attempt=6)
            self.assertEqual(result,7)
            self.assertEqual(json.loads((output/'command.json').read_text())['attempt'],6)
            self.assertTrue((root/'attempts.jsonl').read_text().startswith(prefix))
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'diagnostic',output_name='seventh',attempt=6)
            self.assertIn('FUNCTIONAL_ATTEMPT_LIMIT',self.mock_stderr)
            self.assertEqual(len((root/'attempts.jsonl').read_text().splitlines()),6)

    def test_sixth_strict_requires_completed_sixth_registration(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            (root/'attempts.jsonl').write_text(''.join(json.dumps(
                dict(event='registered',mode='diagnostic',attempt=i))+'\n' for i in range(1,6)))
            with self.assertRaises(SystemExit): self.mocked_admitted_run(root,'strict',attempt=6)
            self.assertIn('STRICT_REQUIRES_FUNCTIONAL_PASS',self.mock_stderr)
            with (root/'attempts.jsonl').open('a') as out:
                out.write(json.dumps(dict(event='registered',mode='diagnostic',attempt=6))+'\n')
            result,output,launches=self.mocked_admitted_run(root,'strict',exit_code=1,attempt=6)
            self.assertEqual(result,1)
            self.assertEqual(self.functional_call.kwargs,dict(attempt=6))
            self.assertFalse(json.loads((output/'command.json').read_text())['zero_compute_delay_assumption'])

    def test_seventh_authorization_preserves_six_entries_and_rejects_eighth(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                           for i in range(1,7))
            (root/'attempts.jsonl').write_text(prefix)
            try:
                result,output,launches=self.mocked_admitted_run(root,'diagnostic',exit_code=7,attempt=7)
            except SystemExit:
                self.fail(self.mock_stderr)
            self.assertEqual(result,7)
            self.assertEqual(len(launches),2)
            command=json.loads((output/'command.json').read_text())
            self.assertEqual(command['attempt'],7)
            authorization=command['authorization_preflight']
            self.assertEqual(datetime.fromisoformat(authorization['deadline_utc'])-
                             datetime.fromisoformat(authorization['start_utc']),timedelta(hours=24))
            self.assertEqual(self.gate_call.kwargs,dict(attempt=7))
            self.assertEqual(self.gate_call.args[-1],hashlib.sha256(prefix.encode()).hexdigest())
            self.assertTrue((root/'attempts.jsonl').read_text().startswith(prefix))
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'diagnostic',output_name='eighth',attempt=7)
            self.assertIn('FUNCTIONAL_ATTEMPT_LIMIT',self.mock_stderr)
            self.assertEqual(len((root/'attempts.jsonl').read_text().splitlines()),7)
            self.assertFalse((root/'eighth').exists())

    def test_seventh_scope_rejects_wrong_clock_count_ledger_or_missing_evidence(self):
        for used,limit,numbers,hours,age,reason in [
                (6,7,range(1,7),6,1,'INVALID_PREFLIGHT'),
                (6,7,range(1,7),23,1,'INVALID_PREFLIGHT'),
                (6,7,range(1,7),25,1,'INVALID_PREFLIGHT'),
                (5,7,range(1,7),24,1,'INVALID_PREFLIGHT'),
                (6,8,range(1,7),24,1,'INVALID_PREFLIGHT'),
                (6,7,range(1,6),24,1,'INVALID_ATTEMPT_LEDGER'),
                (6,7,(1,2,3,4,5,7),24,1,'INVALID_ATTEMPT_LEDGER'),
                (6,7,range(1,7),24,25*3600,'BLOCKED_BUDGET'),
                (6,7,range(1,7),24,1,'SEVENTH_PREREQUISITES_REQUIRED')]:
            with self.subTest(reason=reason,hours=hours),tempfile.TemporaryDirectory() as directory:
                root=Path(directory);start=datetime.now(timezone.utc)-timedelta(seconds=age)
                selected=self.extension(root,scope='USER_APPROVED_SEVENTH_ATTEMPT_STORAGE_EXPANSION',
                    start_utc=start.isoformat(),deadline_utc=(start+timedelta(hours=hours)).isoformat(),
                    full_functional_attempts_used=used,full_functional_attempts_limit=limit)
                prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n' for i in numbers)
                (root/'attempts.jsonl').write_text(prefix)
                result=self.run_runner(root,'--mode','diagnostic','--binary','/usr/bin/true',
                    '--output',str(root/'seventh'),'--run-root',str(root),'--preflight',str(selected))
                self.assertIn(reason,result.stderr)
                self.assertEqual((root/'attempts.jsonl').read_text(),prefix)
                self.assertFalse((root/'seventh').exists())

    def test_old_scopes_keep_their_six_hour_clock(self):
        for scope,attempt in [('USER_APPROVED_SIX_HOUR_REMAINING_ACCEPTANCE',3),
                ('USER_APPROVED_FOUR_ATTEMPT_RECOVERY_RENEWAL',4),
                ('USER_APPROVED_FIFTH_ATTEMPT_MIDPOINT_REPAIR',5),
                ('USER_APPROVED_SIXTH_ATTEMPT_WITNESS_REPAIR',6)]:
            with self.subTest(scope=scope),tempfile.TemporaryDirectory() as directory:
                root=Path(directory);start=datetime.now(timezone.utc)-timedelta(seconds=1)
                selected=self.extension(root,scope=scope,start_utc=start.isoformat(),
                    deadline_utc=(start+timedelta(hours=24)).isoformat(),
                    full_functional_attempts_used=attempt-1,full_functional_attempts_limit=attempt)
                result=self.run_runner(root,'--mode','diagnostic','--binary','/usr/bin/true',
                    '--output',str(root/'rejected'),'--run-root',str(root),'--preflight',str(selected))
                self.assertIn('INVALID_PREFLIGHT',result.stderr)
                self.assertFalse((root/'rejected').exists())
                self.assertFalse((root/'attempts.jsonl').exists())

    def test_seventh_strict_requires_functional_pass_and_remains_unique(self):
        import acceptance_admission
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                           for i in range(1,7))
            (root/'attempts.jsonl').write_text(prefix)
            with self.assertRaises(SystemExit): self.mocked_admitted_run(root,'strict',attempt=7)
            self.assertIn('STRICT_REQUIRES_FUNCTIONAL_PASS',self.mock_stderr)
            with (root/'attempts.jsonl').open('a') as output:
                output.write(json.dumps(dict(event='registered',mode='diagnostic',attempt=7))+'\n')
            original=(root/'attempts.jsonl').read_bytes()
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'strict',attempt=7,
                    functional_error=acceptance_admission.Rejected('FUNCTIONAL_REPORT_NOT_PASS'))
            self.assertIn('STRICT_REQUIRES_FUNCTIONAL_PASS: FUNCTIONAL_REPORT_NOT_PASS',self.mock_stderr)
            self.assertEqual((root/'attempts.jsonl').read_bytes(),original)
            self.assertFalse((root/'strict').exists())
            result,output,launches=self.mocked_admitted_run(root,'strict',exit_code=1,attempt=7)
            self.assertEqual(result,1)
            self.assertEqual(self.functional_call.kwargs,dict(attempt=7))
            self.assertIn('--gtest_filter=ObservedStaticMission.Strict',launches[1][0])
            self.assertFalse(json.loads((output/'command.json').read_text())['zero_compute_delay_assumption'])
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'strict',output_name='strict_again',attempt=7)
            self.assertIn('STRICT_ATTEMPT_LIMIT',self.mock_stderr)

    def test_recovery_scope_appends_after_seven_and_renews_against_actual_ledger(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            original=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                             for i in range(1,8))
            (root/'attempts.jsonl').write_text(original)
            for attempt in (8,9):
                try: result,output,launches=self.mocked_admitted_run(root,'diagnostic',exit_code=7,attempt=attempt)
                except SystemExit: self.fail(self.mock_stderr)
                self.assertEqual(result,7)
                self.assertEqual(json.loads((output/'command.json').read_text())['attempt'],attempt)
                rows=[json.loads(line) for line in (root/'attempts.jsonl').read_text().splitlines()]
                self.assertEqual([row['attempt'] for row in rows],list(range(1,attempt+1)))
                self.assertTrue((root/'attempts.jsonl').read_text().startswith(original))
                with self.assertRaises(SystemExit):
                    self.mocked_admitted_run(root,'diagnostic',attempt=attempt,output_name='stale_'+str(attempt))
                self.assertIn('FUNCTIONAL_ATTEMPT_LIMIT',self.mock_stderr)

    def test_recovery_rejects_unbound_initial_ledger_current_prefix_and_short_source(self):
        for change,reason in [
                (dict(authorization_initial_attempts_used=6),'INVALID_PREFLIGHT'),
                (dict(original_seven_ledger_sha256='0'*64),'INVALID_PREFLIGHT'),
                (dict(prior_ledger_sha256='0'*64),'INVALID_ATTEMPT_LEDGER'),
                (dict(source_prefix_sequence=358),'INVALID_PREFLIGHT'),
                (dict(full_functional_attempts_used=6),'INVALID_PREFLIGHT'),
                (dict(full_functional_attempts_limit=9),'INVALID_PREFLIGHT')]:
            with self.subTest(change=change),tempfile.TemporaryDirectory() as directory:
                root=Path(directory)
                original=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                                 for i in range(1,8))
                (root/'attempts.jsonl').write_text(original)
                with self.assertRaises(SystemExit):
                    self.mocked_admitted_run(root,'diagnostic',attempt=8,receipt_changes=change)
                self.assertIn(reason,self.mock_stderr)
                self.assertEqual((root/'attempts.jsonl').read_text(),original)
                self.assertFalse((root/'8').exists())

    def test_recovery_rejects_changed_original_seven_even_with_fresh_current_prefix(self):
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            original=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                             for i in range(1,8))
            changed=' '+original
            (root/'attempts.jsonl').write_text(changed)
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'diagnostic',attempt=8,
                    initial_sha=hashlib.sha256(original.encode()).hexdigest())
            self.assertIn('INVALID_ATTEMPT_LEDGER',self.mock_stderr)
            self.assertEqual((root/'attempts.jsonl').read_text(),changed)
            self.assertFalse((root/'8').exists())

    def test_recovery_rejects_a_clock_other_than_its_explicit_48_hours(self):
        for hours in (6,24,47,49,72):
            with self.subTest(hours=hours),tempfile.TemporaryDirectory() as directory:
                root=Path(directory)
                (root/'attempts.jsonl').write_text(''.join(json.dumps(dict(
                    event='registered',mode='diagnostic',attempt=i))+'\n' for i in range(1,8)))
                start=datetime.now(timezone.utc)-timedelta(seconds=1)
                with self.assertRaises(SystemExit):
                    self.mocked_admitted_run(root,'diagnostic',attempt=8,receipt_changes=dict(
                        start_utc=start.isoformat(),deadline_utc=(start+timedelta(hours=hours)).isoformat()))
                self.assertIn('INVALID_PREFLIGHT',self.mock_stderr)
                self.assertFalse((root/'8').exists())

    def recovery_authority(self, root, **changes):
        start=datetime.now(timezone.utc)-timedelta(seconds=1)
        clock=dict(start_utc=start.isoformat(),deadline_utc=(start+timedelta(hours=72)).isoformat(),
            work_end_utc=(start+timedelta(hours=72,minutes=-5)).isoformat(),
            scope='AUTHORIZED_OFFLINE_FINAL_REPAIR_AND_FRESH_SOURCE_FUNCTIONAL_STRICT_VIDEO',
            original_50ms_eligibility_unchanged=True)
        clock.update(changes)
        path=root/'authority_clock.json';path.write_text(json.dumps(clock))
        return dict(start_utc=clock['start_utc'],deadline_utc=clock['deadline_utc'],
            authority_clock=dict(path=str(path),bytes=path.stat().st_size,
                sha256=hashlib.sha256(path.read_bytes()).hexdigest()))

    def extended_recovery_authority(self, root):
        """构造隔离的同起点120h边界样本；调用方将固定SHA替换为该样本身份。"""
        changes=self.recovery_authority(root)
        previous=root/'authority_clock.json'
        old=json.loads(previous.read_text())
        previous.rename(root/'previous_clock.json')
        previous=root/'previous_clock.json'
        measurement=root/'complete_time.json'
        measurement.write_text(json.dumps(dict(schema='complete_static_acceptance_time_plan_v2',
            status='BLOCKED_INSUFFICIENT_REMAINING_AUTHORIZED_TIME',
            deadline_utc=old['deadline_utc'],work_end_utc=old['work_end_utc'],required_seconds=273534)))
        def member(path):
            return dict(path=str(path),bytes=path.stat().st_size,
                sha256=hashlib.sha256(path.read_bytes()).hexdigest())
        start=datetime.fromisoformat(old['start_utc'])
        clock=dict(old,schema='original_start_final_acceptance_clock_extension_v1',
            deadline_utc=(start+timedelta(hours=120)).isoformat(),
            work_end_utc=(start+timedelta(hours=120,minutes=-5)).isoformat(),
            previous_clock=member(previous),measured_complete_time=member(measurement),
            authorized_total_hours=120,planning_reserve_seconds=86400,
            status='USER_AUTHORIZED_WALL_CLOCK_EXTENSION_ONLY_NOT_ADMISSION')
        path=root/'authority_clock.json';path.write_text(json.dumps(clock))
        changes.update(start_utc=clock['start_utc'],deadline_utc=clock['deadline_utc'],authority_clock=member(path))
        return changes,clock

    def test_original_start_120_hour_authority_accepts_both_modes(self):
        for mode in ('diagnostic','strict'):
            with self.subTest(mode=mode),tempfile.TemporaryDirectory() as directory:
                root=Path(directory)
                prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                    for i in range(1,10 if mode=='diagnostic' else 11))
                (root/'attempts.jsonl').write_text(prefix)
                changes,clock=self.extended_recovery_authority(root)
                with patch.object(run_static,'ORIGINAL_FINAL_CLOCK_SHA256',clock['previous_clock']['sha256'],create=True), \
                        patch.object(run_static,'EXTENSION_TIME_BASIS_SHA256',clock['measured_complete_time']['sha256'],create=True):
                    try:
                        result,output,launches=self.mocked_admitted_run(root,mode,attempt=10,exit_code=7,
                            receipt_changes=changes)
                    except SystemExit: self.fail(self.mock_stderr)
                self.assertEqual(result,7)
                self.assertEqual(len(launches),2)
                command=json.loads((output/'command.json').read_text())
                self.assertEqual(command['deadline_utc'],clock['deadline_utc'])
                self.assertEqual(command['authorization_preflight']['start_utc'],clock['start_utc'])
                self.assertEqual(json.loads((root/'previous_clock.json').read_text())['start_utc'],clock['start_utc'])
                self.assertTrue((root/'attempts.jsonl').read_text().startswith(prefix))

    def test_original_start_120_hour_authority_rejects_before_registration(self):
        mutations=('profile','previous_missing','previous_ref','previous_tamper','previous_rebound',
            'measurement_missing','measurement_ref','measurement_tamper','measurement_rebound',
            'total','total_float','reserve','reserve_float','status','reset_start','duration','scope','flag',
            'work_end','naive','non_utc','future','expired','seal_reserve','start_mismatch','deadline_mismatch')
        for mode in ('diagnostic','strict'):
            for mutation in mutations:
                with self.subTest(mode=mode,mutation=mutation),tempfile.TemporaryDirectory() as directory:
                    root=Path(directory)
                    original=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                        for i in range(1,10 if mode=='diagnostic' else 11))
                    (root/'attempts.jsonl').write_text(original)
                    changes,clock=self.extended_recovery_authority(root)
                    old_sha=clock['previous_clock']['sha256'];time_sha=clock['measured_complete_time']['sha256']
                    if mutation=='profile': clock['schema']='unapproved_clock_extension'
                    elif mutation.startswith('previous_') or mutation.startswith('measurement_'):
                        field='previous_clock' if mutation.startswith('previous_') else 'measured_complete_time'
                        action=mutation.split('_',1)[1]
                        if action=='missing': del clock[field]
                        elif action=='ref': clock[field]['sha256']='0'*64
                        else:
                            path=Path(clock[field]['path']);path.write_text('{}')
                            if action=='rebound': clock[field].update(bytes=2,sha256=hashlib.sha256(b'{}').hexdigest())
                    elif mutation in ('total','total_float'): clock['authorized_total_hours']=121 if mutation=='total' else 120.0
                    elif mutation in ('reserve','reserve_float'): clock['planning_reserve_seconds']=0 if mutation=='reserve' else 86400.0
                    elif mutation=='status': clock['status']='PASS'
                    elif mutation=='scope': clock['scope']='OTHER'
                    elif mutation=='flag': clock['original_50ms_eligibility_unchanged']=1
                    elif mutation=='work_end': clock['work_end_utc']=clock['deadline_utc']
                    elif mutation in ('reset_start','duration','naive','non_utc','future','expired','seal_reserve'):
                        start=datetime.fromisoformat(clock['start_utc'])
                        if mutation=='reset_start': start+=timedelta(seconds=1)
                        elif mutation=='future': start+=timedelta(hours=1)
                        elif mutation=='expired': start-=timedelta(hours=121)
                        elif mutation=='seal_reserve': start-=timedelta(hours=120,minutes=-2)
                        elif mutation=='non_utc': start=start.astimezone(timezone(timedelta(hours=1)))
                        elif mutation=='naive': start=start.replace(tzinfo=None)
                        hours=144 if mutation=='duration' else 120
                        clock.update(start_utc=start.isoformat(),deadline_utc=(start+timedelta(hours=hours)).isoformat(),
                            work_end_utc=(start+timedelta(hours=hours,minutes=-5)).isoformat())
                    path=root/'authority_clock.json';path.write_text(json.dumps(clock))
                    changes.update(start_utc=clock['start_utc'],deadline_utc=clock['deadline_utc'],
                        authority_clock=dict(path=str(path),bytes=path.stat().st_size,
                            sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
                    if mutation in ('start_mismatch','deadline_mismatch'):
                        field=mutation.removesuffix('_mismatch')+'_utc'
                        changes[field]=(datetime.fromisoformat(changes[field])+timedelta(seconds=1)).isoformat()
                    with patch.object(run_static,'ORIGINAL_FINAL_CLOCK_SHA256',old_sha,create=True), \
                            patch.object(run_static,'EXTENSION_TIME_BASIS_SHA256',time_sha,create=True), \
                            self.assertRaises(SystemExit):
                        self.mocked_admitted_run(root,mode,attempt=10,receipt_changes=changes)
                    self.assertIn('INVALID_PREFLIGHT',self.mock_stderr)
                    self.assertFalse((root/'attempts.lock').exists())
                    self.assertEqual((root/'attempts.jsonl').read_text(),original)
                    self.assertFalse((root/('10' if mode=='diagnostic' else 'strict')).exists())

    def test_recovery_hashed_72_hour_authority_accepts_diagnostic_and_strict(self):
        for mode in ('diagnostic','strict'):
            with self.subTest(mode=mode),tempfile.TemporaryDirectory() as directory:
                root=Path(directory)
                prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                    for i in range(1,10 if mode=='diagnostic' else 11))
                (root/'attempts.jsonl').write_text(prefix)
                changes=self.recovery_authority(root)
                try:
                    result,output,launches=self.mocked_admitted_run(root,mode,attempt=10,exit_code=7,
                        receipt_changes=changes)
                except SystemExit: self.fail(self.mock_stderr)
                self.assertEqual(result,7)
                self.assertEqual(len(launches),2)
                command=json.loads((output/'command.json').read_text())
                self.assertEqual(command['deadline_utc'],changes['deadline_utc'])
                self.assertEqual(command['authorization_preflight']['start_utc'],changes['start_utc'])
                self.assertIn('--gtest_filter=ObservedStaticMission.'+
                    ('CausalDiagnostic' if mode=='diagnostic' else 'Strict'),launches[1][0])
                self.assertTrue((root/'attempts.jsonl').read_text().startswith(prefix))

    def test_recovery_authority_failures_precede_lock_ledger_and_process(self):
        mutations=('badref','missing_ref','invalid_ref','tamper','json','scope','flag','start_mismatch','deadline_mismatch',
            'duration','work_end','work_end_order','naive_start','naive_deadline','naive_work_end',
            'non_utc','future','expired','seal_reserve')
        for mode in ('diagnostic','strict'):
            for mutation in mutations:
                with self.subTest(mode=mode,mutation=mutation),tempfile.TemporaryDirectory() as directory:
                    root=Path(directory)
                    original=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                        for i in range(1,10 if mode=='diagnostic' else 11))
                    (root/'attempts.jsonl').write_text(original)
                    start=datetime.now(timezone.utc)-timedelta(seconds=1)
                    clock_changes={}
                    if mutation=='scope': clock_changes['scope']='OTHER_AUTHORITY'
                    elif mutation=='flag': clock_changes['original_50ms_eligibility_unchanged']=1
                    elif mutation=='duration':
                        clock_changes.update(deadline_utc=(start+timedelta(hours=73)).isoformat(),
                            work_end_utc=(start+timedelta(hours=73,minutes=-5)).isoformat())
                    elif mutation in ('work_end','work_end_order'):
                        clock_changes['work_end_utc']=(start+timedelta(
                            hours=72,minutes=-4 if mutation=='work_end' else 1)).isoformat()
                    elif mutation.startswith('naive_'):
                        field=mutation[6:]+'_utc'
                        clock_changes[field]=(start+timedelta(hours=0 if field=='start_utc' else 72,
                            minutes=-5 if field=='work_end_utc' else 0)).replace(tzinfo=None).isoformat()
                    elif mutation in ('future','expired','seal_reserve','non_utc'):
                        if mutation=='future': start+=timedelta(hours=1)
                        elif mutation=='expired': start-=timedelta(hours=73)
                        elif mutation=='seal_reserve': start-=timedelta(hours=72,minutes=-2)
                        else: start=start.astimezone(timezone(timedelta(hours=1)))
                        clock_changes.update(start_utc=start.isoformat(),
                            deadline_utc=(start+timedelta(hours=72)).isoformat(),
                            work_end_utc=(start+timedelta(hours=72,minutes=-5)).isoformat())
                    changes=self.recovery_authority(root,**clock_changes)
                    if mutation=='badref': changes['authority_clock']['sha256']='0'*64
                    elif mutation=='missing_ref': changes['authority_clock']['path']=str(root/'missing_clock.json')
                    elif mutation=='invalid_ref': changes['authority_clock']=None
                    elif mutation in ('tamper','json'):
                        (root/'authority_clock.json').write_text('{}' if mutation=='tamper' else 'invalid json')
                        if mutation=='json':
                            changes['authority_clock'].update(bytes=(root/'authority_clock.json').stat().st_size,
                                sha256=hashlib.sha256((root/'authority_clock.json').read_bytes()).hexdigest())
                    elif mutation in ('start_mismatch','deadline_mismatch'):
                        field=mutation.removesuffix('_mismatch')+'_utc'
                        changes[field]=(datetime.fromisoformat(changes[field])+timedelta(seconds=1)).isoformat()
                    with self.assertRaises(SystemExit):
                        self.mocked_admitted_run(root,mode,attempt=10,receipt_changes=changes)
                    self.assertIn('INVALID_PREFLIGHT',self.mock_stderr)
                    self.assertFalse((root/'attempts.lock').exists())
                    self.assertEqual((root/'attempts.jsonl').read_text(),original)
                    self.assertFalse((root/('10' if mode=='diagnostic' else 'strict')).exists())

    def routed_storage(self, root, external, scratch=None):
        value=dict(evidence_root=str(external),storage_purpose='STATIC_ACCEPTANCE',source_prefix_sequence=410,
            persistent_cap_bytes=112*1024**3,scratch_cap_bytes=2*1024**3,free_floor_bytes=2*1024**3,
            storage_routing=dict(schema='observed_static_recovery_storage_routing_v1',
                output_roots=dict(diagnostic=str(root),strict=str(external),SOURCE_ONLY=str(external))))
        if scratch is not None: value['scratch_root']=str(scratch)
        return value

    def test_runtime_archive_binds_fresh_marker_command_and_all_child_environments(self):
        import source_archive
        for mode in ('diagnostic','strict'):
            with self.subTest(mode=mode),tempfile.TemporaryDirectory() as directory:
                parent=Path(directory);root=parent/'root';external=parent/'external'
                root.mkdir();external.mkdir()
                prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                    for i in range(1,10 if mode=='diagnostic' else 11))
                (root/'attempts.jsonl').write_text(prefix)
                profile='closed_frame_gzip_v1';markers=[]
                def authorize(output,actual_mode):
                    self.assertEqual(actual_mode,mode)
                    self.assertEqual(list(output.iterdir()),[])
                    self.assertEqual((root/'attempts.jsonl').read_text(),prefix)
                    marker=output/'source_runtime_archive_authorization.json'
                    marker.write_text(json.dumps(dict(case=str(output),mode=mode)))
                    value=dict(path=str(marker),bytes=marker.stat().st_size,
                        sha256=hashlib.sha256(marker.read_bytes()).hexdigest())
                    markers.append(value);return value
                with patch.object(source_archive,'RUNTIME_PROFILE',profile,create=True), \
                        patch.object(source_archive,'authorize_runtime_case',side_effect=authorize,create=True) as activate:
                    result,output,launches=self.mocked_admitted_run(root,mode,attempt=10,exit_code=7,
                        receipt_changes=dict(self.routed_storage(root,external),source_archive_profile=profile),
                        output_root=external if mode=='strict' else root)
                self.assertEqual(result,7);activate.assert_called_once_with(output,mode)
                command=json.loads((output/'command.json').read_text())
                self.assertEqual(command['source_archive_profile'],profile)
                self.assertEqual(command['source_archive_authorization'],markers[0])
                key='CONTACT_OBSERVED_STATIC_SOURCE_ARCHIVE_PROFILE'
                self.assertEqual(command['environment'][key],profile)
                self.assertTrue(all(kwargs['env'][key]==profile for _,kwargs in launches))
                self.assertEqual(self.evaluation_call.args[-1][key],profile)

    def test_runtime_archive_real_authorizer_binds_both_modes_without_source_execution(self):
        import source_archive
        for mode in ('diagnostic','strict'):
            with self.subTest(mode=mode),tempfile.TemporaryDirectory() as directory:
                parent=Path(directory);root=parent/'root';external=parent/'external'
                root.mkdir();external.mkdir()
                prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                    for i in range(1,10 if mode=='diagnostic' else 11))
                (root/'attempts.jsonl').write_text(prefix)
                result,output,launches=self.mocked_admitted_run(root,mode,attempt=10,exit_code=7,
                    receipt_changes=dict(self.routed_storage(root,external),source_archive_profile=source_archive.RUNTIME_PROFILE),
                    output_root=external if mode=='strict' else root)
                self.assertEqual(result,7)
                command=json.loads((output/'command.json').read_text())
                marker=output/source_archive.RUNTIME_MARKER
                self.assertEqual(command['source_archive_authorization'],source_archive.fingerprint(marker))
                value=json.loads(marker.read_text())
                self.assertEqual(value['schema'],'closed_frame_source_authorization_v1')
                self.assertEqual(value['case'],str(output));self.assertEqual(value['mode'],mode)
                self.assertTrue(value['raw_is_temporary_representation']);self.assertFalse(value['mathematical_authority'])
                self.assertEqual(value['runner_pid'],run_static.os.getpid())
                self.assertEqual(command['source_archive_profile'],source_archive.RUNTIME_PROFILE)
                self.assertEqual(len(launches),2)
                self.assertFalse((output/source_archive.RUNTIME_WORKER).exists())

    def test_runtime_archive_expired_start_window_rejects_before_registration(self):
        import source_archive
        for mode in ('diagnostic','strict'):
            for boundary in ('deadline','work_end'):
                with self.subTest(mode=mode,boundary=boundary),tempfile.TemporaryDirectory() as directory:
                    parent=Path(directory);root=parent/'root';external=parent/'external'
                    root.mkdir();external.mkdir()
                    prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                        for i in range(1,10 if mode=='diagnostic' else 11))
                    (root/'attempts.jsonl').write_text(prefix)
                    changes=dict(self.routed_storage(root,external),source_archive_profile=source_archive.RUNTIME_PROFILE)
                    if boundary=='work_end':changes.update(self.recovery_authority(root))
                    advanced=[];actual_authorize=source_archive.authorize_runtime_case
                    def authorize(output,actual_mode):
                        ref=actual_authorize(output,actual_mode)
                        auth=json.loads((root/'extension.json').read_text())
                        if boundary=='work_end':
                            target=json.loads(Path(auth['authority_clock']['path']).read_text())['work_end_utc']
                            self.assertLess(datetime.fromisoformat(target),datetime.fromisoformat(auth['deadline_utc']))
                        else:target=auth['deadline_utc']
                        advanced.append(datetime.fromisoformat(target));return ref
                    with patch.object(run_static,'datetime',wraps=datetime) as clock, \
                            patch.object(source_archive,'authorize_runtime_case',side_effect=authorize), \
                            self.assertRaises(SystemExit):
                        clock.now.side_effect=lambda zone:advanced[-1] if advanced else datetime.now(zone)
                        self.mocked_admitted_run(root,mode,attempt=10,exit_code=7,receipt_changes=changes,
                            output_root=external if mode=='strict' else root)
                    self.assertIn('BLOCKED_BUDGET',self.mock_stderr)
                    self.assertEqual((root/'attempts.jsonl').read_text(),prefix)
                    output=(external if mode=='strict' else root)/('strict' if mode=='strict' else '10')
                    self.assertTrue((output/source_archive.RUNTIME_MARKER).is_file())
                    self.assertFalse((output/'command.json').exists())
                    self.assertFalse((output/'proof_worker.log').exists())

    def test_runtime_archive_profile_requires_explicit_routed_recovery(self):
        import source_archive
        for mutation in ('unknown','none','bool','unrouted','not_recovery'):
            with self.subTest(mutation=mutation),tempfile.TemporaryDirectory() as directory:
                parent=Path(directory);root=parent/'root';external=parent/'external'
                root.mkdir();external.mkdir()
                prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                    for i in range(1,10))
                (root/'attempts.jsonl').write_text(prefix)
                changes=self.routed_storage(root,external) if mutation!='unrouted' else {}
                changes['source_archive_profile']={'unknown':'other','none':None,'bool':True}.get(mutation,'closed_frame_gzip_v1')
                if mutation=='not_recovery': changes['scope']='USER_APPROVED_SEVENTH_ATTEMPT_STORAGE_EXPANSION'
                with patch.object(source_archive,'RUNTIME_PROFILE','closed_frame_gzip_v1',create=True), \
                        patch.object(source_archive,'authorize_runtime_case',create=True) as activate, \
                        self.assertRaises(SystemExit):
                    self.mocked_admitted_run(root,'diagnostic',attempt=10,receipt_changes=changes)
                self.assertFalse((root/'attempts.lock').exists());activate.assert_not_called()
                self.assertEqual((root/'attempts.jsonl').read_text(),prefix)
                self.assertFalse((root/'10').exists())

    def test_runtime_archive_marker_failure_precedes_registration_and_process(self):
        import source_archive
        for mode in ('diagnostic','strict'):
            for mutation in ('error','outside','badfp'):
                with self.subTest(mode=mode,mutation=mutation),tempfile.TemporaryDirectory() as directory:
                    parent=Path(directory);root=parent/'root';external=parent/'external'
                    root.mkdir();external.mkdir()
                    prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                        for i in range(1,10 if mode=='diagnostic' else 11))
                    (root/'attempts.jsonl').write_text(prefix)
                    def authorize(output,actual_mode):
                        if mutation=='error': raise ValueError('EXCLUSIVE_MARKER_FAILED')
                        marker=(root if mutation=='outside' else output)/'source_runtime_archive_authorization.json'
                        marker.write_text('{}')
                        return dict(path=str(marker),bytes=2,sha256='0'*64 if mutation=='badfp' else hashlib.sha256(b'{}').hexdigest())
                    with patch.object(source_archive,'RUNTIME_PROFILE','closed_frame_gzip_v1',create=True), \
                            patch.object(source_archive,'authorize_runtime_case',side_effect=authorize,create=True), \
                            self.assertRaises(SystemExit):
                        self.mocked_admitted_run(root,mode,attempt=10,receipt_changes=dict(
                            self.routed_storage(root,external),source_archive_profile='closed_frame_gzip_v1'),
                            output_root=external if mode=='strict' else root)
                    self.assertIn('INVALID_SOURCE_ARCHIVE_AUTHORIZATION',self.mock_stderr)
                    self.assertEqual((root/'attempts.jsonl').read_text(),prefix)
                    output=(root if mode=='diagnostic' else external)/('10' if mode=='diagnostic' else 'strict')
                    self.assertFalse((output/'command.json').exists())
                    self.assertFalse((output/'proof_worker.log').exists())

    def test_runtime_archive_missing_profile_preserves_legacy_fields_and_environment(self):
        import source_archive
        import os
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                for i in range(1,10))
            (root/'attempts.jsonl').write_text(prefix)
            key='CONTACT_OBSERVED_STATIC_SOURCE_ARCHIVE_PROFILE'
            with patch.dict(os.environ,{key:'legacy_inherited_value'}), \
                    patch.object(source_archive,'authorize_runtime_case',create=True) as activate:
                result,output,launches=self.mocked_admitted_run(root,'diagnostic',attempt=10,exit_code=7)
            self.assertEqual(result,7);activate.assert_not_called()
            command=json.loads((output/'command.json').read_text())
            self.assertNotIn('source_archive_profile',command)
            self.assertNotIn('source_archive_authorization',command)
            self.assertNotIn(key,command['environment'])
            self.assertTrue(all(kwargs['env'][key]=='legacy_inherited_value' for _,kwargs in launches))
            self.assertFalse((output/'source_runtime_archive_authorization.json').exists())

    def test_authorized_scratch_is_actual_tmp_ipc_and_budget_for_both_modes(self):
        for mode in ('diagnostic','strict'):
            with self.subTest(mode=mode),tempfile.TemporaryDirectory() as directory:
                parent=Path(directory);root=parent/'root';external=parent/'ext'
                root.mkdir();external.mkdir();scratch=external/'scratch';scratch.mkdir()
                old=root/'scratch';old.mkdir();(old/'retained.bin').write_bytes(b'original scratch evidence')
                prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                    for i in range(1,10 if mode=='diagnostic' else 11))
                (root/'attempts.jsonl').write_text(prefix)
                changes=self.routed_storage(root,external,scratch)
                changes.update(self.recovery_authority(root))
                result,output,launches=self.mocked_admitted_run(root,mode,attempt=10,exit_code=7,
                    receipt_changes=changes,output_root=root if mode=='diagnostic' else external)
                self.assertEqual(result,7)
                self.assertEqual(self.budget_call.kwargs['scratch_root'],str(scratch))
                self.assertEqual(self.budget_call.kwargs['scratch_cap_bytes'],2*1024**3)
                self.assertEqual(self.budget_call.kwargs['persistent_cap_bytes'],112*1024**3)
                environments=[options['env'] for _,options in launches]+[self.evaluation_call.args[-1]]
                for environment in environments:
                    for key in ('TMPDIR','TMP','TEMP','CONTACT_OBSERVED_STATIC_SCRATCH_ROOT'):
                        self.assertEqual(environment[key],str(scratch))
                    self.assertEqual(Path(environment['CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET']).parent,scratch)
                command=json.loads((output/'command.json').read_text())
                self.assertEqual(command['scratch_root'],str(scratch))
                for key in ('TMPDIR','TMP','TEMP','CONTACT_OBSERVED_STATIC_SCRATCH_ROOT'):
                    self.assertEqual(command['environment'][key],str(scratch))
                self.assertEqual((old/'retained.bin').read_bytes(),b'original scratch evidence')
                self.assertTrue((root/'attempts.jsonl').read_text().startswith(prefix))

    def test_routed_legacy_without_scratch_member_keeps_original_tmp_path(self):
        with tempfile.TemporaryDirectory() as directory:
            parent=Path(directory);root=parent/'root';external=parent/'ext';root.mkdir();external.mkdir()
            (root/'attempts.jsonl').write_text(''.join(json.dumps(dict(event='registered',mode='diagnostic',
                attempt=i))+'\n' for i in range(1,10)))
            result,output,launches=self.mocked_admitted_run(root,'diagnostic',attempt=10,exit_code=7,
                receipt_changes=self.routed_storage(root,external))
            self.assertEqual(result,7)
            self.assertEqual(launches[0][1]['env']['TMPDIR'],str(root/'scratch'))
            self.assertNotIn('scratch_root',json.loads((output/'command.json').read_text()))

    def test_authorized_scratch_cannot_hold_persistent_output_or_overlong_ipc(self):
        for mutation in ('persistent_output','long_socket'):
            with self.subTest(mutation=mutation),tempfile.TemporaryDirectory() as directory:
                parent=Path(directory);root=parent/'root';external=parent/'ext';root.mkdir();external.mkdir()
                scratch=external/('scratch' if mutation=='persistent_output' else 's'*100);scratch.mkdir()
                prefix=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                    for i in range(1,11));(root/'attempts.jsonl').write_text(prefix)
                with self.assertRaises(SystemExit):
                    self.mocked_admitted_run(root,'strict',attempt=10,
                        receipt_changes=self.routed_storage(root,external,scratch),
                        output_root=scratch if mutation=='persistent_output' else external)
                self.assertIn('INVALID_PREFLIGHT',self.mock_stderr)
                self.assertFalse((root/'attempts.lock').exists())
                self.assertEqual((root/'attempts.jsonl').read_text(),prefix)
                self.assertFalse((scratch/'strict').exists())
                self.assertFalse((external/'strict').exists())

    def test_recovery_strict_keeps_functional_identity_and_unique_original_registration(self):
        import acceptance_admission
        with tempfile.TemporaryDirectory() as directory:
            root=Path(directory)
            original=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n'
                             for i in range(1,9))
            (root/'attempts.jsonl').write_text(original)
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'strict',attempt=8,
                    functional_error=acceptance_admission.Rejected('FUNCTIONAL_REPORT_NOT_PASS'))
            self.assertIn('FUNCTIONAL_REPORT_NOT_PASS',self.mock_stderr)
            self.assertEqual((root/'attempts.jsonl').read_text(),original)
            try: result,output,launches=self.mocked_admitted_run(root,'strict',attempt=8,exit_code=1)
            except SystemExit: self.fail(self.mock_stderr)
            self.assertEqual(result,1)
            self.assertIn('--gtest_filter=ObservedStaticMission.Strict',launches[1][0])
            self.assertFalse(json.loads((output/'command.json').read_text())['zero_compute_delay_assumption'])
            with self.assertRaises(SystemExit):
                self.mocked_admitted_run(root,'strict',attempt=8,output_name='strict_again')
            self.assertIn('STRICT_ATTEMPT_LIMIT',self.mock_stderr)


if __name__ == '__main__':
    unittest.main()

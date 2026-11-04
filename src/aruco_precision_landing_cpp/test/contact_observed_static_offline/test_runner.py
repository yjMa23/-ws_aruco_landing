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

    def mocked_admitted_run(self, root, mode, exit_code=0, output_name=None, attempt=4):
        """只替换昂贵证据/子进程；真实main负责预算、登记和命令模式。"""
        import acceptance_admission
        scope='USER_APPROVED_FOUR_ATTEMPT_RECOVERY_RENEWAL' if attempt==4 else 'USER_APPROVED_FIFTH_ATTEMPT_MIDPOINT_REPAIR'
        selected = self.extension(root, scope=scope,
                                  full_functional_attempts_used=attempt-1, full_functional_attempts_limit=attempt)
        output = root/(output_name or (str(attempt) if mode == 'diagnostic' else 'strict'))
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
        with patch.object(sys,'argv',argv), patch.object(acceptance_admission,'verify_prerequisites',return_value=frozen) as gate, \
                patch.object(acceptance_admission,'verify_functional_case',return_value=functional) as functional_gate, \
                patch.object(acceptance_admission,'verify_strict_report',return_value=evaluation), \
                patch.object(run_static,'version_unchanged',return_value=True), \
                patch.object(run_static,'evaluate_case',return_value=(evaluation_process,evaluation)), \
                patch.object(run_static.subprocess,'Popen',side_effect=launch), \
                patch('storage_budget.StorageBudget') as budget, \
                redirect_stdout(io.StringIO()), redirect_stderr(errors):
            budget.return_value.check.return_value=dict(status='PASS')
            try: result = run_static.main()
            finally: self.mock_stderr = errors.getvalue()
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


if __name__ == '__main__':
    unittest.main()

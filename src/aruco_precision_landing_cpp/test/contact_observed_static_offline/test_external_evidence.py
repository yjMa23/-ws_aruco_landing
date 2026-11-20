"""Build-only storage/path regression; fixtures never represent real admission PASS."""
from contextlib import redirect_stderr
import io
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch
import acceptance_admission as admission
import storage_budget as storage
from test_runner import StaticRunnerTest

class ExternalEvidence(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(); self.addCleanup(self.temp.cleanup)
        parent=Path(self.temp.name); self.root=parent/'ledger'; self.root.mkdir(); self.external=parent/'evidence'; self.external.mkdir()
    def budget(self, **options):
        return storage.StorageBudget(self.root,evidence_root=self.external,persistent_cap_bytes=100,scratch_cap_bytes=30,free_floor_bytes=20,seal_bytes=10,**options)
    def test_aggregate_both_roots_and_no_nested_double_count(self):
        (self.root/'old').write_bytes(b'x'*40); (self.external/'new').write_bytes(b'x'*35)
        with patch.object(storage.os,'statvfs',return_value=SimpleNamespace(f_bavail=1000,f_frsize=1)):
            budget=self.budget(); self.assertEqual(budget.check(next_bytes=15)['persistent_bytes'],75)
            with self.assertRaises(storage.StorageBlocked) as error: budget.check(next_bytes=16)
            self.assertEqual(error.exception.detail['reason'],'persistent_cap')
            nested=self.root/'nested'; nested.mkdir(); (nested/'member').write_bytes(b'x'*5)
            guard=storage.StorageBudget(self.root,evidence_root=nested,seal_bytes=0,free_floor_bytes=0)
            self.assertEqual(guard.check(next_bytes=0)['persistent_bytes'],45)
    def test_free_is_checked_on_actual_sink_filesystem_and_scratch_stays_ledger(self):
        def filesystem(path): return SimpleNamespace(f_bavail=1000 if Path(path).is_relative_to(self.root) else 39,f_frsize=1)
        with patch.object(storage.os,'statvfs',side_effect=filesystem):
            guard=self.budget()
            with self.assertRaises(storage.StorageBlocked) as error: guard.check(next_bytes=10)
            self.assertEqual(error.exception.detail['reason'],'free_floor')
            self.assertEqual(guard.check(next_bytes=10,sink=self.root)['free_bytes'],1000)
            self.assertEqual(guard.check(next_bytes=10,scratch=True)['free_bytes'],1000)
    def test_symlink_root_and_post_gate_root_replacement_cannot_escape(self):
        link=self.root.parent/'alias'; link.symlink_to(self.external,target_is_directory=True)
        with self.assertRaises(ValueError): storage.StorageBudget(self.root,evidence_root=link)
        guard=self.budget(); self.external.rmdir(); self.external.symlink_to(self.root,target_is_directory=True)
        with self.assertRaises(storage.StorageBlocked): guard.check(next_bytes=0)
    def test_only_explicit_recovery_receipt_authorizes_external_root(self):
        receipt=dict(scope=admission.RECOVERY_SCOPE,evidence_root=str(self.external))
        self.assertEqual(admission.authorized_evidence_root(self.root,receipt),self.external)
        self.assertEqual(admission.authorized_evidence_root(self.root),self.root)
        for value in (dict(receipt,scope='USER_APPROVED_SEVENTH_ATTEMPT_STORAGE_EXPANSION'),dict(receipt,evidence_root='relative')):
            with self.assertRaises(admission.Rejected): admission.authorized_evidence_root(self.root,value)
    def test_external_runner_is_bound_in_ledger_command_and_environment(self):
        original=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n' for i in range(1,8)); (self.root/'attempts.jsonl').write_text(original)
        helper=StaticRunnerTest(); result,output,launches=helper.mocked_admitted_run(self.root,'diagnostic',exit_code=7,attempt=8,output_name=str(self.external/'functional'),receipt_changes=dict(evidence_root=str(self.external)))
        self.assertEqual(result,7); self.assertEqual(len(launches),2)
        command=json.loads((output/'command.json').read_text()); ledger=json.loads((self.root/'attempts.jsonl').read_text().splitlines()[-1])
        self.assertTrue((self.root/'attempts.jsonl').read_text().startswith(original))
        for value in (command,ledger): self.assertEqual(value['evidence_root'],str(self.external))
        self.assertEqual(command['authorization_preflight']['evidence_root'],str(self.external))
        self.assertEqual(command['environment']['CONTACT_OBSERVED_STATIC_RUN_ROOT'],str(self.root))
        self.assertEqual(command['environment']['CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT'],str(self.external))
        self.assertEqual(command['environment']['TMPDIR'],str(self.root/'scratch'))
        socket=Path(command['environment']['CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET'])
        self.assertEqual(socket.parent,self.root/'scratch')
        for _,kwargs in launches:self.assertEqual(kwargs['env']['TMPDIR'],str(self.root/'scratch'))
    def test_external_output_without_authorization_still_rejected_before_registration(self):
        original=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n' for i in range(1,8)); (self.root/'attempts.jsonl').write_text(original)
        helper=StaticRunnerTest()
        with redirect_stderr(io.StringIO()),self.assertRaises(SystemExit): helper.mocked_admitted_run(self.root,'diagnostic',exit_code=7,attempt=8,output_name=str(self.external/'rejected'))
        self.assertEqual((self.root/'attempts.jsonl').read_text(),original); self.assertFalse((self.external/'rejected').exists())


class ExternalIdentity(ExternalEvidence):
    def test_strict_functional_identity_binds_the_authorized_external_registration(self):
        case=self.external/'functional'; case.mkdir(); (case/'functional_acceptance.json').write_text('{}')
        frozen=dict(version_digest='b'*64); reference=dict(evidence_root=str(self.external))
        command=dict(prerequisites=frozen,attempt=8,binary_sha256=admission.sha256('/usr/bin/true'),
            evidence_root=str(self.external),authorization_preflight=reference,
            environment=dict(CONTACT_OBSERVED_STATIC_RUN_ROOT=str(self.root),CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT=str(self.external)))
        (case/'command.json').write_text(json.dumps(command))
        ledger=[dict(attempt=i) for i in range(1,8)]+[dict(attempt=8,output=str(case),prerequisites=frozen,evidence_root=str(self.external),authorization_preflight=reference)]
        authorization=dict(scope=admission.RECOVERY_SCOPE,evidence_root=str(self.external),authorization_initial_attempts_used=7,
            original_seven_ledger_sha256=admission.SEVEN_ATTEMPT_LEDGER_SHA256,full_functional_attempts_used=7,
            full_functional_attempts_limit=8,source_prefix_sequence=359,prior_ledger_sha256='a'*64)
        with patch.object(admission,'verify_functional_report',return_value=dict(case_identity='f'*64)):
            result=admission.verify_functional_case(case,self.root,Path('/usr/bin/true'),frozen,ledger,attempt=8,authorization=authorization)
            self.assertEqual(result['functional_evidence_root'],str(self.external))
            for field in ('evidence_root','authorization_preflight','environment'):
                bad=dict(command); bad[field]=str(self.root) if field=='evidence_root' else {}
                (case/'command.json').write_text(json.dumps(bad))
                with self.assertRaises(admission.Rejected): admission.verify_functional_case(case,self.root,Path('/usr/bin/true'),frozen,ledger,attempt=8,authorization=authorization)
            (case/'command.json').write_text(json.dumps(command))
            with self.assertRaises(admission.Rejected): admission.verify_functional_case(case,self.root,Path('/usr/bin/true'),frozen,ledger,attempt=8,authorization=dict(authorization,evidence_root=str(self.root)))
    def test_strict_output_remains_inside_ledger_even_with_external_functional_root(self):
        (self.root/'attempts.jsonl').write_text(''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n' for i in range(1,9)))
        original=(self.root/'attempts.jsonl').read_bytes(); helper=StaticRunnerTest()
        with self.assertRaises(SystemExit): helper.mocked_admitted_run(self.root,'strict',attempt=8,output_name=str(self.external/'strict'),receipt_changes=dict(evidence_root=str(self.external)))
        self.assertEqual((self.root/'attempts.jsonl').read_bytes(),original)
    def test_case_budget_rejects_arbitrary_env_and_matches_command_preflight_roots(self):
        import hashlib
        case=self.external/'functional'; case.mkdir()
        receipt=dict(scope=admission.RECOVERY_SCOPE,status='PASS',run_root=str(self.root),evidence_root=str(self.external))
        preflight=self.root/'unit_preflight.json'; preflight.write_text(json.dumps(receipt))
        command=dict(cwd=str(case),run_root=str(self.root),evidence_root=str(self.external),
            environment=dict(CONTACT_OBSERVED_STATIC_RUN_ROOT=str(self.root),CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT=str(self.external)),
            authorization_preflight=dict(path=str(preflight),sha256=hashlib.sha256(preflight.read_bytes()).hexdigest(),evidence_root=str(self.external)))
        (case/'command.json').write_text(json.dumps(command))
        guard=storage.budget_for_case(case,run_root=self.root,evidence_root=self.external)
        self.assertEqual(guard.run_root,self.root); self.assertEqual(guard.evidence_root,self.external); self.assertEqual(guard.sink_root,case)
        with self.assertRaises(ValueError): storage.budget_for_case(case,run_root=self.external)
        command['environment']['CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT']=str(self.root)
        (case/'command.json').write_text(json.dumps(command))
        with self.assertRaises(ValueError): storage.budget_for_case(case)
        prefix=self.root/'source_prefix'; prefix.mkdir()
        with patch.dict('os.environ',CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT=str(self.external)):
            old=storage.budget_for_case(prefix); self.assertEqual(old.evidence_root,self.root)
        with self.assertRaises(ValueError): storage.budget_for_case(prefix,run_root=self.root,evidence_root=self.external)

if __name__=='__main__': unittest.main()

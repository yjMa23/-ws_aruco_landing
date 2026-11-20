"""Regression for independent review; unit fixtures grant no real admission."""
from contextlib import redirect_stderr
import io,json,os
from pathlib import Path
import tempfile,unittest
from unittest.mock import patch
import acceptance_admission as admission
import storage_budget as storage
import test_runner
# 原预算报告的固定legacy合同；不读取历史实现或build-only基线副本。
LEGACY_BUDGET_REPORT_KEYS = frozenset({
    'persistent_bytes', 'scratch_bytes', 'free_bytes', 'persistent_cap_bytes',
    'scratch_cap_bytes', 'free_floor_bytes', 'next_bytes', 'inflight_bytes',
    'seal_bytes', 'required_free_bytes', 'status',
})
class ReviewBoundaries(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory();self.addCleanup(self.temp.cleanup)
        parent=Path(self.temp.name);self.root=parent/'ledger';self.root.mkdir();self.evidence=parent/'external';self.evidence.mkdir()
    def seed(self,count=3):
        (self.root/'attempts.jsonl').write_text(''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=i))+'\n' for i in range(1,count+1)))
    def test_default_reports_have_exact_original_keys(self):
        self.assertEqual(set(storage.StorageBudget(self.root).check(next_bytes=0)), LEGACY_BUDGET_REPORT_KEYS)
    def test_default_runner_keeps_original_keys_argv_and_removes_inherited_external_env(self):
        self.seed();helper=test_runner.StaticRunnerTest()
        with patch.dict(os.environ,CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT=str(self.evidence)):
            code,output,launches=helper.mocked_admitted_run(self.root,'diagnostic',exit_code=7)
        self.assertEqual(code,7);command=json.loads((output/'command.json').read_text());registration=json.loads((self.root/'attempts.jsonl').read_text().splitlines()[-1])
        self.assertNotIn('evidence_root',command);self.assertNotIn('run_root',command);self.assertNotIn('evidence_root',registration)
        self.assertEqual(set(command['authorization_preflight']),{'path','sha256','status','scope','start_utc','deadline_utc'})
        self.assertNotIn('CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT',command['environment'])
        self.assertEqual(command['environment']['TMPDIR'],str(self.root/'tmp'))
        self.assertNotIn('--run-root',command['proof_worker_argv']);self.assertNotIn('--evidence-root',command['proof_worker_argv'])
        for _,kwargs in launches:self.assertNotIn('CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT',kwargs['env'])
    def test_default_functional_identity_has_exact_original_keys(self):
        import test_acceptance_admission
        helper=test_acceptance_admission.AdmissionTest();helper.setUp();self.addCleanup(helper.doCleanups)
        case,frozen,rows=helper.functional_case()
        with patch.object(admission,'verify_functional_report',return_value=dict(case_identity='f'*64)):
            value=admission.verify_functional_case(case,helper.root,helper.binary,frozen,rows)
        self.assertEqual(set(value),{'functional_case_identity','functional_binary_sha256','functional_acceptance_path','functional_acceptance_sha256'})
    def test_no_command_cannot_enable_external_worker_roots(self):
        case=self.root/'prefix';case.mkdir()
        with self.assertRaises(ValueError):storage.budget_for_case(case,run_root=self.root,evidence_root=self.evidence)
        with patch.dict(os.environ,CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT=str(self.evidence)):
            guard=storage.budget_for_case(case);self.assertEqual(guard.run_root,self.root);self.assertEqual(guard.evidence_root,self.root)
    def test_standalone_explicit_ledger_cannot_seal_an_outside_case(self):
        case=self.evidence/'prefix';case.mkdir()
        with self.assertRaises(ValueError):storage.budget_for_case(case,run_root=self.root)
    def test_external_persistent_sink_cannot_be_scratch(self):
        scratch=self.root/'scratch';scratch.mkdir();sink=scratch/'strict'
        with self.assertRaises(ValueError):storage.StorageBudget(self.root,evidence_root=self.evidence,sink_root=sink)
        guard=storage.StorageBudget(self.root,evidence_root=self.evidence)
        with self.assertRaises(storage.StorageBlocked):guard.check(next_bytes=0,sink=sink)
        self.assertEqual(storage.StorageBudget(self.root).check(next_bytes=0)['scratch_bytes'],0)
    def test_external_strict_scratch_rejected_before_ledger_write(self):
        self.seed(8);before=(self.root/'attempts.jsonl').read_bytes();helper=test_runner.StaticRunnerTest()
        with redirect_stderr(io.StringIO()),self.assertRaises(SystemExit):
            helper.mocked_admitted_run(self.root,'strict',attempt=8,output_name='scratch/strict',receipt_changes=dict(evidence_root=str(self.evidence)))
        self.assertEqual((self.root/'attempts.jsonl').read_bytes(),before);self.assertFalse((self.root/'scratch/strict').exists())
if __name__=='__main__':unittest.main()

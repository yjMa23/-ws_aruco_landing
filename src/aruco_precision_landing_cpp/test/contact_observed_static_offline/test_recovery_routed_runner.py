"""The real runner main is tested with mocked children; no Source/reader process."""
import copy
import json
from pathlib import Path
import unittest
from unittest.mock import patch
from test_recovery_storage_routing import HERE, GIB
import test_recovery_storage_routing as fixture
import test_runner as legacy


class RoutedRunnerTest(unittest.TestCase):
    def setUp(self):
        fixture.RecoveryRoutingTest.setUp(self)
        resource_path=fixture.RESOURCE
        context=patch.object(legacy.run_static,'HERE',resource_path)
        context.start();self.addCleanup(context.stop)

    def initial_ledger(self):
        data=''.join(json.dumps(dict(event='registered',mode='diagnostic',attempt=t))+'\n' for t in range(1,9))
        (self.root/'attempts.jsonl').write_text(data)
        return data

    def changes(self):
        return {k:copy.deepcopy(self.auth[k]) for k in ['evidence_root','source_prefix_sequence','persistent_cap_bytes',
            'scratch_cap_bytes','free_floor_bytes','storage_purpose','storage_routing']}

    def test_actual_main_appends9_at_R_then_unique_strict_at_EXT(self):
        original=self.initial_ledger();runner=legacy.StaticRunnerTest()
        result,case,launches=runner.mocked_admitted_run(self.root,'diagnostic',exit_code=7,attempt=9,receipt_changes=self.changes())
        self.assertEqual(result,7);self.assertEqual(case,self.root/'9')
        cmd=json.loads((case/'command.json').read_text());self.assertTrue(cmd['full_functional_attempt'])
        self.assertEqual(cmd['mode'],'diagnostic');self.assertTrue((self.root/'attempts.jsonl').read_text().startswith(original))
        # The actual main still calls the functional gate before the only strict registration.
        result,case,_=runner.mocked_admitted_run(self.root,'strict',exit_code=1,attempt=9,
            output_name=str(self.ext/'strict_1'),receipt_changes=self.changes())
        self.assertEqual(case,self.ext/'strict_1');self.assertEqual(result,1)
        self.assertEqual(runner.functional_call.kwargs['attempt'],9)
        self.assertTrue(json.loads((case/'command.json').read_text())['full_functional_attempt'])
        with self.assertRaises(SystemExit):runner.mocked_admitted_run(self.root,'strict',attempt=9,
            output_name=str(self.ext/'strict_again'),receipt_changes=self.changes())
        self.assertIn('STRICT_ATTEMPT_LIMIT',runner.mock_stderr)

    def test_old_external_diagnostic_path_cannot_consume_new_reverse_plan(self):
        original=self.initial_ledger();runner=legacy.StaticRunnerTest()
        with self.assertRaises(SystemExit):runner.mocked_admitted_run(self.root,'diagnostic',attempt=9,
            output_name=str(self.ext/'diagnostic_9'),receipt_changes=self.changes())
        self.assertIn('INVALID_PREFLIGHT',runner.mock_stderr)
        self.assertEqual((self.root/'attempts.jsonl').read_text(),original)
        self.assertFalse((self.ext/'diagnostic_9').exists())

    def test_source_only_preflight_cannot_launch_actual_main_or_register9(self):
        original=self.initial_ledger();runner=legacy.StaticRunnerTest();changes=self.changes()
        changes.update(status='PASS_STORAGE_PREFLIGHT_ONLY',storage_purpose='SOURCE_ONLY',full_functional_attempt=False)
        with self.assertRaises(SystemExit):runner.mocked_admitted_run(self.root,'diagnostic',attempt=9,receipt_changes=changes)
        self.assertIn('INVALID_PREFLIGHT',runner.mock_stderr)
        self.assertEqual((self.root/'attempts.jsonl').read_text(),original)
        self.assertFalse((self.root/'9').exists())


if __name__=='__main__':unittest.main(verbosity=2)

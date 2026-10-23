import json
from pathlib import Path
import tempfile
import unittest
from run_probe import run


class RunnerTests(unittest.TestCase):
    def fixture(self, directory, body):
        binary = directory/'toy_child'
        binary.write_text('#!/usr/bin/env python3\n'+body)
        binary.chmod(0o700)
        inputs = directory/'input';inputs.write_text('retained input\n')
        return binary, inputs, directory/'result'

    def test_success_and_failed_process_preserve_same_receipt_contract(self):
        for code in (0, 3):
            with self.subTest(code=code), tempfile.TemporaryDirectory() as temporary:
                directory = Path(temporary)
                binary, inputs, target = self.fixture(directory,
                    'import sys\nprint("prefix", flush=True)\nprint("diagnostic", file=sys.stderr)\nsys.exit('+str(code)+')\n')
                self.assertEqual(run(binary, inputs, target, 'joint', 'screen', 5), code)
                receipt = json.loads((target/'exit.json').read_text())
                self.assertEqual(receipt['exit_code'], code)
                self.assertFalse(receipt['timed_out'])
                self.assertFalse(receipt['adoptable'])
                self.assertEqual((target/'raw.jsonl').read_text(), 'prefix\n')
                self.assertGreater(receipt['outer_s'], 0)
                with self.assertRaises(FileExistsError):
                    run(binary, inputs, target, 'joint', 'screen', 5)

    def test_timeout_preserves_prefix_and_reaps_child_without_adoption(self):
        with tempfile.TemporaryDirectory() as temporary:
            binary, inputs, target = self.fixture(Path(temporary),
                'import time\nprint("prefix", flush=True)\ntime.sleep(30)\n')
            self.assertEqual(run(binary, inputs, target, 'joint', 'screen', .1), 1)
            receipt = json.loads((target/'exit.json').read_text())
            self.assertTrue(receipt['timed_out'])
            self.assertLess(receipt['exit_code'], 0)
            self.assertFalse(receipt['adoptable'])
            self.assertEqual((target/'raw.jsonl').read_text(), 'prefix\n')


if __name__ == '__main__':
    unittest.main()

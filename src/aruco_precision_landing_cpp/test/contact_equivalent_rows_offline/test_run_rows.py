import json
from pathlib import Path
import tempfile
import unittest
from run_rows import run


class RunnerChecks(unittest.TestCase):
    def fixture(self,directory,body):
        binary=directory/'child';binary.write_text('#!/usr/bin/env python3\n'+body);binary.chmod(0o700)
        inputs=directory/'input';inputs.write_text('original input\n')
        identity=directory/'identity';identity.write_text('original identity\n')
        return binary,inputs,identity,directory/'output'

    def test_success_and_failure_preserve_output_identity_and_exclusive_receipts(self):
        for code in(0,1):
            with self.subTest(code=code),tempfile.TemporaryDirectory()as directory:
                values=self.fixture(Path(directory),'import sys\nprint("raw prefix",flush=True)\nprint("cause",file=sys.stderr)\nsys.exit('+str(code)+')\n')
                self.assertEqual(run(*values,5),code)
                receipt=json.loads((values[-1]/'exit.json').read_text());command=json.loads((values[-1]/'command.json').read_text())
                self.assertEqual(receipt['exit_code'],code);self.assertFalse(receipt['timed_out']);self.assertFalse(receipt['adoptable'])
                self.assertEqual(command['argv'],[str(values[0]),'--battery',str(values[2])])
                self.assertEqual((values[-1]/'raw.jsonl').read_text(),'raw prefix\n')
                self.assertGreater(receipt['outer_s'],0)
                with self.assertRaises(FileExistsError):run(*values,5)

    def test_timeout_keeps_all_prefixes_and_reaps_without_adoption(self):
        with tempfile.TemporaryDirectory()as directory:
            values=self.fixture(Path(directory),'import time\nprint("raw prefix",flush=True)\ntime.sleep(30)\n')
            self.assertEqual(run(*values,.15),1)
            receipt=json.loads((values[-1]/'exit.json').read_text())
            self.assertTrue(receipt['timed_out']);self.assertLess(receipt['exit_code'],0);self.assertFalse(receipt['adoptable'])
            self.assertEqual((values[-1]/'raw.jsonl').read_text(),'raw prefix\n')

    def test_invalid_deadline_creates_no_run_directory(self):
        with tempfile.TemporaryDirectory()as directory:
            values=self.fixture(Path(directory),'')
            for timeout in(0,-1,float('nan'),float('inf'),3601):
                with self.subTest(timeout=timeout),self.assertRaises(ValueError):run(*values,timeout)
                self.assertFalse(values[-1].exists())

    def test_startup_failure_retains_explicit_terminal_receipt(self):
        for kind in('permission','format','missing_input'):
            with self.subTest(kind=kind),tempfile.TemporaryDirectory()as directory:
                values=list(self.fixture(Path(directory),'print("unused")\n'))
                if kind=='permission':values[0].chmod(0o600)
                elif kind=='format':values[0].write_text('invalid executable format\n')
                else:values[1]=Path(directory)/'absent_input'
                self.assertEqual(run(*values,5),1)
                receipt=json.loads((values[-1]/'exit.json').read_text())
                self.assertIsNone(receipt['exit_code']);self.assertIsNotNone(receipt['failure'])
                self.assertFalse(receipt['adoptable']);self.assertGreater(receipt['outer_s'],0)
                self.assertTrue((values[-1]/'command.json').exists())


if __name__=='__main__':unittest.main()

"""Small real LP regressions and corrupted-witness rejection."""
import json
import lzma
from pathlib import Path
import contextlib
import io
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

import numpy as np
from scipy.optimize import linprog
from bounded_harmonic import LP_OPTIONS
from qualify_tree_budget import constant_witness
import run_fixed_channel


class NumericalQualificationTest(unittest.TestCase):
    def test_original_support_and_phase1_matrices(self):
        fixture = Path(__file__).with_name('numerical_failure_fixtures.json.xz')
        with lzma.open(fixture, 'rt') as stream:
            records = json.load(stream)
        self.assertEqual({r['stage'] for r in records}, {'support', 'phase1'})
        for record in records:
            with self.subTest(stage=record['stage']):
                result = linprog(record['c'], A_ub=record['A_ub'], b_ub=record['b_ub'],
                                 bounds=record['bounds'], method='highs-ds', options=LP_OPTIONS)
                self.assertTrue(result.success, result.message)
                self.assertLessEqual(max(np.array(record['A_ub'])@result.x-np.array(record['b_ub'])), 1e-9)

    def test_constant_witness_and_inconsistent_history(self):
        job = dict(noise=[.01]*5, values=[[0., .001, -.001]]*5)
        self.assertIsNotNone(constant_witness(job, 2))
        job['values'][2] = [0., .1]
        self.assertIsNone(constant_witness(job, 2))

    def test_invalid_noise_and_outside_box_rejected(self):
        job = dict(noise=[.01]*5, values=[[1001.]*4]*5)
        with self.assertRaises(AssertionError): constant_witness(job, 2)

    def test_solver_failure_keeps_original_lp_and_partial_tree(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            job = dict(times=[0., .1, .2, .3], values=[[0.]*4]*5,
                       noise=[.01]*5, origin=.3, raw_supported=True)
            (root/'input.json').write_text(json.dumps(job))
            argv = ['run_fixed_channel', '--input', str(root/'input.json'), '--channel', '2',
                    '--output', str(root/'case')]
            failure = SimpleNamespace(success=False, status=4, message='injected operational failure')
            with patch.object(sys, 'argv', argv), patch.object(run_fixed_channel.model, 'linprog', return_value=failure):
                with contextlib.redirect_stdout(io.StringIO()):
                    self.assertEqual(run_fixed_channel.main(), 1)
            with lzma.open(root/'case/failure_lp.json.xz', 'rt') as stream:
                record = json.load(stream)
            self.assertEqual(record['status'], 4)
            self.assertEqual(record['nodes'], [])
            self.assertEqual(record['interval'], [.1, 3.])
            self.assertEqual(np.shape(record['A_ub']), (8, 5))
            self.assertFalse(json.loads((root/'case/summary.json').read_text())['operational_pass'])
        job['noise'][2] = -.01
        with self.assertRaises(AssertionError): constant_witness(job, 2)


if __name__ == '__main__':
    unittest.main()

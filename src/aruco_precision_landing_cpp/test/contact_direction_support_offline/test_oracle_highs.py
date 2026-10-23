"""Synthetic discovery/certificate tests; no real development query runs here."""
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import numpy as np
from scipy.optimize import OptimizeResult
import oracle_highs as h


class HighsOracle(unittest.TestCase):
    problem = dict(columns=2, a=[1., 0., 0., 1., -1., 0., 0., -1.], b=[.5, .25, 1., 1.])

    def test_original_complete_matrix_and_exact_bound(self):
        result = h.discover(self.problem, [1., 1.])
        self.assertTrue(result['valid'])
        self.assertGreaterEqual(F(result['bound']), F(3, 4))
        self.assertLess(F(result['bound'])-F(3, 4), F(1, 10**12))
        self.assertEqual(len(result['dual']), 4)
        self.assertIn('marginals', result['highs_raw']['lower'])
        self.assertEqual(result['highs_raw']['lower']['residual'], ['+Infinity']*2)
        json.dumps(result, allow_nan=False)

    def test_frozen_method_bounds_and_options(self):
        with patch.object(h, 'linprog', wraps=h.linprog) as solver:
            h.discover(self.problem, [1., 1.])
        self.assertEqual(solver.call_count, 1)
        self.assertEqual(solver.call_args.kwargs['bounds'], [(None, None)]*2)
        self.assertEqual(solver.call_args.kwargs['method'], 'highs-ds')
        self.assertEqual(solver.call_args.kwargs['options'], h.OPTIONS)

    def test_negative_and_nonfinite_raw_dual_rejected(self):
        for marginal in [np.array([1e-300]*4), np.array([float('nan')]*4)]:
            raw = OptimizeResult(success=True, status=0, nit=1, x=np.zeros(2),
                                 ineqlin=OptimizeResult(marginals=marginal))
            with patch.object(h, 'linprog', return_value=raw):
                result = h.discover(self.problem, [1., 1.])
            self.assertFalse(result['valid'])
            self.assertIsNone(result['bound'])
            self.assertEqual(result['highs_raw']['status'], 0)
            json.dumps(h.raw_json(result), allow_nan=False)

    def test_infeasible_retains_original_failure(self):
        result = h.discover(dict(columns=1, a=[1., -1.], b=[0., -1.]), [1.])
        self.assertFalse(result['valid'])
        self.assertNotEqual(result['status'], 0)
        self.assertIsNone(result['bound'])
        self.assertIn('message', result['highs_raw'])

    def test_bad_shape_and_nonfinite_inputs_rejected(self):
        with self.assertRaises((AssertionError, ValueError)):
            h.discover(dict(columns=2, a=[1.], b=[]), [1., 1.])
        with self.assertRaises(AssertionError):
            h.discover(self.problem, [float('nan'), 1.])

    def test_nonfinite_encoding_preserves_sign_and_nan(self):
        self.assertEqual(h.raw_json([float('inf'), -float('inf'), float('nan')]),
                         ['+Infinity', '-Infinity', 'NaN'])

    def test_historical_contract_snapshot_survives_current_document_edits(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            run = root / 'run'
            (run/'highs_contracts').mkdir(parents=True)
            current = root/'docs/reference/contract.md'
            current.parent.mkdir(parents=True)
            original = b'frozen before execution\n'
            snapshot = run/'highs_contracts/contract.md'
            snapshot.write_bytes(original)
            protocol = dict(contract_sha256={'docs/reference/contract.md': hashlib.sha256(original).hexdigest()})
            current.write_bytes(b'new transfer contract appended\n')
            h.check_contracts(run, protocol)
            snapshot.write_bytes(b'corrupted historical snapshot\n')
            with self.assertRaises(AssertionError):
                h.check_contracts(run, protocol)
            snapshot.unlink()
            with self.assertRaises(FileNotFoundError):
                h.check_contracts(run, protocol)


if __name__ == '__main__':
    unittest.main()

"""Synthetic certificate transfer, provenance and no-LP contract checks."""
import ast
import copy
from fractions import Fraction as F
from pathlib import Path
import unittest
import transfer_current_witness as t


class CurrentWitnessTransfer(unittest.TestCase):
    def fixture(self):
        p = dict(columns=2, a=[1., 0., 1., 0., -1., 0., 0., 1., 0., -1.], b=[.5, 1., 1., 1., 1.])
        spec = dict(amplitude=0.)
        model = dict(problem=p, index=0, key=[0, 0, 0, 0], rhs_revision=2, spec=spec, initial_rows=1,
                     samples=1, row_caps=[0.], interval=None, matrix_sha256=t.matrix_sha(p))
        source = dict(record='current_query_proof', episode=0, axis=0, axis_generation=0, leaf=0,
                      frame_id=193, rhs_revision=2, spec=spec, initial_rows=1, samples=1,
                      row_caps=[0.], interval=None, query_time=1009., time=1009., observed_clock=1009.,
                      supports=[dict(derivative=0, sign=1, tau=0., rows=[0, 3], weights=[1., 2.], q=[1., 2.], backend=None)])
        dual = [1., -1e-20, 0., 2., 0.]
        old = dict(valid=False, status=0, primal=[.5, 1.], dual=dual, negative_dual_count=1,
                   bound=None, certified_bound=None, highs_raw=dict(success=True, status=0,
                   ineqlin=dict(marginals=[-v for v in dual])))
        record = dict(id=0, matrix=0, context=dict(leaf=0, axis=0, derivative=0, branch=0, sign=1, control=0),
                      q=[1.0001, 2.], result=old, matrix_sha256=t.matrix_sha(p), objective_pad=0., additive=[0., 0.])
        return record, model, source

    def test_transfer_recomputes_new_q_and_retains_original_failure(self):
        record, model, source = self.fixture()
        before = copy.deepcopy(record)
        out = t.transfer(record, model, source)
        self.assertEqual(record, before)
        self.assertEqual(out['result']['discovery_result'], before['result'])
        self.assertTrue(out['result']['valid'])
        self.assertGreaterEqual(F(out['result']['bound']), F(5, 2)+F(record['q'][0])-1)
        self.assertEqual(out['result']['transfer']['selected_source'], 'ORIGINAL_SPARSE')
        self.assertEqual(out['result']['dual'][1], 0.)

    def test_wrong_version_clock_and_nonendpoint_rejected(self):
        for field in ['version', 'clock', 'endpoint', 'raw_status']:
            record, model, source = self.fixture()
            if field == 'version':
                source['rhs_revision'] += 1
            elif field == 'clock':
                source['query_time'] += 1.
            elif field == 'endpoint':
                record['context']['control'] = 1
            else:
                record['result']['status'] = 1
            with self.assertRaises(AssertionError):
                t.transfer(record, model, source)

    def test_negative_old_certificate_never_clipped(self):
        record, model, source = self.fixture()
        source['supports'][0]['weights'][0] = -1e-100
        with self.assertRaisesRegex(AssertionError, 'negative existing'):
            t.transfer(record, model, source)

    def test_valid_backend_mapping_and_negative_backend_ignored(self):
        for dual in [[1.], [-1e-100]]:
            record, model, source = self.fixture()
            source['supports'][0]['backend'] = dict(valid=True, status=0, dual=dual)
            out = t.transfer(record, model, source)
            candidates = out['result']['transfer']['candidates']
            self.assertEqual(len(candidates), 2 if dual[0] >= 0 else 1)
            if len(candidates) == 2:
                self.assertEqual(candidates[1]['dual'], [1., 0., 0., 0., 0.])

    def test_no_solver_import_or_call(self):
        tree = ast.parse(Path(t.__file__).read_text())
        imports = [node.module for node in ast.walk(tree) if isinstance(node, ast.ImportFrom)]
        self.assertFalse(any(name and ('scipy' in name or 'oracle_highs' in name or 'subprocess' in name) for name in imports))
        calls = [node.func.id for node in ast.walk(tree) if isinstance(node, ast.Call) and isinstance(node.func, ast.Name)]
        self.assertNotIn('linprog', calls)


if __name__ == '__main__':
    unittest.main()

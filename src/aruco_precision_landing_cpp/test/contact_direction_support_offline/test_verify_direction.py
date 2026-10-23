"""Positive and corrupted certificates for the independent direction reader."""
import copy
from fractions import Fraction as F
import math
import hashlib
import json
import lzma
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from verify_direction import feasible_lower, matrix_sha256, problem_sha256, verify, verify_support


def fixture():
    problem = dict(columns=2, a=[1., 0.], b=[.5])
    return dict(problem=problem, matrix_sha256=matrix_sha256(problem), q=[1., 1.],
                result=dict(valid=True, status=0, bound=1.5, primal=[.5, 1.], dual=[1.]))


class IndependentDirectionTest(unittest.TestCase):
    def test_exact_support_and_lower(self):
        record = fixture()
        result = verify(record)
        self.assertTrue(result['pass'])
        self.assertTrue(result['constraint_identity_checked'])
        self.assertEqual(result['lower_exact'], '3/2')
        self.assertEqual(result['gap_exact'], '0')
        self.assertEqual(result['residual_l1_exact'], '1')

    def test_non_diagonal_polytope(self):
        record = fixture()
        record['problem']['a'] = [1., 1.]
        record['matrix_sha256'] = matrix_sha256(record['problem'])
        record['result'].update(bound=.5, primal=[.25, .25])
        self.assertTrue(verify(record)['pass'])

    def test_seven_dimensions(self):
        problem = dict(columns=7, a=[float(i == j) for i in range(7) for j in range(7)],
                       b=[i/16 for i in range(7)])
        record = dict(q=[2.]*7, matrix_sha256=matrix_sha256(problem),
                      result=dict(valid=True, status=0, bound=2*sum(problem['b']),
                                  primal=list(problem['b']), dual=[2.]*7))
        self.assertTrue(verify_support(problem, record)['pass'])

    def test_feasible_interior_primal_with_rank_deficient_nearby_faces(self):
        problem = dict(columns=7, a=[float(i == j) for i in range(6) for j in range(7)], b=[.5]*6)
        record = dict(q=[1.]*6+[0.], matrix_sha256=matrix_sha256(problem),
                      result=dict(valid=True, status=0, bound=3.,
                                  primal=[.5-1e-10]*6+[0.], dual=[1.]*6))
        report = verify_support(problem, record)
        self.assertTrue(report['pass'])
        self.assertEqual(report['lower_method'], 'binary64_primal')
        self.assertEqual(report['nearby_face_rank'], 6)
        self.assertEqual(report['nearby_face_zero_columns'], [6])
        self.assertEqual(report['attempted_vertices'], 0)

    def test_negative_support_is_retained(self):
        record = fixture()
        record['problem']['b'] = [-.5]
        record['matrix_sha256'] = matrix_sha256(record['problem'])
        record['q'] = [1., 0.]
        record['result'].update(bound=-.5, primal=[-.5, 0.])
        self.assertEqual(verify(record)['upper'], -.5)
        self.assertTrue(verify(record)['pass'])

    def test_canonical_problem_hash(self):
        record = fixture()
        del record['matrix_sha256']
        record['problem_sha256'] = problem_sha256(record['problem'])
        self.assertTrue(verify(record)['constraint_identity_checked'])
        record['problem_sha256'] = '0'*64
        with self.assertRaisesRegex(ValueError, 'JSON SHA'):
            verify(record)

    def test_reject_wrong_matrix_sha(self):
        record = fixture()
        record['problem']['b'][0] = .25
        with self.assertRaisesRegex(ValueError, 'constraint SHA'):
            verify(record)

    def test_reject_negative_raw_multiplier(self):
        record = fixture()
        record['result']['dual'] = [-1e-300]
        with self.assertRaisesRegex(ValueError, 'negative raw dual'):
            verify(record)

    def test_reject_underbound(self):
        record = fixture()
        record['result']['bound'] = math.nextafter(1.5, -math.inf)
        with self.assertRaisesRegex(ValueError, 'upper underbounds'):
            verify(record)

    def test_interval_objective_and_additive(self):
        record = fixture()
        record.update(controls=[[.875, 1.125], [1., 1.]], additive=[-.25, .25],
                      objective_pad=.125, upper=1.875)
        self.assertTrue(verify(record)['pass'])
        record['objective_pad'] = .0625
        with self.assertRaisesRegex(ValueError, 'interval underbound'):
            verify(record)
        record['objective_pad'] = .125
        record['upper'] = math.nextafter(1.875, -math.inf)
        with self.assertRaisesRegex(ValueError, 'final control upper'):
            verify(record)

    def test_reject_nonfinite_fields(self):
        for target, key in [('record', 'q'), ('result', 'primal'), ('result', 'dual')]:
            for value in (math.nan, math.inf, -math.inf):
                with self.subTest(target=target, key=key, value=value):
                    record = fixture()
                    (record if target == 'record' else record['result'])[key][0] = value
                    with self.assertRaisesRegex(ValueError, 'nonfinite'):
                        verify(record)
        record = fixture()
        record['result']['bound'] = math.nan
        with self.assertRaisesRegex(ValueError, 'nonfinite'):
            verify(record)
        record = fixture()
        record['problem']['a'][0] = math.inf
        with self.assertRaisesRegex(ValueError, 'nonfinite'):
            verify(record)

    def test_reject_infeasible_lower_witness(self):
        for point in ([F(3, 4), F(0)], [F(0), F(2)]):
            with self.assertRaises(ValueError):
                feasible_lower(fixture()['problem'], [F(1), F(1)], point)

    def test_empty_problem_cannot_certify_tightness(self):
        record = fixture()
        record['problem']['b'] = [-2.]
        record['matrix_sha256'] = matrix_sha256(record['problem'])
        record['q'] = [1., 0.]
        record['result'].update(bound=-2., primal=[-2., 0.])
        result = verify(record)
        self.assertFalse(result['pass'])
        self.assertEqual(result['reason'], 'NO_EXACT_FEASIBLE_NEARBY_VERTEX')

    def test_valid_but_loose_certificate_fails(self):
        record = fixture()
        record['result']['bound'] = 2.
        result = verify(record)
        self.assertFalse(result['pass'])
        self.assertEqual(result['reason'], 'TIGHTNESS_GAP')

    def test_reject_solver_failure_and_shape(self):
        for changes in (dict(status=1), dict(valid=False), dict(dual=[]), dict(primal=[0.])):
            record = copy.deepcopy(fixture())
            record['result'].update(changes)
            with self.assertRaises(ValueError):
                verify(record)

    def test_minimal_schema(self):
        record = fixture()
        record['result']['certified_bound'] = record['result'].pop('bound')
        self.assertTrue(verify(record)['pass'])

    def test_timed_out_rejected_but_slow_oracle_not_source_qualified(self):
        record = fixture()
        record['timed_out'] = True
        with self.assertRaisesRegex(ValueError, 'timed out'):
            verify(record)
        record['timed_out'] = False
        record['result']['total_s'] = .051
        report = verify(record)
        self.assertTrue(report['pass'])
        self.assertFalse(report['source_gate_pass'])
        self.assertFalse(report['timing_deadline_evaluated_here'])
        record['result']['total_s'] = -1.
        with self.assertRaisesRegex(ValueError, 'timing'):
            verify(record)

    def test_compressed_matrices_cli(self):
        record = fixture()
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            with lzma.open(root/'matrices.json.xz', 'wt') as target:
                json.dump([record.pop('problem')], target)
            record.update(id=0, matrix=0)
            with lzma.open(root/'raw.jsonl.xz', 'wt') as target:
                target.write(json.dumps(record)+'\n')
            result = subprocess.run([sys.executable, str(Path(__file__).with_name('verify_direction.py')),
                                     '--matrices', str(root/'matrices.json.xz'),
                                     '--raw', str(root/'raw.jsonl.xz'), '--output', str(root/'report.json')],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            report = json.loads((root/'report.json').read_text())
            self.assertTrue(report['pass_math'])
            self.assertEqual(report['inputs_sha256']['raw'], hashlib.sha256((root/'raw.jsonl.xz').read_bytes()).hexdigest())
            self.assertEqual(report['inputs_sha256']['matrices'], hashlib.sha256((root/'matrices.json.xz').read_bytes()).hexdigest())

    def test_cli_bad_certificate_still_writes_every_query(self):
        bad, good = fixture(), fixture()
        bad['result']['dual'] = [-1e-300]
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            records = [dict(id=0, **bad), dict(id=1, **good)]
            (root/'raw.jsonl').write_text(''.join(json.dumps(x)+'\n' for x in records))
            result = subprocess.run([sys.executable, str(Path(__file__).with_name('verify_direction.py')),
                                     '--raw', str(root/'raw.jsonl'), '--output', str(root/'report.json')],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 1, result.stderr)
            report = json.loads((root/'report.json').read_text())
            self.assertFalse(report['pass_math'])
            self.assertEqual([x['id'] for x in report['proofs']], [0, 1])
            self.assertEqual(report['proofs'][0]['error_type'], 'ValueError')
            self.assertFalse(report['proofs'][0]['pass'])
            self.assertTrue(report['proofs'][1]['pass'])


if __name__ == '__main__':
    unittest.main()

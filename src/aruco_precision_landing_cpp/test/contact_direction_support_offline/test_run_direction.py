"""Fixed-query construction checks independent of the numerical backend."""
from fractions import Fraction as F
import unittest
from run_direction import matrix_sha, requests, upward


class DirectionConstruction(unittest.TestCase):
    def test_outward_conversion_and_nonfinite(self):
        for v in (F(1, 3), F(-1, 3), F(0), F(2)**-1075):
            self.assertGreaterEqual(F(upward(v)), v)
        with self.assertRaises(OverflowError):
            upward(F(2)**2048)

    def test_backend_has_original_implicit_box_and_full_model_stays_bound(self):
        context = dict(index=0, episode=0, axis=0, generation=0, leaf=0,
                       rhs_revision=0, spec={'scale': [1, 1]})
        p = dict(columns=2, a=[1., 1., 1., 0., -1., 0., 0., 1., 0., -1., -1., -1.],
                 b=[.1, 1., 1., 1., 1., .1])
        model = dict(problem=p, initial_rows=1, rhs_revision=0, spec=context['spec'])
        powers = {(0, 0, 0, 'q', j): [[float(j), float(j)]]*8 for j in range(2)}
        powers[(0, 0, 0, 'a', 1)] = [[0., 0.]]*8
        cs = [dict(context, axis=a, index=a) for a in range(6)]
        ps = {(a, *k[1:]): v for a in range(6) for k, v in powers.items()}
        models = {(0, a, 0, 0): model for a in range(6)}
        result = list(requests(models, cs, ps, True))
        self.assertEqual(len(result), 6)
        for record in result:
            self.assertEqual(record['problem'], dict(columns=2, a=[1., 1., -1., -1.], b=[.1, .1]))
            self.assertEqual(record['matrix_sha256'], matrix_sha(p))
            self.assertEqual(record['context']['control'], 1)
        self.assertEqual(len(p['b']), 6)
        models[(0, 0, 0, 0)] = dict(model, rhs_revision=1)
        with self.assertRaises(AssertionError):
            list(requests(models, cs, ps, True))


if __name__ == '__main__':
    unittest.main()

"""独立解析函数、精确线性代数与错误证书反例验证有向矩阵算子。"""
import copy
from fractions import Fraction as F
import unittest
import mpmath as mp
from dyadic_interval import make_interval
import validated_matrix as m

I = make_interval(112)
mp.mp.dps = 90


def scalar(x):
    value = F(x)
    return mp.mpf(value.numerator)/value.denominator


class ValidatedMatrixTest(unittest.TestCase):
    def check_analytic(self, interval, value):
        error = mp.mpf('1e-75')
        self.assertLessEqual(scalar(interval.lo), value+error)
        self.assertGreaterEqual(scalar(interval.hi), value-error)

    def test_scalar_and_interval_time_exponentials(self):
        for t in [I(F(1, 100)), I(0, F(1, 100))]:
            proof = m.exp_pair([[F(1, 8)]], t, I)
            for stamp in [t.lo, (t.lo+t.hi)/2, t.hi]:
                self.check_analytic(proof['forward'][0][0], mp.exp(scalar(stamp)/8))
                self.check_analytic(proof['inverse'][0][0], mp.exp(-scalar(stamp)/8))
            self.assertTrue(m.verify_exp_pair([[F(1, 8)]], t, proof, I))

    def test_rotation_damping_and_nonnormal_shear(self):
        t = I(F(1, 100)); stamp = scalar(F(1, 100))
        proof = m.exp_pair([[-2, -30], [30, -2]], t, I)
        expected = mp.exp(-2*stamp)*mp.matrix([[mp.cos(30*stamp), -mp.sin(30*stamp)],
                                               [mp.sin(30*stamp), mp.cos(30*stamp)]])
        for j in range(2):
            for k in range(2): self.check_analytic(proof['forward'][j][k], expected[j, k])
        product = m.matmul(proof['forward'], proof['inverse'], I)
        self.assertTrue(all(product[j][k].contains(int(j == k)) for j in range(2) for k in range(2)))
        shear = m.exp_pair([[-2, 100], [0, -3]], I(F(1, 1000)), I)
        t = scalar(F(1, 1000))
        self.check_analytic(shear['forward'][0][1], 100*(mp.exp(-2*t)-mp.exp(-3*t)))

    def test_inverse_and_reframe_preserve_correlated_set(self):
        a = [[I(1), I(2)], [I(0), I(1)]]; r = [I(-1, 1), I(-1, 1)]
        frame = [[1, 2], [0, 1]]
        proof = m.reframe(a, r, I, frame=frame)
        self.assertEqual([x.exact() for x in proof['coordinates']], [x.exact() for x in r])
        self.assertTrue(m.verify_reframe(a, r, proof, I))
        self.assertTrue(m.verify_reframe(a, r, m.encoded(proof), I))
        # 若先折成A*r的axis box再换框架，第一坐标会被错误膨胀到[-5,5]。
        self.assertEqual(proof['coordinates'][0].lo, -1)
        self.assertEqual(proof['coordinates'][0].hi, 1)
        inverse = m.checked_inverse(frame, I)
        product = m.matmul(inverse['inverse'], m.matrix(frame, I), I)
        self.assertTrue(all(product[j][k].contains(int(j == k)) for j in range(2) for k in range(2)))

    def test_thirteen_dimensional_frame_and_inverse_residual(self):
        a = [[I(int(j == k)) for k in range(13)] for j in range(13)]
        a[0][3] = I(F(1, 1024)); a[3][0] = I(F(-1, 4096))
        r = [I(-F(1, 2**30), F(1, 2**30)) for _ in range(13)]
        proof = m.reframe(a, r, I)
        self.assertTrue(m.verify_reframe(a, r, proof, I))
        # 全13维逆的误差由原矩阵有向残差认证，不依赖浮点QR正交性。
        self.assertLess(proof['certificate']['inverse']['residual_norm'].hi, F(1, 10**12))
        self.assertEqual(len(proof['coordinates']), 13)

    def test_verification_uses_certificate_candidate_without_float_inverse(self):
        from unittest.mock import patch
        proof = m.reframe([[1, 2], [0, 1]], [I(-1, 1), I(-1, 1)], I)
        with patch.object(m.np.linalg, 'inv', side_effect=AssertionError('must verify stored candidate')):
            self.assertTrue(m.verify_reframe([[1, 2], [0, 1]], [I(-1, 1), I(-1, 1)], m.encoded(proof), I))

    def test_bad_domain_singular_frame_and_corrupt_certificates_reject(self):
        for a, t, reason in [([[1]], I(-1, 0), 'MATRIX_NEGATIVE_TIME'),
                             ([[1]], I(1), 'MATRIX_EXP_NORM_DOMAIN'),
                             ([[I(0, 1)]], I(0), 'MATRIX_NOT_EXACT_POINT')]:
            with self.assertRaisesRegex(m.MatrixRejected, reason): m.exp_pair(a, t, I)
        with self.assertRaises(m.MatrixRejected): m.checked_inverse([[1, 1], [1, 1]], I)
        with self.assertRaises(m.MatrixRejected): m.reframe([[1, 0], [0, 1]], [I(0), I(0)], I, frame=[[0, 0], [0, 0]])
        proof = m.exp_pair([[F(1, 8)]], I(F(1, 100)), I)
        bad = copy.deepcopy(proof); bad['forward'][0][0] = I(0)
        with self.assertRaisesRegex(m.MatrixRejected, 'MATRIX_EXP_CERTIFICATE_MISMATCH'):
            m.verify_exp_pair([[F(1, 8)]], I(F(1, 100)), bad, I)
        proof = m.reframe([[1, 2], [0, 1]], [I(-1, 1), I(-1, 1)], I)
        bad = copy.deepcopy(proof); bad['coordinates'][0] = I(0)
        with self.assertRaisesRegex(m.MatrixRejected, 'MATRIX_REFRAME_CERTIFICATE_MISMATCH'):
            m.verify_reframe([[1, 2], [0, 1]], [I(-1, 1), I(-1, 1)], bad, I)


if __name__ == '__main__':
    unittest.main()

"""Directed mathematical and trace-contract checks in Python isolation mode."""
import importlib.util
import math
from pathlib import Path
import unittest

spec = importlib.util.spec_from_file_location("analyze", Path(__file__).with_name("analyze.py"))
a = importlib.util.module_from_spec(spec)
spec.loader.exec_module(a)


class ReachabilityTest(unittest.TestCase):
    def test_static_gap_sign_and_units(self):
        d = a.deck({"heave": [0]*3, "roll": [0]*3}, 1001, (0, .01, 0))
        state = {"p_com_ned_m": [0, 0, -.201], "v_com_ned_mps": [.02, 0, .003],
                 "quaternion_wxyz": [1, 0, 0, 0], "omega_body_frd_radps": [0]*3}
        result, err = a.foot_metrics(state, d)
        self.assertAlmostEqual(err, 0.)
        for g, vn, vt in zip(*(result[k] for k in a.METRICS)):
            self.assertAlmostEqual(g, .004)
            self.assertAlmostEqual(vn, -.003)
            self.assertAlmostEqual(vt, .02)
        wrong = dict(result, vn_mps=[.003]*4)
        with self.assertRaisesRegex(ValueError, "independent foot geometry"):
            a.audit_state(state, d, wrong)

    def test_rotating_plane_finite_difference_and_offset_acceleration(self):
        scene = {"heave": [.01, .5, .15], "roll": [.026, .45, .1]}
        offset = (0, .01, 0)
        state = {"p_com_ned_m": [0, .07, -.201], "v_com_ned_mps": [0]*3,
                 "quaternion_wxyz": [1, 0, 0, 0], "omega_body_frd_radps": [0]*3}
        t, h = 1001., .0001
        d = a.deck(scene, t, offset)
        before, after = [a.deck(scene, ti, offset) for ti in (t-h, t+h)]
        phi = .026*math.sin(.45+.1)
        self.assertAlmostEqual(d["pt"][1], -.01*math.cos(phi))
        self.assertAlmostEqual(d["pt"][2], .01*math.sin(.5+.15)-.01*math.sin(phi))
        acceleration_fd = a.scale(1/(2*h), a.sub(after["vt"], before["vt"]))
        self.assertLess(math.dist(acceleration_fd, a.add(
            d["a"], a.add(d["angular_accel"], d["centripetal"]))), 1e-11)
        g0 = a.foot_metrics(state, before)[0]["gap_m"]
        g1 = a.foot_metrics(state, after)[0]["gap_m"]
        current, err = a.foot_metrics(state, d)
        self.assertLess(err, 1e-15)
        for i in range(4):
            self.assertAlmostEqual((g1[i]-g0[i])/(2*h), current["vn_mps"][i], places=10)
        self.assertGreater(abs(a.dot(d["ndot"], a.sub(state["p_com_ned_m"], d["pt"]))), 1e-4)

    def test_switch_is_not_a_fixed_foot(self):
        left = dict(time_s=0., gap_m=[.001, .002, .1, .1], vn_mps=[.002, -.002, 0, 0])
        right = dict(time_s=1., gap_m=[.003, 0, .1, .1], vn_mps=[.002, -.002, 0, 0])
        fixed, envelope, changed = a.trapezoid_errors(left, right, [0]*4)
        self.assertEqual(fixed, [0]*4)
        self.assertEqual(envelope, -.001)
        self.assertTrue(changed)

    def test_zoh_rate_jump_at_left_endpoint(self):
        left = dict(time_s=0., gap_m=[.004]*4, vn_mps=[.001]*4)
        right = dict(time_s=.05, gap_m=[.0039]*4, vn_mps=[-.002]*4)
        good, _, _ = a.trapezoid_errors(left, right, [-.003]*4)
        bad, _, _ = a.trapezoid_errors(left, right, [0]*4)
        self.assertAlmostEqual(max(map(abs, good)), 0.)
        self.assertAlmostEqual(max(map(abs, bad)), .000075)

    def test_reject_broken_sample_and_slew(self):
        row = dict(time_s=1001.005, gap_m=[.004]*4, vn_mps=[-.002]*4,
                   vt_mps=[.02]*4, loaded_feet=0, fn_model_n=[0]*4,
                   quiet_points=[], longest_sampled_quiet_s=0)
        a.audit_sample(row, 1001.005)
        with self.assertRaisesRegex(ValueError, "sample grid"):
            a.audit_sample(row, 1001.010)
        with self.assertRaisesRegex(ValueError, "contact/quiet"):
            a.audit_sample(dict(row, loaded_feet=1), 1001.005)
        with self.assertRaisesRegex(ValueError, "foot metrics"):
            a.audit_sample(dict(row, vn_mps=[float("nan")]*4), 1001.005)
        a.audit_command([10., 0., 0., 0.], [13., .15, 0., 0.])
        with self.assertRaisesRegex(ValueError, "slew"):
            a.audit_command([10., 0., 0., 0.], [13., math.nextafter(.15, 1.), 0., 0.])

    def test_closed_form_attitude_sign(self):
        q = a.advance_attitude((1., 0., 0., 0.), (math.pi/2, 0., 0.), 1.)
        self.assertLess(math.dist(a.rot(q, (0., 0., 1.)), (0., -1., 0.)), 1e-15)


if __name__ == "__main__":
    unittest.main(verbosity=2)

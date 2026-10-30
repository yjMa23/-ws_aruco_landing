"""全程固定点正例、时钟集合包含以及条件尾证书冒充全程的反例。"""
import copy
from fractions import Fraction as F
import unittest

import continuous_trajectory_reference as continuous
from test_continuous_trajectory_reference import model
import verify_full_dwell as dwell


def equilibrium_fixture():
    p, c, motion = model()
    p[:2] = [.2, 1.]
    p[8:11] = [0, 0, 0]
    for j in range(4): p[19+3*j] = .25
    c[0] = 4096
    exact_z = -F(1, 4)+F(.1)/(4*c[0])
    state = [0, 0, float(exact_z), 0, 0, 0, 1, 0, 0, 0, 0, 0, 0]
    exact_state = state.copy(); exact_state[2] = str(exact_z)
    control = [.1, 0, 0, 0]
    trajectory = dict(schema='observed_static_continuous_input_v1', case_identity='a'*64,
        initial=exact_state, physical=p, contact=c, motion=motion, origin=0., end=1.,
        initial_contacted=True, initial_set_semantics='FROZEN_SYNTHETIC_POINT_NORMALIZED_QUATERNION',
        holds=[dict(begin=0., end=1., control=control)])
    rows = [dict(a=1.-(101-i)*.001, b=1.-(100-i)*.001, x=state, next=state,
                 u=control, pre_contacted=True, next_contacted=True, first=False, ok=True, failure='')
            for i in range(101)]
    tail = dict(name='analytic_static_equilibrium', case_identity='a'*64, state=state,
                physical=p, contact=c, motion=motion, state_radius=2e-9, time_radius=1e-10,
                capture=0., begin=rows[0]['a'], end=1., frozen_original_tail=rows,
                holds=[dict(begin=rows[0]['a'], end=1., control=control)])
    return trajectory, continuous.trajectory(trajectory), tail


class FullDwellTest(unittest.TestCase):
    def test_exact_full_equilibrium_composes_with_unchanged_energy_theorem(self):
        packet, proof, tail = equilibrium_fixture()
        self.assertTrue(proof['full_model_trajectory_enclosure_proven'])
        result = dwell.verify(packet, proof, tail)
        self.assertTrue(result['full_model_trajectory_enclosure_proven'])
        self.assertTrue(result['tail_initial_set_included'])
        self.assertTrue(result['continuous_dwell_pass'])
        self.assertFalse(result['source_uncertainty_set_included'])
        self.assertGreaterEqual(result['state_radius'], 2e-9)

    def test_qualified_local_energy_certificate_alone_never_proves_full_trajectory(self):
        packet, proof, tail = equilibrium_fixture()
        proof['full_model_trajectory_enclosure_proven'] = False
        result = dwell.verify(packet, proof, tail)
        self.assertFalse(result['continuous_dwell_pass'])
        self.assertIn('RECOMPUTATION', result['reason'])

    def test_other_case_tail_is_rejected(self):
        packet, proof, tail = equilibrium_fixture()
        tail['case_identity'] = 'b'*64
        self.assertFalse(dwell.verify(packet, proof, tail)['continuous_dwell_pass'])

    def test_changed_tail_control_or_missing_contact_history_rejected(self):
        for fault in ['control', 'contact', 'short_tail', 'state', 'clock']:
            with self.subTest(fault=fault):
                packet, proof, tail = equilibrium_fixture()
                if fault == 'control': tail['holds'][0]['control'] = [.2, 0, 0, 0]
                elif fault == 'contact': tail['frozen_original_tail'][0]['pre_contacted'] = False
                elif fault == 'short_tail': tail['frozen_original_tail'].pop()
                elif fault == 'state': tail['state'] = list(tail['state']); tail['state'][0] += .01
                else: tail['time_radius'] = 1e-11
                result = dwell.verify(packet, proof, tail)
                self.assertFalse(result['continuous_dwell_pass'])

    def test_original_explicit_state_ball_is_never_shrunk(self):
        packet, proof, tail = equilibrium_fixture()
        tail['state_radius'] = 1e-10
        self.assertFalse(dwell.verify(packet, proof, tail)['continuous_dwell_pass'])


if __name__ == '__main__': unittest.main()

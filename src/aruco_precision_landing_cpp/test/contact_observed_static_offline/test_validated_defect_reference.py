"""有向原Jacobian、非光滑域及缺陷坐标的局部定理反例。"""
import base64
from fractions import Fraction as F
import copy
import math
from pathlib import Path
import unittest
from unittest import mock

import numpy as np

import continuous_trajectory_reference as core
from test_continuous_trajectory_reference import model
import validated_defect_reference as defect


def linear_oscillator_fixture(write=None):
    """解析线性阻尼振子完整1s；每100us换框架，原坐标宽门不变。"""
    import validated_matrix as matrices
    h = core.MAX_STEP; count = int(F(1)/h); radius = F(1, 10**9)
    j0 = [[core.I(-20), core.I(200)], [core.I(-200), core.I(-20)]]
    endpoint = matrices.exp_pair(j0, core.I(h), core.I)
    whole = matrices.exp_pair(j0, core.I(0, h), core.I)
    basis = defect.identity(2); coordinates = [core.I(-radius, radius)]*2
    maximum = F(0)
    for index in range(count):
        core.check_deadline()
        tube = core.matrix(defect.matmul(whole['forward'], basis), coordinates)
        maximum = max(maximum, max(v.hi-v.lo for v in tube))
        a = defect.matmul(endpoint['forward'], basis)
        changed = matrices.reframe(a, coordinates, core.I)
        if write is not None:
            write(dict(index=index, begin=str(index*h), end=str((index+1)*h),
                       physical_tube=tube, change_frame=changed))
        basis, coordinates = changed['frame'], changed['coordinates']
    final = core.matrix(basis, coordinates)
    inverse_exp_upper = 1/sum((F(20)**k/math.factorial(k) for k in range(81)), F(0))
    return dict(duration=F(1), segments=count, original_max_step=h, maximum_component_width=maximum,
                analytic_initial_radius=radius, analytic_inverse_exp_upper=inverse_exp_upper,
                endpoint=final, endpoint_exponent=endpoint, whole_exponent=whole,
                scope='ANALYTIC_LINEAR_KERNEL_NOT_PHYSICAL_MISSION_OR_SOURCE_SET')


class DirectedJacobianTest(unittest.TestCase):
    def test_exact_polynomial_and_rational_derivatives_are_included(self):
        a = defect.Dual(core.I(F(1, 3)), [core.I(1), core.I(0)])
        b = defect.Dual(core.I(F(2, 7)), [core.I(0), core.I(1)])
        value = a.square()*a/b
        self.assertTrue(value.value.contains(F(7, 54)))
        self.assertTrue(value.derivatives[0].contains(F(7, 6)))
        self.assertTrue(value.derivatives[1].contains(-F(49, 108)))

    def test_original_all_thirteen_equations_and_jacobian(self):
        p, c, motion = model()
        p[5:8] = [.001, -.002, .0008]
        x = np.array([.01, -.02, -.19702, .001, -.002, .003,
                      1., .00001, -.00002, .00001, .2, -.3, .4])
        u = [14.6, 0, 0, 0]
        values, jacobian, modes = defect.jacobian_box(list(map(core.I, x)), u, p, c, motion)
        expected = core.original.evaluate(x, np.array(u), np.array(u), np.array(p), np.array(c),
                                         motion, 0., True, False)['derivative']
        for v, exact in zip(values, expected):
            self.assertLessEqual(float(v.lo)-2e-12, exact)
            self.assertGreaterEqual(float(v.hi)+2e-12, exact)
        for j in range(13):
            dx = np.zeros(13); dx[j] = 1e-7
            plus = core.original.evaluate(x+dx, np.array(u), np.array(u), np.array(p), np.array(c), motion, 0., True, False)['derivative']
            minus = core.original.evaluate(x-dx, np.array(u), np.array(u), np.array(p), np.array(c), motion, 0., True, False)['derivative']
            for i, numerical in enumerate((plus-minus)/(2e-7)):
                center = float((jacobian[i][j].lo+jacobian[i][j].hi)/2)
                self.assertLessEqual(abs(center-numerical), 2e-5+abs(center)*2e-8)

    def test_fn_hinge_has_original_generalized_slope_and_no_smoothing(self):
        a = defect.Dual(core.I(-1, 2), [core.I(3)])
        positive = a.positive_part()
        self.assertEqual((positive.value.lo, positive.value.hi), (0, 2))
        self.assertEqual((positive.derivatives[0].lo, positive.derivatives[0].hi), (0, 3))
        p, c, motion = model(); p[8:11] = [0, 0, 0]
        x = list(map(core.I, [0, 0, -.226999, 0, 0, -.0001, 1, 0, 0, 0, 0, 0, 0]))
        x[5] = core.I(-.0002, 0.)
        _, jacobian, modes = defect.jacobian_box(x, [14.615, 0, 0, 0], p, c, motion)
        self.assertEqual(modes, ['CLAMP']*4)
        self.assertTrue(jacobian[5][2].contains(-F(4*c[0])/F(p[0])))
        self.assertTrue(jacobian[5][2].contains(0))

    def test_gap_force_jump_cannot_use_continuous_generalized_jacobian(self):
        p, c, motion = model(); p[8:11] = [0, 0, 0]
        x = list(map(core.I, [0, 0, -.227, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]))
        x[2] = core.I(-F(.227)-F(1, 10**9), -F(.227)+F(1, 10**9))
        with self.assertRaisesRegex(core.Rejected, 'NONLIPSCHITZ_GAP_ACTIVATION'):
            defect.jacobian_box(x, [14.615, 0, 0, 0], p, c, motion)
        _, _, modes = defect.jacobian_box(x, [14.615, 0, 0, 0], p, c, motion, active_feet=[0, 1, 2, 3])
        self.assertEqual(modes, ['POSITIVE']*4)

    def test_smooth_center_residual_uses_derivative_remainder_not_center_motion_range(self):
        p, c, motion = model()
        x = list(map(core.I, [0, 0, -5, .2, -.1, .3, 1, 0, 0, 0, 0, 0, 0]))
        polynomial = defect.center_polynomial(x, [0, 0, 0, 0], p, c, motion, ['NONE']*4)
        residual, evidence = defect.smooth_residual(polynomial, F(1, 10000), [0, 0, 0, 0],
                                                   p, c, motion, ['NONE']*4)
        self.assertEqual(evidence['derivative_order'], 8)
        self.assertTrue(all(v.contains(0) for v in residual))
        self.assertLess(max(core.magnitude(v) for v in residual), F(1, 10**25))

    def test_center_fn_root_isolated_to_registered_internal_target(self):
        p, c, motion = model(); p[8:11] = [0, 0, 0]
        x = [0, 0, -F(.227)+F(1, 2**20), 0, 0, -F(1, 4096), 1, 0, 0, 0, 0, 0, 0]
        polynomial = [[core.I(v), core.I(F(1, 64) if j == 5 else 0)] for j, v in enumerate(x)]
        event = defect.center_fn_root(polynomial, F(1, 50), 0, p, c, motion)
        exact = (F(35, 4096)-F(4000, 2**20))/F(35, 64)
        self.assertTrue(event['time'].contains(exact))
        self.assertLessEqual(event['time'].hi-event['time'].lo, defect.INTERNAL_ROOT_TARGET)
        self.assertTrue(event['center_only_not_physical_event'])
        polynomial[5][1] = core.I(0)
        with self.assertRaisesRegex(core.Rejected, 'CENTER_FORCE_ROOT_NOT_BRACKETED'):
            defect.center_fn_root(polynomial, F(1, 50), 0, p, c, motion)

    def test_linear_stiff_coupling_cancels_before_interval_propagation(self):
        j = [[core.I(0), core.I(200)], [core.I(-200), core.I(-100)]]
        a = [[core.I(.9, 1.1), core.I(-.2, .2)], [core.I(-.2, .2), core.I(.9, 1.1)]]
        radius = [core.I(-F(1, 10**9), F(1, 10**9))]*2
        result = defect.defect_picard(radius, a, a, j, j, [core.I(0)]*2, F(1, 10000))
        self.assertEqual(core.encoded(result['endpoint']), core.encoded(radius))
        self.assertTrue(all(y.interior_contains(z) for y, z in zip(result['tube'], result['picard_image'])))

    def test_fn_defect_keeps_all_common_rigid_terms_exactly_zero(self):
        p, c, motion = model(); p[8:11] = [0, 0, 0]
        x = list(map(core.I, [0, 0, -.226999, .001, -.002, -.005, 1, 0, 0, 0, 0, 0, 0]))
        u = [14.615, 0, 0, 0]
        change = defect.clamp_residual(x, u, p, c, motion, ['POSITIVE']*4, ['CLAMP']*4)
        actual, _ = core.contact_rhs(x, u, p, c, motion, ['ZERO']*4)
        extension, _ = core.contact_rhs(x, u, p, c, motion, ['POSITIVE']*4)
        for j in [0, 1, 2, 6, 7, 8, 9]: self.assertEqual(change[j].lo, change[j].hi); self.assertEqual(change[j].lo, 0)
        for result, expected in zip(change, [v-w for v,w in zip(actual, extension)]):
            self.assertLess(abs(float(result.lo-expected.lo)), 1e-24)
            self.assertLess(abs(float(result.hi-expected.hi)), 1e-24)

    def test_contact_defect_step_encloses_analytic_ballistic_center(self):
        p, c, motion = model()
        x = list(map(core.I, [0, 0, -5, .2, -.1, .3, 1, 0, 0, 0, 0, 0, 0]))
        frame = defect.enclose_physical_box(x)
        result = defect.contact_defect_step(frame, [0, 0, 0, 0], p, c, motion, F(1, 10000))
        endpoint = defect.physical_box(result['frame'])
        h = F(1, 10000)
        expected = [F(.2)*h, F(-.1)*h, F(-5)+F(.3)*h+F(p[1])*h*h/2,
                    F(.2), F(-.1), F(.3)+F(p[1])*h, 1, 0, 0, 0, 0, 0, 0]
        self.assertTrue(all(value.contains(exact) for value, exact in zip(endpoint, expected)))
        self.assertLess(max(v.hi-v.lo for v in endpoint), F(1, 10**23))
        record = dict(defect_evidence=defect.packed_evidence(dict(input_frame=frame, proof=result)))
        half = h/2
        middle = defect.point_enclosure(record, half, half)
        expected[0] = F(.2)*half; expected[1] = F(-.1)*half
        expected[2] = F(-5)+F(.3)*half+F(p[1])*half*half/2
        expected[5] = F(.3)+F(p[1])*half
        self.assertTrue(all(value.contains(exact) for value, exact in zip(middle, expected)))

    def test_zero_force_frame_is_recomputed_and_a_valid_qr_suggestion_is_rejected(self):
        import validated_matrix as matrices
        p, c, motion = model()
        x = list(map(core.I, [0, 0, -5, .2, -.1, .3, 1, 0, 0, 0, 0, 0, 0]))
        frame = defect.enclose_physical_box(x)
        inputs = frame, [0, 0, 0, 0], p, c, motion, core.MAX_STEP
        fresh = defect.contact_defect_step(*inputs, zero_force_midpoint=True)
        flow = defect.matmul(fresh['endpoint_exponent']['forward'], frame['basis'])
        expected = [[defect.midpoint(value) for value in row] for row in flow]
        self.assertEqual(matrices.encoded(fresh['frame']['basis']), matrices.encoded(expected))
        qr = defect.contact_defect_step(*inputs)
        self.assertNotEqual(matrices.encoded(qr['frame']['basis']), matrices.encoded(expected))
        with self.assertRaisesRegex(core.Rejected, 'ZERO_FORCE_FRAME_MISMATCH'):
            defect.contact_defect_step(*inputs, suggestions=qr, zero_force_midpoint=True)
        replayed = defect.contact_defect_step(*inputs, suggestions=fresh, zero_force_midpoint=True)
        self.assertEqual(matrices.encoded(replayed), matrices.encoded(fresh))

    def test_zero_force_basis_option_preserves_original_force_step(self):
        import validated_matrix as matrices
        p, c, motion = model(); p[8:11] = [0., 0., 0.]
        x = [0, 0, -.226999, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]
        frame = defect.enclose_physical_box(x)
        inputs = frame, [14.615, 0, 0, 0], p, c, motion, core.MAX_STEP, [0, 1, 2, 3]
        qr = defect.contact_defect_step(*inputs)
        self.assertEqual(qr['active_modes'], ['POSITIVE']*4)
        fresh = defect.contact_defect_step(*inputs, zero_force_midpoint=True)
        self.assertEqual(matrices.encoded(fresh), matrices.encoded(qr))

    def test_fixed_force_midpoint_checks_an_external_frame_against_endpoint_flow(self):
        import validated_matrix as matrices
        p, c, motion = model(); p[8:11] = [0., 0., 0.]
        x = [0, 0, -.226999, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]
        frame = defect.enclose_physical_box(x)
        inputs = frame, [14.615, 0, 0, 0], p, c, motion, core.MAX_STEP, [0, 1, 2, 3]
        qr = defect.contact_defect_step(*inputs)
        self.assertEqual(qr['active_modes'], ['POSITIVE']*4)
        fresh = defect.contact_defect_step(*inputs, fixed_force_midpoint=True)
        flow = defect.matmul(fresh['endpoint_exponent']['forward'], frame['basis'])
        expected = [[defect.midpoint(value) for value in row] for row in flow]
        self.assertEqual(matrices.encoded(expected), matrices.encoded(fresh['frame']['basis']))
        with self.assertRaisesRegex(core.Rejected, 'FIXED_FORCE_FRAME_MISMATCH'):
            defect.contact_defect_step(*inputs, suggestions=qr, fixed_force_midpoint=True)

    def test_affine_bridge_certificates_count_against_existing_payload_limit(self):
        row = dict(input_coordinate_frame=dict(payload='a'), shared_event_time_frame=dict(payload='bc'),
                   root_affine_endpoint_signs=dict(payload='de'))
        self.assertEqual(defect.account_payloads(0, [row]), 5)
        with self.assertRaisesRegex(core.Rejected, 'BLOCKED_PROOF_RESOURCE_CAP'):
            defect.account_payloads(defect.PROOF_PAYLOAD_CAP-4, [row])

    def test_compact_evidence_keeps_the_same_canonical_math_and_counts_stored_bytes(self):
        import validated_matrix as matrices
        values = dict(terms=[core.I(F(-2, 3), F(3, 5)), core.I(0), core.I(F(1, 2))])
        original = defect.packed_evidence(values)
        compact = defect.compact_evidence(original)
        self.assertEqual(compact['codec'], 'XZ3_DYADIC_INTEGER_COLUMNS_CANONICAL_JSON_V1')
        self.assertEqual(compact['uncompressed_sha256'], original['uncompressed_sha256'])
        self.assertEqual(compact['uncompressed_bytes'], original['uncompressed_bytes'])
        self.assertEqual(matrices.encoded(defect.unpacked_evidence(compact)), matrices.encoded(values))
        n = len(compact['payload'])
        self.assertEqual(defect.account_payloads(0, [dict(defect_evidence=compact)]), n)
        with self.assertRaisesRegex(core.Rejected, 'BLOCKED_PROOF_RESOURCE_CAP'):
            defect.account_payloads(defect.PROOF_PAYLOAD_CAP - n + 1, [dict(defect_evidence=compact)])
        wrong = dict(compact, uncompressed_sha256='0'*64)
        with self.assertRaises(core.Rejected):
            defect.unpacked_evidence(wrong)

    def test_oversized_padded_legacy_evidence_rejects_before_gzip(self):
        import proof_integer_codec as integer
        value = defect.packed_evidence(dict(interval=core.I(0, 1)))
        payload = base64.b64decode(value['payload'])
        at_cap = payload.ljust(integer.MAX_COMPRESSED_BYTES, b'\0')
        within_limit = dict(value, payload=base64.b64encode(at_cap).decode())
        self.assertEqual(defect.unpacked_evidence(within_limit)['interval'].exact(), core.I(0, 1).exact())
        for size in (1, 4):
            oversized = dict(value, payload=base64.b64encode(at_cap+b'\0'*size).decode())
            with mock.patch.object(defect.gzip, 'GzipFile') as reader:
                with self.assertRaisesRegex(core.Rejected, 'DEFECT_RECORD_CODEC_OR_RESOURCE_LIMIT'):
                    defect.unpacked_evidence(oversized)
                reader.assert_not_called()

    def test_replay_preflights_combined_payload_before_reading_saved_matrices(self):
        legacy = defect.packed_evidence(dict(proof=dict(value=core.I(1))))
        compact = defect.compact_evidence(legacy)
        segments = [dict(kind='CONTACT_VALIDATED_DEFECT', begin=core.I(i).exact(),
                         end=core.I(i+1).exact(), defect_evidence=value)
                    for i, value in enumerate((legacy, compact))]
        cap = len(legacy['payload'])+len(compact['payload'])-1
        with (mock.patch.object(defect, 'PROOF_PAYLOAD_CAP', cap),
              mock.patch.object(core, 'validate_packet', side_effect=AssertionError('replay before payload check')),
              mock.patch.object(defect, 'unpacked_evidence') as decode):
            with self.assertRaisesRegex(core.Rejected, 'BLOCKED_PROOF_RESOURCE_CAP'):
                defect.verify_trajectory(dict(origin=0), dict(segments=segments))
            decode.assert_not_called()

    def test_full_one_second_linear_damping_keeps_signed_coupling(self):
        result = linear_oscillator_fixture()
        radius = result['analytic_initial_radius']
        self.assertEqual(result['segments'], 10000)
        self.assertLess(result['maximum_component_width'], 3*radius)
        bound = 3*radius*result['analytic_inverse_exp_upper']
        self.assertTrue(all(v.contains(0) and v.hi-v.lo < bound for v in result['endpoint']))

    def test_changed_defect_or_unchecked_frame_cannot_become_an_enclosure(self):
        p, c, motion = model()
        frame = defect.enclose_physical_box(list(map(core.I, [0, 0, -5, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0])))
        result = defect.contact_defect_step(frame, [0, 0, 0, 0], p, c, motion, core.MAX_STEP)
        self.assertTrue(defect.verify_contact_defect_step(frame, [0, 0, 0, 0], p, c, motion, core.MAX_STEP, result))
        forged = copy.deepcopy(result); forged['scaled_delta'][5] = core.I(0)
        with self.assertRaises(core.Rejected):
            defect.verify_contact_defect_step(frame, [0, 0, 0, 0], p, c, motion, core.MAX_STEP, forged)
        forged = copy.deepcopy(result); forged['change_frame']['frame'] = [[core.I(0)]*13 for _ in range(13)]
        with self.assertRaises(core.Rejected):
            defect.verify_contact_defect_step(frame, [0, 0, 0, 0], p, c, motion, core.MAX_STEP, forged)

    def test_original_fn_crossing_partitions_center_and_preserves_coordinate_chain(self):
        p, c, motion = model(); p[8:11] = [0, 0, 0]
        x = list(map(core.I, [0, 0, -F(.227)+F(1, 2**20), 0, 0, -F(7, 2**16),
                             1, 0, 0, 0, 0, 0, 0]))
        frame = defect.enclose_physical_box(x); control = [14.815, 0, 0, 0]
        rows, final, feet = defect.contact_defect_segment(frame, control, p, c, motion,
            F(0), core.MAX_STEP, active_feet=[0, 1, 2, 3])
        self.assertEqual(rows[0]['begin'], 0)
        self.assertEqual(rows[-1]['end'], core.MAX_STEP)
        self.assertTrue(any(row['center_event'] is not None for row in rows))
        for row in rows:
            self.assertTrue(defect.verify_contact_defect_step(frame, control, p, c, motion,
                row['end']-row['begin'], row['proof'], row['active_feet']))
            frame = row['proof']['frame']
        self.assertEqual(core.encoded(defect.physical_box(frame)), core.encoded(defect.physical_box(final)))

    def test_hybrid_gap_bridge_keeps_earliest_root_and_all_time_drift(self):
        p, c, motion = model(); p[8:11] = [0, 0, 0]
        p[19] += 1e-6; p[25] += .5e-6
        x = list(map(core.I, [0, 0, -.22700075, 0, 0, .005, 1, 0, 0, 0, 0, 0, 0]))
        records, frame, stop, event, active = defect.hybrid_contact_segment(defect.enclose_physical_box(x),
            [14.615, 0, 0, 0], p, c, motion, F(0), core.MAX_STEP, active_feet=[0])
        self.assertIsNotNone(event)
        self.assertEqual(event['feet'], [2])
        self.assertLessEqual(core.I.read(event['time']).hi-core.I.read(event['time']).lo, core.EVENT_WIDTH)
        self.assertLess(stop, core.MAX_STEP)
        self.assertTrue(records[-1]['coordinate_reset_only_for_isolated_physical_gap_event'])
        self.assertEqual(active, [0, 2])
        rows, _, _, later, _ = defect.hybrid_contact_segment(frame, [14.615, 0, 0, 0], p, c, motion,
                                                            stop, F(1, 10**5), active)
        self.assertIsNone(later)
        self.assertEqual(rows[0]['kind'], 'CONTACT_VALIDATED_DEFECT')

    def test_lossless_matrix_payload_and_complete_trajectory_composition(self):
        from test_verify_full_dwell import equilibrium_fixture
        import verify_full_dwell as dwell
        packet, _, tail = equilibrium_fixture()
        proof = defect.trajectory(packet)
        self.assertTrue(proof['full_model_trajectory_enclosure_proven'])
        self.assertTrue(dwell.verify(packet, proof, tail)['continuous_dwell_pass'])
        encoded = defect.packed_evidence(dict(value=[core.I(F(1, 3))]))
        self.assertEqual(defect.unpacked_evidence(encoded)['value'][0].exact(), core.I(F(1, 3)).exact())
        encoded['uncompressed_sha256'] = '0'*64
        with self.assertRaises(core.Rejected): defect.unpacked_evidence(encoded)
        truncated = defect.packed_evidence(dict(value=[core.I(F(1, 3))]))
        import base64
        truncated['payload'] = base64.b64encode(base64.b64decode(truncated['payload'])[:-3]).decode()
        with self.assertRaisesRegex(core.Rejected, 'DEFECT_RECORD_INVALID'):
            defect.unpacked_evidence(truncated)

    def test_full_command_hold_boundary_preserves_the_coordinate_frame(self):
        p, c, motion = model()
        packet = dict(schema='observed_static_continuous_input_v1', case_identity='a'*64,
            initial=[.02, -.01, -.19702, 0, 0, .0005, 1, 0, 0, 0, 0, 0, 0], physical=p,
            contact=c, motion=motion, origin=0., end=.0002, initial_contacted=True,
            initial_set_semantics='FROZEN_SYNTHETIC_POINT_NORMALIZED_QUATERNION',
            holds=[dict(begin=0., end=.0001, control=[14.615, 0, 0, 0]),
                   dict(begin=.0001, end=.0002, control=[14.616, 0, 0, 0])])
        report = defect.trajectory(packet)
        self.assertTrue(report['full_model_trajectory_enclosure_proven'], report['reason'])
        values = [defect.unpacked_evidence(row['defect_evidence']) for row in report['segments']]
        self.assertEqual({row['hold_index'] for row in report['segments']}, {0, 1})
        for first, second in zip(values, values[1:]):
            for a, b in zip(first['proof']['frame']['basis'], second['input_frame']['basis']):
                self.assertEqual(core.encoded(a), core.encoded(b))
        with mock.patch('numpy.linalg.qr', side_effect=AssertionError('FLOAT_QR_REPLAYED')), \
             mock.patch('numpy.linalg.inv', side_effect=AssertionError('FLOAT_INVERSE_REPLAYED')):
            self.assertTrue(defect.verify_trajectory(packet, report))
            row = report['segments'][0]
            self.assertEqual(core.encoded(defect.point_enclosure(row, 0, 0)), row['start'])
        report['segments'][1]['defect_evidence']['uncompressed_sha256'] = '0'*64
        with self.assertRaises(core.Rejected): defect.verify_trajectory(packet, report)

    def test_tail_query_intersects_true_segment_domain_at_quantized_endpoints(self):
        import verify_full_dwell as dwell
        p, c, motion = model()
        packet = dict(schema='observed_static_continuous_input_v1', case_identity='a'*64,
            initial=[0, 0, -5, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0], physical=p,
            contact=c, motion=motion, origin=0., end=.0003, initial_contacted=True,
            initial_set_semantics='FROZEN_SYNTHETIC_POINT_NORMALIZED_QUATERNION',
            holds=[dict(begin=0., end=.0003, control=[0, 0, 0, 0])])
        proof = defect.trajectory(packet)
        self.assertTrue(proof['full_model_trajectory_enclosure_proven'], proof['reason'])
        self.assertEqual(len(proof['segments']), 3)
        for stamp in [F(1, 10000), F(1, 5000), F(packet['end'])]:
            queried = dwell.point_enclosure(packet, proof, stamp)
            self.assertTrue(queried[2].contains(F(-5)+F(p[1])*stamp*stamp/2))
            self.assertTrue(queried[5].contains(F(p[1])*stamp))

    def test_fixed_payload_resource_cap_accepts_boundary_and_preserves_prefix(self):
        rows = [dict(defect_evidence=dict(payload='abc'), center_event=dict(payload='de'))]
        with mock.patch.object(defect, 'PROOF_PAYLOAD_CAP', 8):
            self.assertEqual(defect.account_payloads(3, rows), 8)
            with self.assertRaisesRegex(core.Rejected, 'BLOCKED_PROOF_RESOURCE_CAP'):
                defect.account_payloads(4, rows)
        p, c, motion = model()
        packet = dict(schema='observed_static_continuous_input_v1', case_identity='a'*64,
            initial=[0, 0, -5, 0, 0, 0, 1, 0, 0, 0, 0, 0, 0], physical=p, contact=c,
            motion=motion, origin=0., end=.0001, initial_contacted=True,
            initial_set_semantics='FROZEN_SYNTHETIC_POINT_NORMALIZED_QUATERNION',
            holds=[dict(begin=0., end=.0001, control=[0, 0, 0, 0])])
        with mock.patch.object(defect, 'PROOF_PAYLOAD_CAP', 1): result = defect.trajectory(packet)
        self.assertFalse(result['full_model_trajectory_enclosure_proven'])
        self.assertEqual(result['reason'], 'BLOCKED_PROOF_RESOURCE_CAP')
        self.assertEqual(result['segments'], [])
        self.assertEqual(core.I.read(result['proven_through']).lo, 0)
        self.assertEqual(result['compressed_payload_base64_bytes'], 0)
        self.assertEqual(result['final_enclosure'], core.encoded(list(map(core.I, packet['initial']))))

    def test_original_failed_frame_proves_inactive_side_without_reboxing(self):
        import proof_io
        import validated_matrix as matrices
        fixture = proof_io.read_json(Path(__file__).with_name('defect_inactive_side_original_fixture.json'))
        frame = matrices.decoded(fixture['frame'], core.I)
        result = defect.contact_defect_step(frame, fixture['control'], fixture['physical'], fixture['contact'],
            fixture['motion'], F(fixture['duration']), fixture['active_feet'])
        self.assertEqual(result['active_modes'][3], 'NONE')
        cert = next(v for v in result['inactive_side_domains'] if v['foot'] == 3)
        self.assertGreater(cert['endpoint_gap'].lo, 0)
        self.assertLess(cert['tube_gap_dot'].hi, 0)
        self.assertTrue(cert['tube_gap'].lo < 0 < cert['tube_gap'].hi)
        self.assertTrue(defect.verify_contact_defect_step(frame, fixture['control'], fixture['physical'],
            fixture['contact'], fixture['motion'], F(fixture['duration']), matrices.encoded(result),
            fixture['active_feet']))
        damaged = copy.deepcopy(matrices.encoded(result))
        damaged['inactive_side_domains'][0]['endpoint_gap'] = core.I(1).exact()
        with self.assertRaisesRegex(core.Rejected, 'DEFECT_PROOF_RECOMPUTATION_MISMATCH'):
            defect.verify_contact_defect_step(frame, fixture['control'], fixture['physical'], fixture['contact'],
                fixture['motion'], F(fixture['duration']), damaged, fixture['active_feet'])
        # 下一原100us确有足3根；不能把前段NONE证书沿用到新段。
        next_active = core.retained_active_feet(result['physical_tube'], fixture['physical'], fixture['contact'],
                                               fixture['motion'], fixture['active_feet'])
        with self.assertRaisesRegex(core.Rejected, 'NONLIPSCHITZ_GAP_ACTIVATION'):
            defect.contact_defect_step(result['frame'], fixture['control'], fixture['physical'], fixture['contact'],
                fixture['motion'], F(fixture['duration']), next_active)
        _, _, _, event, _ = defect.hybrid_contact_segment(result['frame'], fixture['control'], fixture['physical'],
            fixture['contact'], fixture['motion'], F(0), F(fixture['duration']), next_active)
        self.assertEqual(event['feet'], [3])

    def test_inactive_side_requires_strict_endpoint_and_closing_and_actual_tube_binding(self):
        tiny = F(1, 2**112)
        accepted = defect.checked_inactive_side(3, core.I(-1, 1), core.I(tiny), core.I(-tiny))
        self.assertGreater(accepted['endpoint_gap'].lo, 0)
        for endpoint in [core.I(0), core.I(-tiny, tiny)]:
            with self.assertRaisesRegex(core.Rejected, 'INACTIVE_SIDE_ENDPOINT_NOT_STRICTLY_POSITIVE'):
                defect.checked_inactive_side(3, core.I(-1, 1), endpoint, core.I(-1))
        for closing in [core.I(0), core.I(-tiny, tiny)]:
            with self.assertRaisesRegex(core.Rejected, 'INACTIVE_SIDE_CLOSING_NOT_STRICT'):
                defect.checked_inactive_side(3, core.I(-1, 1), core.I(1), closing)
        with self.assertRaisesRegex(core.Rejected, 'INACTIVE_SIDE_MISSING_VALIDATED_ENDPOINT'):
            defect.inactive_side_domains(dict(tube=[]), [], {})
        p, c, motion = model(); p[8:11] = [0, 0, 0]
        x = list(map(core.I, [0,0,-.227,0,0,.005,1,0,0,0,0,0,0]))
        x[2] = core.I(-F(.227)-tiny, -F(.227)+tiny)
        with self.assertRaisesRegex(core.Rejected, 'NONLIPSCHITZ_GAP_ACTIVATION'):
            defect.lipschitz_modes(x,p,c,motion)
        bad = dict(foot=0, tube_gap=core.I(-1,1), endpoint_gap=core.I(1), tube_gap_dot=core.I(-1))
        with self.assertRaisesRegex(core.Rejected, 'INACTIVE_SIDE_NOT_BOUND_TO_ACTUAL_TUBE'):
            defect.lipschitz_modes(x,p,c,motion,inactive_domains=[bad])


if __name__ == '__main__': unittest.main()

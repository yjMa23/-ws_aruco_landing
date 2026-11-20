"""Check independent replay of a smaller post-contact computation partition."""
import copy
from fractions import Fraction
import unittest
from unittest.mock import patch

import continuous_trajectory_reference as core
from test_continuous_trajectory_reference import model
import validated_defect_reference as defect


def first_contact_packet():
    p, c, motion = model()
    p[8:11] = [0., 0., 0.]
    p[19] += .000002
    for index in (22, 25, 28):
        p[index] -= .0003
    return dict(schema='observed_static_continuous_input_v1', case_identity='a'*64,
                initial=[0., 0., -.227 - 2**-18, 0., 0., .125, 1., 0., 0., 0., 0., 0., 0.],
                physical=p, contact=c, motion=motion, origin=0., end=.00018, initial_contacted=False,
                initial_set_semantics='FROZEN_SYNTHETIC_POINT_NORMALIZED_QUATERNION',
                holds=[dict(begin=0., end=.00018, control=[14.715, 0., 0., 0.])])


class ContactRefinementTest(unittest.TestCase):
    def test_numeric_type_substitution_cannot_reuse_an_exact_proof_hash(self):
        packet = first_contact_packet()
        original = defect.trajectory(packet)
        self.assertTrue(original['full_model_trajectory_enclosure_proven'], original['reason'])
        changed = copy.deepcopy(original)
        changed['segments'][0]['hold_index'] = 0.0
        self.assertEqual(changed, original)
        self.assertNotEqual(core.digest({key: value for key, value in changed.items() if key != 'proof_sha256'}),
                            original['proof_sha256'])
        with self.assertRaisesRegex(core.Rejected, 'DEFECT_TRAJECTORY_RECOMPUTATION_MISMATCH'):
            defect.verify_trajectory(packet, changed)

    def test_fixed_force_basis_is_limited_to_the_hold_that_closes_four_affine_bridges(self):
        packet = first_contact_packet()
        packet.update(capture=0., end=.401, holds=[
            dict(begin=0., end=.4, control=[14.715, 0., 0., 0.]),
            dict(begin=.4, end=.4008, control=[14.715, 0., 0., 0.]),
            dict(begin=.4008, end=.401, control=[14.715, 0., 0., 0.]),
        ])
        policy = dict(end_offsets_s=['3/500', '1/125', '2/125', '11/500'], maximum_step_s='1/40000',
                      zero_force_midpoint_start_offset_s='1/125', affine_recontact_after_capture_s='2/5')
        advanced = []
        bridging_steps = []
        sample_record = defect.packed_evidence(dict(interval=core.I(0, 1)))

        def free(state, control, physical, contact, motion, begin, step, **options):
            return [dict(kind='FIRST_TOUCH_BRIDGE')], state, dict(right_exact='1/40', activated_feet=[])

        def contact(frame, control, physical, force, motion, begin, duration, active, saved, **options):
            affine = options['affine_recontact']
            fixed = options['fixed_force_midpoint']
            advanced.append((begin, affine, fixed))
            if affine and len(bridging_steps) < 4:
                bridging_steps.append((begin, duration, fixed))
                return [dict(kind='CONTACT_MODE_EVENT_BRIDGE', shared_event_time_frame=sample_record)], \
                    frame, begin+duration/2, dict(feet=[len(bridging_steps)-1]), active
            return [dict(kind='CONTACT_VALIDATED_DEFECT')], frame, begin+duration, None, active

        with (patch.object(core, 'free_segment', side_effect=free),
              patch.object(core, 'contact_rhs', return_value=([core.I(1)]*13, ['POSITIVE']*4)),
              patch.object(defect, 'hybrid_contact_segment', side_effect=contact)):
            proof = defect.trajectory(packet, contact_refinement=policy)

        self.assertTrue(proof['full_model_trajectory_enclosure_proven'], proof['reason'])
        self.assertEqual([flag for _, _, flag in bridging_steps], [False, False, True, True])
        self.assertEqual({begin+duration for begin, duration, _ in bridging_steps}, {Fraction(.4)+core.MAX_STEP})
        self.assertTrue(any(Fraction(.4) < begin < Fraction(.4008) and fixed for begin, _, fixed in advanced))
        self.assertTrue(any(begin == Fraction(.4008) and affine and not fixed for begin, affine, fixed in advanced))
        self.assertEqual(proof['settings']['defect_record_codec'], 'XZ3_DYADIC_INTEGER_COLUMNS_CANONICAL_JSON_V1')
        records = [row['shared_event_time_frame'] for row in proof['segments'] if 'shared_event_time_frame' in row]
        self.assertEqual(len(records), 4)
        self.assertTrue(all(value['codec'] == proof['settings']['defect_record_codec'] for value in records))
        self.assertTrue(all(value['uncompressed_sha256'] == sample_record['uncompressed_sha256'] for value in records))

    def test_unsealed_bridge_does_not_add_a_mode_event_past_the_proof_prefix(self):
        packet = first_contact_packet()
        packet.update(capture=0., end=.4002, holds=[
            dict(begin=0., end=.4, control=[14.715, 0., 0., 0.]),
            dict(begin=.4, end=.4002, control=[14.715, 0., 0., 0.]),
        ])
        policy = dict(end_offsets_s=['3/500', '1/125', '2/125', '11/500'], maximum_step_s='1/40000',
                      zero_force_midpoint_start_offset_s='1/125', affine_recontact_after_capture_s='2/5')
        record = defect.packed_evidence(dict(interval=core.I(0, 1)))
        cap = len(defect.compact_evidence(record)['payload'])

        def free(state, *args, **options):
            return [dict(kind='FIRST_TOUCH_BRIDGE')], state, dict(right_exact='1/40', activated_feet=[])

        def contact(frame, control, physical, force, motion, begin, duration, active, saved, **options):
            if not options['affine_recontact']:
                return [dict(kind='CONTACT_VALIDATED_DEFECT')], frame, begin+duration, None, active
            end = begin+duration/2
            return [dict(kind='CONTACT_MODE_EVENT_BRIDGE', end=core.I(end).exact(),
                         shared_event_time_frame=record)], frame, end, dict(end=str(end)), active

        with (patch.object(core, 'free_segment', side_effect=free),
              patch.object(core, 'contact_rhs', return_value=([core.I(1)]*13, ['POSITIVE']*4)),
              patch.object(defect, 'hybrid_contact_segment', side_effect=contact),
              patch.object(defect, 'PROOF_PAYLOAD_CAP', cap)):
            result = defect.trajectory(packet, contact_refinement=policy)
        sealed_end = Fraction(.4)+core.MAX_STEP/2
        self.assertFalse(result['full_model_trajectory_enclosure_proven'])
        self.assertEqual(result['reason'], 'BLOCKED_PROOF_RESOURCE_CAP')
        self.assertEqual(result['compressed_payload_base64_bytes'], cap)
        self.assertEqual(result['proven_through'], core.I(sealed_end).exact())
        self.assertEqual(result['segments'][-1]['end'], result['proven_through'])
        self.assertEqual(result['mode_events'], [dict(end=str(sealed_end))])

    def test_zero_force_basis_starts_at_a_declared_exact_refinement_boundary(self):
        packet = first_contact_packet()
        options = dict(end_offsets_s=['1/30000', '3/40000'], maximum_step_s='1/40000',
                       zero_force_midpoint_start_offset_s='1/30000')
        with patch.object(defect, 'hybrid_contact_segment', wraps=defect.hybrid_contact_segment) as integrated:
            proof = defect.trajectory(packet, contact_refinement=options)
        self.assertTrue(proof['full_model_trajectory_enclosure_proven'], proof['reason'])
        self.assertEqual(proof['contact_refinement'], options)
        start = Fraction(proof['events'][0]['right_exact']) + Fraction(options['zero_force_midpoint_start_offset_s'])
        steps = [(call.args[5], call.args[6], call.kwargs.get('zero_force_midpoint', False))
                 for call in integrated.call_args_list]
        self.assertTrue(any(begin + duration == start and not midpoint for begin, duration, midpoint in steps))
        self.assertTrue(any(begin == start and midpoint for begin, _, midpoint in steps))
        self.assertTrue(all(midpoint == (begin >= start) for begin, _, midpoint in steps))
        self.assertTrue(defect.verify_trajectory(packet, proof))

        invalid = dict(options, zero_force_midpoint_start_offset_s='1/60000')
        self.assertEqual(defect.trajectory(packet, contact_refinement=invalid)['reason'],
                         'INVALID_CONTACT_REFINEMENT')

    def test_first_contact_refinement_replays_with_original_gates(self):
        packet = first_contact_packet()
        refinement = dict(end_offsets_s=['1/30000', '3/40000'], maximum_step_s='1/40000')
        proof = defect.trajectory(packet, contact_refinement=refinement)
        self.assertTrue(proof['full_model_trajectory_enclosure_proven'], proof['reason'])
        self.assertEqual(proof['contact_refinement'], refinement)
        settings = dict(proof['settings'])
        self.assertEqual(settings.pop('post_refinement_recontact_search'), 'STRICT_QUARTER_POINTS')
        self.assertEqual(settings, defect.trajectory(packet)['settings'])
        first_step = next(row for row in proof['segments'] if row['kind'] == 'CONTACT_VALIDATED_DEFECT')
        step_start = Fraction(proof['events'][0]['right_exact'])
        self.assertEqual(first_step['end'], core.I(step_start + Fraction(1, 40000)).exact())
        checkpoint = core.I(step_start + Fraction(1, 30000)).exact()
        self.assertTrue(any(row['end'] == checkpoint for row in proof['segments']))
        self.assertTrue(defect.verify_trajectory(packet, proof))

        for change in ('missing_refinement', 'changed_refinement', 'missing_checkpoint', 'forged_segment'):
            candidate = copy.deepcopy(proof)
            if change == 'missing_refinement':
                del candidate['contact_refinement']
            elif change == 'changed_refinement':
                candidate['contact_refinement']['maximum_step_s'] = '1/20000'
            elif change == 'missing_checkpoint':
                candidate['contact_refinement']['end_offsets_s'].pop(0)
            else:
                row = next(value for value in candidate['segments'] if value['kind'] == 'CONTACT_VALIDATED_DEFECT')
                row['defect_evidence']['uncompressed_sha256'] = '0'*64
            with self.subTest(change=change), self.assertRaisesRegex(core.Rejected, 'DEFECT_TRAJECTORY_RECOMPUTATION_MISMATCH'):
                defect.verify_trajectory(packet, candidate)

    def test_refinement_cannot_expand_registered_step_or_extend_past_proof(self):
        packet = first_contact_packet()
        for refinement, expected in [
            (dict(end_offsets_s=['3/40000'], maximum_step_s='1/5000'), 'INVALID_CONTACT_REFINEMENT'),
            (dict(end_offsets_s=['3/40000'], maximum_step_s='0'), 'INVALID_CONTACT_REFINEMENT'),
            (dict(end_offsets_s=['3/40000'], maximum_step_s='0.000025'), 'INVALID_CONTACT_REFINEMENT'),
            (dict(end_offsets_s=['3/40000'], maximum_step_s='1/0'), 'INVALID_CONTACT_REFINEMENT'),
            (dict(end_offsets_s=[float('inf')], maximum_step_s='1/40000'), 'INVALID_CONTACT_REFINEMENT'),
            (dict(end_offsets_s=['1e10000'], maximum_step_s='1/40000'), 'INVALID_CONTACT_REFINEMENT'),
            (dict(end_offsets_s=['3/40000', '1/30000'], maximum_step_s='1/40000'), 'INVALID_CONTACT_REFINEMENT'),
            (dict(end_offsets_s=['1'], maximum_step_s='1/40000'), 'FIRST_CONTACT_REFINEMENT_NOT_COVERED'),
        ]:
            with self.subTest(refinement=refinement):
                result = defect.trajectory(packet, contact_refinement=refinement)
                self.assertFalse(result['full_model_trajectory_enclosure_proven'])
                self.assertEqual(result['reason'], expected)

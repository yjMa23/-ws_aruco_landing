"""Pure synthetic history and bit-identity failures; no original qualification/LP/QR."""
import copy
import hashlib
import json
from pathlib import Path
import tempfile
import unittest

import numpy as np
import verify_battery_rows as v


def spec(harmonic=False):
    return dict(first=0., reference=0., offset=.25, amplitude=.5 if harmonic else 0.,
                frequency=.5 if harmonic else 0., radius=.25 if harmonic else 0.,
                product_factor=.25 if harmonic else 0., harmonic=harmonic,
                scale=[.1, 2., 1., 1., 1., 1., .25] if harmonic else [.1, 2.])


def frames():
    return [dict(id=i, episode=0, tick=i, time=1000.+i*.05, available=1, recapture=0,
                 values=[.25]*6, errors=[.1]*6) for i in range(3)]


class NumericIdentityTests(unittest.TestCase):
    def test_bits_include_negative_zero_and_report_first_coordinate(self):
        v.equal_bits([0., 1.], [0., 1.], 'test')
        with self.assertRaises(v.Mismatch) as failure:
            v.equal_bits([[-0., 1.]], [[0., 1.]], 'test')
        self.assertEqual(failure.exception.details['index'], [0, 0])
        self.assertEqual(failure.exception.details['actual_bits'], '8000000000000000')
        self.assertEqual(failure.exception.details['expected_bits'], '0000000000000000')

    def test_nonfinite_shape_and_typed_metadata_rejected(self):
        for a, b in (([float('nan')], [0.]), ([1.], [1., 2.])):
            with self.assertRaises(v.Mismatch):
                v.equal_bits(a, b, 'test')
        with self.assertRaises(v.Mismatch):
            v.equal(True, 1, 'integer')
        with self.assertRaises(v.Mismatch):
            v.matrix(dict(columns=7, a=[1.], b=[1.]))

    def test_affine_direction_and_signed_zero_are_literal(self):
        q, _ = v.basis(spec(), v.I(1.), 0)
        v.equal_bits(q, [.1, 2.], 'affine')
        values = v.state_queries(spec(), 0.)
        self.assertEqual(len(values), 20)
        self.assertEqual(values[0]['context'], dict(kind='current', derivative=0, sign=1, tau=0.))
        self.assertEqual(values[10]['context'], dict(kind='current', derivative=0, sign=-1, tau=0.))
        self.assertEqual(np.asarray(values[10]['q'])[1].view(np.uint64), 1 << 63)
        self.assertEqual(values[1]['context']['tau'], .13)
        self.assertEqual(values[7]['context']['tau'], .16)

    def test_seventh_zero_coefficient_and_original_pad_are_checked(self):
        queries = v.state_queries(spec(True), 1.)
        self.assertEqual(len(queries[0]['q']), 7)
        self.assertEqual(np.asarray(queries[0]['q'])[6].view(np.uint64), 0)
        self.assertEqual(np.asarray(queries[10]['q'])[6].view(np.uint64), 1 << 63)
        self.assertGreater(queries[0]['pad'], 2e-10)
        bad = spec(True); bad['scale'].pop()
        with self.assertRaises(v.Mismatch):
            v.basis(bad, v.I(0.), 0)

    def test_measurement_positive_negative_rows_and_plain_qr_targets(self):
        history = [[0., .25, .1], [1., .5, .1]]
        a, b = v.measurements(spec(), history)
        v.equal_bits(a, [[.1, 0.], [-.1, -0.], [.1, 2.], [-.1, -2.]], 'measurement')
        self.assertTrue(np.all(np.isfinite(b)))
        self.assertGreater(b[0], .1)
        self.assertGreater(b[2], .35)
        self.assertEqual([x[1]-spec()['offset'] for x in history], [0., .25])

    def test_coordinate_digest_uses_original_literal_not_dtoa(self):
        spelling = b'{"record":"bootstrap_node","spec":{"amplitude":0.0,"reference":1e+03,"scale":[0.1,2.0]}}'
        value = json.loads(spelling)['spec']
        expected = hashlib.sha256(b'{"reference":1e+03,"scale":[0.1,2.0]}').hexdigest()
        self.assertEqual(v.coordinate_sha(spelling, value), expected)


class ReplayFaultTests(unittest.TestCase):
    def test_available_history_and_yaw_generation_are_causal(self):
        data = frames(); data[1]['available'] = 0; data[2]['recapture'] = 1
        replay = v.Replay(data, None); replay.advance(2)
        self.assertEqual(len(replay.histories[0, 0, 0]), 2)
        self.assertEqual(len(replay.histories[0, 3, 0]), 1)
        self.assertEqual(len(replay.histories[0, 3, 1]), 1)
        self.assertEqual(replay.generation, [0, 0, 0, 1, 0, 0])
        with self.assertRaises(v.Mismatch):
            replay.advance(1)

    def test_bad_clock_flags_and_unavailable_recapture_rejected(self):
        for kind in ('clock', 'flag', 'recapture', 'nonfinite'):
            data = frames()
            if kind == 'clock': data[1]['time'] = data[0]['time']
            elif kind == 'flag': data[0]['available'] = True
            elif kind == 'recapture': data[0].update(available=0, recapture=1)
            else: data[0]['values'][2] = float('inf')
            with self.subTest(kind=kind), self.assertRaises(v.Mismatch):
                v.Replay(data, None).advance(1)

    def test_append_requires_box_and_no_pending_rhs(self):
        replay = v.Replay(frames(), None)
        replay.states[0, 0, 0, 0] = dict(active=True, boxed=False, pending=False)
        with self.assertRaisesRegex(v.Mismatch, 'append.unstable_version'):
            replay.advance(0)

    def test_pool_duplicate_integer_signed_zero_and_missing_publication(self):
        replay = v.Replay([], None); a, b = np.eye(2), np.array([0., 1.])
        published = {}
        replay.pool([dict(id=0, a=[1., 0.], b=0.)], a, b, published, 0)
        self.assertEqual(published, {0: 0})
        for rows in ([dict(id=0, a=[1., 0.], b=0.)], [dict(id=1., b=1.)],
                     [dict(id=0, b=-0.)], [dict(id=1, b=1.)],
                     [dict(id=1, a=[0., 1.], b=1.)]*2):
            with self.subTest(rows=rows), self.assertRaises(v.Mismatch):
                replay.pool(rows, a, b, published, 1)
        replay.pool([dict(id=0, b=0.)], a, b, published, 1)
        with self.assertRaises(v.Mismatch):
            replay.pool([dict(id=0, b=0.)], a, b, published, 1)

    def test_rhs_applies_original_rounding_at_every_event(self):
        replay = v.Replay([], None); s = dict(spec=spec(True), pending=True,
            revision=0, initial_rows=16, initial_samples=2, extra_b=[],
            caps=[1., 1.], a=np.zeros((30, 7)), b=np.ones(30), product_start=None)
        s['spec']['amplitude'] = .5
        h = [[0., .25, .1], [1., .5, .1]]
        event = dict(previous_revision=0, rhs_revision=1, samples=2, new_cap=.5, changed_rows=2)
        replay.tighten(event, s, h)
        self.assertEqual(s['revision'], 1); self.assertFalse(s['pending'])
        self.assertEqual(s['caps'], [.5, .5])
        self.assertEqual(s['b'][14].hex(), '0x1.f800000000001p-1')
        with self.assertRaises(v.Mismatch):
            replay.tighten(event, s, h)

    def test_product_initialization_has_four_fixed_faces_before_box(self):
        replay = v.Replay([], None); original = spec(True)
        s = dict(spec=original, boxed=False, pending=False, initial_rows=2, initial_samples=1,
                 ranges=[[-1., 1.], [-.5, .5]], a=np.zeros((2, 7)), b=np.ones(2), extra_a=[], extra_b=[])
        products = v.product_bounds(original, s['ranges']); faces = np.zeros((4, 7))
        faces[0, 4] = faces[2, 5] = 1.; faces[1, 4] = faces[3, 5] = -1.
        event = dict(old_initial_rows=2, initial_rows=6, initial_samples=1, ranges=s['ranges'],
                     product_bounds=products, extra_a=faces.ravel().tolist(), extra_b=np.repeat(products, 2).tolist())
        replay.initialized_products(event, s)
        self.assertTrue(s['boxed']); self.assertEqual(s['product_start'], 2)
        self.assertEqual(s['a'].shape, (20, 7)); self.assertEqual(s['initial_rows'], 6)
        with self.assertRaises(v.Mismatch):
            replay.initialized_products(event, s)

    def test_coefficients_are_fixed_unit_queries_and_not_direction_sign_multiplied(self):
        q = v.coefficient_queries(7)
        self.assertEqual(len(q), 4); self.assertEqual(q[0]['q'][2], -1.)
        self.assertEqual(q[1]['q'][2], 1.); self.assertEqual(q[2]['q'][3], -1.)
        self.assertTrue(all(np.asarray(query['q'])[0].view(np.uint64) == 0 for query in q))
        v.original_coefficients(q)
        q[0]['q'][0] = -0.
        with self.assertRaisesRegex(v.Mismatch, 'original.coefficient_q'):
            v.original_coefficients(q)

    def test_original_direction_mutation_is_rejected(self):
        original = spec(); supports = []
        for d in range(3):
            for sign in (-1, 1):
                q, pad = v.basis(original, v.I(1.)-v.I(original['reference']), d)
                supports.append(dict(derivative=d, sign=sign, tau=0., q=(q*sign).tolist(),
                                     pad=float((v.I(pad)+v.I(2e-10)).hi)))
        e = dict(supports=supports); v.original_directions(e, original, 1., True)
        e['supports'][0]['pad'] = 0.
        with self.assertRaisesRegex(v.Mismatch, 'original.pad'):
            v.original_directions(e, original, 1., True)

    def test_exclusive_output_and_literal_peek_preserve_bytes(self):
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory)/'source.jsonl'; source.write_bytes(b'{"a":-0.0}\n')
            cases = v.Cases(source)
            self.assertEqual(cases.peek(), (1, b'{"a":-0.0}', {'a': -0.}))
            self.assertIs(cases.peek(), cases.peek())
            self.assertEqual(cases.pop()[1], b'{"a":-0.0}')
            with self.assertRaises(StopIteration): cases.pop()
            path = Path(directory)/'review.json'; v.save(path, dict(pass_identity=False))
            with self.assertRaises(FileExistsError): v.save(path, dict(pass_identity=True))
            self.assertFalse(json.loads(path.read_text())['pass_identity'])

    def test_original_timing_identity_and_invalid_side_channel(self):
        event = dict(id=0, ready=False, H_s=0, includes_initialization=False,
                     through_frame_json_flush_s=.001)
        for field, bad in [('id', 1), ('ready', True), ('H_s', 1),
                           ('includes_initialization', 0), ('through_frame_json_flush_s', float('nan'))]:
            replay = v.Replay([], None); replay.closed = 1; replay.final = dict(ready=False)
            with self.subTest(field=field), self.assertRaises(v.Mismatch):
                replay.timing(dict(event, **{field: bad}))
        replay = v.Replay([], None); replay.closed = 1; replay.final = dict(ready=False)
        replay.timing(event)
        with self.assertRaisesRegex(v.Mismatch, 'timing.order'):
            replay.timing(event)


if __name__ == '__main__':
    unittest.main()

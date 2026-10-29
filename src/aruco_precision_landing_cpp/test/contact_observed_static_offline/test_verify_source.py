import copy
from fractions import Fraction as F
import hashlib
import json
import math
from pathlib import Path
import socket
import tempfile
import unittest

try:
    import verify_source as reader
except ModuleNotFoundError:
    reader = None


class SourceReceiptMathTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(reader, "dynamic source verifier is not implemented")

    def cells(self):
        return [dict(start=k / 200., end=(k + 1) / 200.,
                     axis_error=[[[0., 0.] for _ in range(3)] for _ in range(6)],
                     balls=[1e-8] * 4) for k in range(200)]

    def test_full_cell_motion_contains_interior_quadratic_extremum(self):
        means = [[0., 0., 0.] for _ in range(6)]
        means[0] = [0., -1., 2.]
        result = reader.coverage_motion(self.cells(), means, 1000.)
        self.assertGreaterEqual(result["deck_motion"]["speed_mps"], 1.)
        self.assertGreaterEqual(result["deck_motion"]["acceleration_mps2"], 2.)
        self.assertEqual(result["trusted_horizon_s"], 1.)
        self.assertEqual(reader.polynomial([0., 1., -2.], 0, (F(0), F(1))), (F(0), F(1, 4)))

    def test_angular_acceleration_includes_moving_rotation_axes(self):
        means = [[0., 0., 0.] for _ in range(6)]
        for axis, speed in zip((3, 4, 5), (2., 3., 4.)):
            means[axis][1] = speed
        motion = reader.coverage_motion(self.cells(), means, 1000.)["deck_motion"]
        self.assertGreaterEqual(motion["angular_speed_radps"], 9.)
        self.assertGreaterEqual(motion["angular_acceleration_radps2"], 26.)

    def test_missing_cell_and_shrunken_ball_are_rejected(self):
        means = [[0., 0., 0.] for _ in range(6)]
        bad = self.cells()
        bad.pop(10)
        with self.assertRaises(reader.ProofRejected):
            reader.coverage_motion(bad, means, 1000.)
        bad = self.cells()
        bad[10]["axis_error"][0][0] = [-.1, .1]
        with self.assertRaises(reader.ProofRejected):
            reader.coverage_motion(bad, means, 1000.)

    def test_horizon_never_extends_the_original_task(self):
        means = [[0., 0., 0.] for _ in range(6)]
        horizon = reader.coverage_motion(self.cells(), means, 1029.9)["trusted_horizon_s"]
        self.assertLessEqual(F(1029.9) + F(horizon), F(1030))
        with self.assertRaises(reader.ProofRejected):
            reader.coverage_motion(self.cells(), means, 1030.)

    def test_nonfinite_or_inverted_intervals_are_rejected(self):
        means = [[0., 0., 0.] for _ in range(6)]
        for pair in ([1., -1.], [0., math.inf], [math.nan, 0.]):
            bad = self.cells()
            bad[0]["axis_error"][1][2] = pair
            with self.assertRaises(reader.ProofRejected):
                reader.coverage_motion(bad, means, 1000.)

    def test_outward_conversion_never_rounds_a_rational_bound_down(self):
        value = F(1, 10)
        self.assertGreaterEqual(F(reader.up(value)), value)
        self.assertLessEqual(F(reader.down(value)), value)

    def test_zero_flag_or_hash_cannot_replace_a_verified_prefix(self):
        verifier = reader.SourceVerifier()
        with self.assertRaises(reader.ProofRejected):
            verifier.issue_receipt({"ready": True, "H_s": 1., "artifact_sha256": "0" * 64})

    def test_missing_bootstrap_or_parent_half_cannot_delete_a_frequency_region(self):
        tree = reader.BootstrapProof(2, {"times": [1000.] * 4, "values": [0.] * 4,
                                       "errors": [.03] * 4}, 1005., {})
        with self.assertRaises((reader.ProofRejected, AssertionError, KeyError)):
            tree.finish(dict(axis=2, nodes=0, remaining_frontier=0, complete=True,
                             retained=[], phase_failures=0, support_backend_failures=0))

    def test_current_problem_wrong_revision_is_rejected_before_any_certificate(self):
        verifier = reader.SourceVerifier()
        verifier.histories[0] = dict(times=[1000.], values=[0.], errors=[.02])
        verifier.contexts[(0, 0, 0)] = dict(rhs_revision=2, active=True)
        with self.assertRaises(reader.ProofRejected):
            verifier.current_problem(dict(axis=0, axis_generation=0, original_leaf=0,
                                          samples=1, revision=1, observed=1000.))

    def affine_problem(self):
        verifier = reader.SourceVerifier()
        verifier.histories[0] = dict(times=[1000.], values=[0.], errors=[.02])
        spec = dict(first=1000., reference=1000., offset=0., amplitude=0., frequency=0.,
                    radius=0., product_factor=0., harmonic=False, scale=[.02, 8.])
        verifier.contexts[0, 0, 0] = dict(spec=spec, cap=0., init=1, m0=2, extra_a=[], extra_b=[],
            row_caps=[0.], pool={}, cache={}, active=True, interval=None, versioned_rhs=True,
            rhs_revision=0, pool_revision={}, pending_rhs=False, product_expected=False)
        event = dict(episode=0, axis=0, axis_generation=0, original_leaf=0, samples=1, revision=0,
                     observed=1000., spec=spec, queries_accepted=True,
                     problem=dict(columns=2, a=[.02, 0., -.02, 0., 1., 0., -1., 0., 0., 1., 0., -1.],
                                  b=[.02, .02, 1., 1., 1., 1.]))
        return verifier, event

    def test_full_current_problem_requires_every_physical_row_and_original_box(self):
        verifier, event = self.affine_problem()
        verifier.current_problem(event)
        self.assertEqual(verifier.counts["full_current_problems"], 1)
        for mode in ("observation", "box", "missing"):
            verifier, event = self.affine_problem()
            if mode == "observation":
                event["problem"]["b"][0] = .019
            elif mode == "box":
                event["problem"]["b"][2] = .99
            else:
                event["problem"]["b"].pop()
                event["problem"]["a"] = event["problem"]["a"][:-2]
            with self.assertRaises((reader.ProofRejected, AssertionError)):
                verifier.current_problem(event)

    def test_current_full_p_cannot_swap_a_previously_consumed_rhs(self):
        verifier, event = self.affine_problem()
        context = verifier.contexts[0, 0, 0]
        context["pool"][0] = ((.02, 0.), .020000001)
        context["pool_revision"][0] = 0
        with self.assertRaisesRegex(reader.ProofRejected, "CHANGED_CONSUMED_RHS"):
            verifier.current_problem(event)

    def live_publication_upper(self):
        verifier = reader.SourceVerifier()
        verifier.contexts[0, 0, 0] = dict(active=True, init=3, m0=6)
        box = [1., 0., -1., 0., 0., 1., 0., -1.]
        model = dict(id=0, axis=0, key=[0, 0, 0, 0], revision=2, samples=4,
                     problem=dict(columns=2, a=[0.] * 12 + box + [.5, .25, -.5, -.25],
                                  b=[1.] * 10 + [.75, .75]))
        dual = [0.] * 6 + [.5, 0.]
        weights = [0.] * 16
        weights[10] = .5
        record = dict(record="upper", leaf=0, q=[1., 0.], admitted=True,
                      reason="CURRENT_NONNEGATIVE_UPPER", full_backend_certificate=True,
                      initial_rows=6, physical_rows=8, weights=weights, numeric=[.1, 0.],
                      raw=dict(backend_attempted=True, sparse_bound=2., rows=[], weights=[],
                               backend=dict(valid=True, status=0, iterations=3, dual=dual,
                                            bound=1.25, primal=[.1, 0.])),
                      provider=dict(kind="CURRENT_NATIVE_PURIFICATION", model_id=0, revision=2,
                                    attempted=True, selected=False, total_s=.001, native_bound=1.25,
                                    valid=False, tight=False, reason="NO_CERTIFICATE", steps=0,
                                    pivots=0, zero_steps=0, kernel_s=0., erased_weight_max=0., upper=None))
        return verifier, model, record

    def test_live_native_dual_is_mapped_using_verified_initial_rows_without_changing_raw(self):
        verifier, model, record = self.live_publication_upper()
        original = copy.deepcopy(record)
        normalized = verifier.publication_records([model], [record])[0]
        self.assertEqual(record, original)
        self.assertIsNot(normalized, record)
        self.assertEqual(normalized["raw"]["backend"]["dual"], [0.] * 10 + [.5, 0.])
        expected_raw = copy.deepcopy(original["raw"])
        expected_raw["backend"]["dual"] = [0.] * 10 + [.5, 0.]
        self.assertEqual(normalized["raw"], expected_raw)
        reader.position_math.old.provider.upper(model, dict(q=[1., 0.], constant_exact="0"), normalized)

    def test_live_native_metadata_dual_shape_and_bound_are_independently_checked(self):
        for mutation in ("physical", "initial", "partial", "dual", "bound", "box", "history"):
            with self.subTest(mutation=mutation):
                verifier, model, record = self.live_publication_upper()
                if mutation == "physical":
                    record["physical_rows"] = 7
                elif mutation == "initial":
                    record["initial_rows"] = 4
                elif mutation == "partial":
                    del record["initial_rows"]
                elif mutation == "dual":
                    record["raw"]["backend"]["dual"].pop()
                elif mutation == "bound":
                    record["raw"]["backend"]["bound"] = 1.249
                elif mutation == "box":
                    model["problem"]["b"][6] = .99
                else:
                    verifier.contexts[0, 0, 0]["init"] = 2
                with self.assertRaises(reader.ProofRejected):
                    verifier.publication_records([model], [record])

    def test_legacy_and_explicit_cold_native_records_keep_their_original_row_order(self):
        verifier, model, record = self.live_publication_upper()
        for explicit in (False, True):
            cold = copy.deepcopy(record)
            if explicit:
                cold["initial_rows"] = cold["physical_rows"] = len(model["problem"]["b"])
            else:
                del cold["initial_rows"], cold["physical_rows"]
            cold["raw"]["backend"]["dual"] = [0.] * 10 + [.5, 0.]
            original = copy.deepcopy(cold)
            self.assertIs(verifier.publication_records([model], [cold])[0], cold)
            self.assertEqual(cold, original)
            reader.position_math.old.provider.upper(model, dict(q=[1., 0.], constant_exact="0"), cold)

    def test_node_means_use_the_original_level_rotation_and_neighboring_cells(self):
        cells = self.cells()
        cells[0]["balls"][0] = .1
        nodes = reader.forecast_nodes([[0., 0., 0.] for _ in range(6)], cells)
        self.assertEqual(len(nodes), 201)
        self.assertEqual(nodes[0]["q_wxyz"], [0., 1., 0., 0.])
        self.assertEqual(nodes[1]["balls"][0], .1)
        self.assertEqual(nodes[2]["balls"][0], 1e-8)
        self.assertEqual(nodes[0]["omega_ned"], [0., 0., 0.])
        self.assertEqual(nodes[0]["alpha_ned"], [0., 0., 0.])

    def test_world_recenter_keeps_a_nonzero_rounding_residual(self):
        means = [[0., 0., 0.] for _ in range(6)]
        means[0] = [.1, .2, 0.]
        world = copy.deepcopy(means)
        world[0][0] += .2
        world[0][1] += .1
        anchor = dict(time_s=1000., body_position_ned=[.2, 0., 0.],
                      body_velocity_ned=[.1, 0., 0.])
        intervals, residual = reader.world_intervals(self.cells(), means, world, anchor, 1000.)
        dp = F(.1) + F(.2) - F(world[0][0])
        dv = F(.2) + F(.1) - F(world[0][1])
        self.assertNotEqual(dp, 0)
        self.assertEqual(residual[0], dict(position_exact=str(dp), velocity_exact=str(dv)))
        self.assertLessEqual(intervals[0][0][0][0], dp + F(.005) * dv)
        self.assertGreaterEqual(intervals[0][0][0][1], dp)

    def test_runtime_epoch_is_bound_to_actual_physical_session(self):
        with tempfile.TemporaryDirectory() as temporary:
            attempt = Path(temporary) / "attempt"
            frame = attempt / "source" / "frame_0"
            frame.mkdir(parents=True)
            (attempt / "method_3_scene_0_contact_input.json").write_text('{"epoch": 7}')
            with self.assertRaisesRegex(reader.ProofRejected, "RUNTIME_EPOCH"):
                reader.SourceVerifier(8).verify_frame(frame)

    def test_failed_session_latches_and_never_overwrites_retained_receipts(self):
        with tempfile.TemporaryDirectory() as temporary:
            attempt = Path(temporary) / "attempt"
            frames = [attempt / "source" / f"frame_{tick}" for tick in range(2)]
            for tick, frame in enumerate(frames):
                frame.mkdir(parents=True)
                (frame / "result.json").write_text(json.dumps(dict(tick=tick)))
            (attempt / "source_frames.jsonl").write_text('{}\n{}\n')
            session = reader.ReceiptSession()
            first = dict(frame_directory=str(frames[0]), output=str(frames[0] / "receipt.json"), runtime_epoch=7)
            report = session.request(first)
            self.assertFalse(report["verified"])
            retained = Path(first["output"]).read_bytes()
            second = session.request(dict(frame_directory=str(frames[1]), output=str(frames[1] / "receipt.json"), runtime_epoch=7))
            self.assertFalse(second["verified"])
            self.assertIn("PROOF_SESSION_LATCHED", second["reason"])
            with self.assertRaisesRegex(reader.ProofRejected, "NEW_RECEIPT"):
                session.request(first)
            self.assertEqual(Path(first["output"]).read_bytes(), retained)

    def test_receipt_identity_covers_the_entire_final_document_except_itself(self):
        value = dict(verified=True, cells=[dict(balls=[.1, .2, .3, .4])], verification_wallclock_s=2.)
        expected = hashlib.sha256(json.dumps(value, sort_keys=True, separators=(",", ":"), allow_nan=False).encode()).hexdigest()
        reader.identify(value)
        self.assertEqual(value["artifact_sha256"], expected)
        value["cells"][0]["balls"][0] = 0.
        reader.identify(value)
        self.assertNotEqual(value["artifact_sha256"], expected)

    def test_socket_rejects_truncated_and_oversized_requests(self):
        for payload in (b'{"output": 1}', b'x' * 16385 + b'\n'):
            left, right = socket.socketpair()
            try:
                left.sendall(payload)
                left.shutdown(socket.SHUT_WR)
                with self.assertRaises(reader.ProofRejected):
                    reader.read_request(right)
            finally:
                left.close()
                right.close()


if __name__ == "__main__":
    unittest.main()

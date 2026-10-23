import copy
import math
import struct
import unittest

from trace_audit import CHANNELS, GRID, MAGIC, SCENES, TICKS, audit_trace, confirm_test_verdict, test_counts as coverage_counts, validate_seed_set


class RawTraceAudit(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.metadata = []
        output = bytearray(MAGIC)
        for tick in range(TICKS):
            cls.metadata.append(dict(tick=str(tick), epoch="1", time=str(1000.0 + 0.05 * tick),
                status="0" if tick == 0 else "1", valid="1", age="0", accepted_count=str(tick + 1),
                supported="1" if tick >= 19 else "0"))
            values = [(index + 1) * 1e-4 + tick * 1e-7 for index in range(GRID * CHANNELS)]
            output.extend(struct.pack("<II", tick, GRID))
            output.extend(struct.pack(f"<{GRID * CHANNELS}d", *values))
        cls.payload = bytes(output)
        cls.scales = [[1.0] * CHANNELS for _ in range(GRID)]

    def test_all_201x4_coordinates_and_original_supported_set(self):
        result = audit_trace(self.payload, self.metadata, self.scales)
        expected = [(index + 1) * 1e-4 + 600 * 1e-7 for index in range(GRID * CHANNELS)]
        self.assertEqual([x for row in result["maxima"] for x in row], expected)
        self.assertEqual(result["score"], expected[-1])
        self.assertEqual(result["supported_origins"], 582)
        self.assertEqual(result["unsupported_valid_origins"], 19)
        self.assertTrue(result["support_gate_pass"])

    def test_joint_equal_boundary_and_last_coordinate_violation(self):
        result = audit_trace(self.payload, self.metadata, self.scales)
        bounds = result["maxima"]
        self.assertTrue(audit_trace(self.payload, self.metadata, self.scales, bounds)["joint_inside"])
        bounds[-1][-1] -= 1e-10
        violation = audit_trace(self.payload, self.metadata, self.scales, bounds)
        self.assertFalse(violation["joint_inside"])
        self.assertEqual(violation["violating_coordinates"], [[200, 3]])

    def test_independent_joint_failure_must_match_original_classification(self):
        audited = dict(joint_inside=False, support_gate_pass=True, violating_coordinates=[[200, 3]])
        original = dict(joint_inside=False, support_gate_pass=True, violating_indices=[[200, 3]])
        confirm_test_verdict(audited, original)
        for field, value in (("joint_inside", True), ("support_gate_pass", False), ("violating_indices", [])):
            changed = {**original, field: value}
            with self.assertRaisesRegex(ValueError, "classification"):
                confirm_test_verdict(audited, changed)

    def test_missing_truncated_and_trailing_errors_are_rejected(self):
        for payload in (self.payload[:-1], self.payload[:len(MAGIC) + 7], self.payload + b"extra"):
            with self.assertRaises(ValueError):
                audit_trace(payload, self.metadata, self.scales)

    def test_error_values_must_be_finite_nonnegative_even_when_unsupported(self):
        for bad in (-1e-9, math.nan, math.inf):
            payload = bytearray(self.payload)
            struct.pack_into("<d", payload, len(MAGIC) + 8, bad)
            with self.assertRaisesRegex(ValueError, "negative or nonfinite"):
                audit_trace(bytes(payload), self.metadata, self.scales)

    def test_cannot_crop_support_or_change_accepted_count(self):
        for field, value in (("supported", "0"), ("accepted_count", "19")):
            metadata = copy.deepcopy(self.metadata)
            metadata[20][field] = value
            with self.assertRaisesRegex(ValueError, "supported set"):
                audit_trace(self.payload, metadata, self.scales)

    def test_updated_metadata_cannot_precede_initialization(self):
        metadata = copy.deepcopy(self.metadata)
        metadata[0]["status"] = "1"
        with self.assertRaisesRegex(ValueError, "initializ"):
            audit_trace(self.payload, metadata, self.scales)

    def test_tick_count_epoch_and_age_must_match(self):
        for field, value in (("tick", "21"), ("epoch", "2"), ("age", "nan"), ("valid", "0")):
            metadata = copy.deepcopy(self.metadata)
            metadata[20][field] = value
            with self.assertRaises(ValueError):
                audit_trace(self.payload, metadata, self.scales)
        payload = bytearray(self.payload)
        struct.pack_into("<I", payload, len(MAGIC) + 4, 200)
        with self.assertRaisesRegex(ValueError, "tick/count"):
            audit_trace(bytes(payload), self.metadata, self.scales)

    def test_invalid_table_and_empty_support_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "201x4"):
            audit_trace(self.payload, self.metadata, self.scales[:-1])
        scales = copy.deepcopy(self.scales)
        scales[200][3] = 0.0
        with self.assertRaisesRegex(ValueError, "positive"):
            audit_trace(self.payload, self.metadata, scales)
        metadata = copy.deepcopy(self.metadata)
        for row in metadata:
            row.update(status="0", accepted_count="1", supported="0")
        with self.assertRaisesRegex(ValueError, "no supported"):
            audit_trace(self.payload, metadata, self.scales)

    def test_full_seed_sets_and_95_coverage_keep_every_support_gate(self):
        protocol = {"seed_domains": {
            "calibration": dict(base=1510000000, replica_min=1, replica_max=99, per_scene=99),
            "test": dict(base=1610000000, replica_min=1, replica_max=100, per_scene=100),
        }}
        for role, count, base in (("calibration", 99, 1510000000), ("test", 100, 1610000000)):
            rows = [dict(scene=scene, role=role, seed=base + scene_index * 100000 + replica,
                         joint_inside=True, support_gate_pass=True)
                    for scene_index, scene in enumerate(SCENES) for replica in range(1, count + 1)]
            validate_seed_set(rows, protocol, role)
            with self.assertRaises(ValueError):
                validate_seed_set(rows[:-1], protocol, role)
            rows[0]["seed"] += 500000
            with self.assertRaises(ValueError):
                validate_seed_set(rows, protocol, role)
        rows = [dict(scene=scene, joint_inside=True, support_gate_pass=True) for scene in SCENES for _ in range(100)]
        for row in rows[:5]:
            row["joint_inside"] = False
        self.assertTrue(coverage_counts(rows)["pass_"])
        rows[5]["joint_inside"] = False
        self.assertFalse(coverage_counts(rows)["pass_"])
        rows[5]["joint_inside"] = True
        rows[99]["support_gate_pass"] = False
        self.assertFalse(coverage_counts(rows)["pass_"])


if __name__ == "__main__":
    unittest.main(verbosity=2)

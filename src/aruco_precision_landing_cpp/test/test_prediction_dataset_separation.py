#!/usr/bin/env python3
"""Synthetic metadata tests only; no real bag, ROS, calibration data or runtime authority."""
from __future__ import annotations

import copy
import hashlib
import contextlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

SCRIPTS = Path(__file__).resolve().parents[3] / "scripts"
sys.path.insert(0, str(SCRIPTS))
import evaluate_prediction_uncertainty_calibration as evaluator


def dataset(records):
    return {"episodes": records, "dataset_sha256": evaluator.canonical_evidence_hash(records)}


def seal(registry):
    registry.pop("registry_sha256", None)
    registry["registry_sha256"] = evaluator.canonical_evidence_hash(registry)
    return registry


def record(name, raw, split, usage=None):
    scenario, seed = evaluator.parse_episode_name(name)
    files = {"manifest.json": hashlib.sha256(name.encode()).hexdigest(),
             "bag/metadata.yaml": "1" * 64, "bag/data.db3": hashlib.sha256(raw).hexdigest()}
    evidence = {"episode": name, "scenario": scenario, "seed": seed, "file_sha256": files,
                "episode_sha256": hashlib.sha256(json.dumps(files, sort_keys=True, separators=(",", ":")).encode()).hexdigest()}
    if usage is None:
        usage = "DEVELOPMENT" if split == "development" else "UNUSED"
    return {**evidence, "split": split, "usage": usage}


def identity(entry):
    return {k: v for k, v in entry.items() if k not in {"split", "usage"}}


class PredictionDatasetSeparationTest(unittest.TestCase):
    def setUp(self):
        self.records = [record("static_s1", b"development", "development"),
                        record("static_s30001", b"design", "design"),
                        record("static_s40001", b"heldout", "heldout")]
        self.registry = seal({"schema": "prediction_calibration_dataset_registry_v1", "episodes": self.records})
        self.design = dataset([identity(self.records[1])])
        self.heldout = dataset([identity(self.records[2])])

    def test_valid_roles_match_exact_content_and_preserve_inputs(self):
        before = copy.deepcopy(self.registry)
        for role, selected, design in [("development", dataset([identity(self.records[0])]), None),
                                       ("design", self.design, None), ("heldout", self.heldout, self.design)]:
            self.assertEqual(evaluator.validate_dataset_registry(self.registry, selected, role, design),
                             self.registry["registry_sha256"])
        self.assertEqual(before, self.registry)

    def test_same_metadata_with_distinct_raw_payloads_is_allowed(self):
        self.assertEqual(len({x["file_sha256"]["bag/metadata.yaml"] for x in self.records}), 1)
        evaluator.validate_dataset_registry(self.registry, self.heldout, "heldout", self.design)

    def test_renamed_copied_payload_is_rejected_across_and_within_splits(self):
        for role, name in [("heldout", "static_s40002"), ("design", "static_s30002")]:
            with self.subTest(role=role):
                contaminated = copy.deepcopy(self.registry)
                contaminated["episodes"].append(record(name, b"design", role))
                seal(contaminated)
                with self.assertRaisesRegex(ValueError, "raw db3 content reused"):
                    evaluator.validate_dataset_registry(contaminated, self.heldout, "heldout", self.design)

    def test_registry_and_dataset_hash_tampering_is_rejected(self):
        bad = copy.deepcopy(self.registry); bad["episodes"][1]["seed"] = 30002
        with self.assertRaisesRegex(ValueError, "registry hash"):
            evaluator.validate_dataset_registry(bad, self.design, "design")
        bad = copy.deepcopy(self.design); bad["dataset_sha256"] = "f" * 64
        with self.assertRaisesRegex(ValueError, "dataset hash"):
            evaluator.validate_dataset_registry(self.registry, bad, "design")

    def test_invalid_registry_records_fail_before_scoring(self):
        for kind in range(8):
            with self.subTest(kind=kind):
                bad = copy.deepcopy(self.registry)
                if kind == 0: bad["episodes"].append(copy.deepcopy(bad["episodes"][0]))
                if kind == 1: bad["episodes"][1]["seed"] = True
                if kind == 2: bad["episodes"][1]["usage"] = "HELDOUT_USED"
                if kind == 3: bad["episodes"][1]["split"] = "final"
                if kind == 4: bad["episodes"][1]["file_sha256"].pop("bag/data.db3")
                if kind == 5: bad["episodes"][1]["file_sha256"]["manifest.json"] = "x" * 64
                if kind == 6: bad["episodes"] = bad["episodes"][1:]
                if kind == 7: bad["schema"] = "unregistered_schema"
                seal(bad)
                with self.assertRaises(ValueError):
                    evaluator.validate_dataset_registry(bad, self.design, "design")

    def test_formal_seed_namespace_and_selected_identity_are_not_aliases(self):
        bad = copy.deepcopy(self.registry)
        bad["episodes"][1] = record("static_s40002", b"other", "design")
        seal(bad)
        with self.assertRaises(ValueError): evaluator.validate_dataset_registry(bad, self.design, "design")
        wrong = dataset([identity(record("static_s30001", b"new raw bytes", "design"))])
        with self.assertRaisesRegex(ValueError, "identity/split"):
            evaluator.validate_dataset_registry(self.registry, wrong, "design")

    def test_duplicate_selection_and_wrong_role_are_rejected(self):
        with self.assertRaisesRegex(ValueError, "duplicate selected"):
            evaluator.validate_dataset_registry(self.registry, dataset(self.design["episodes"] * 2), "design")
        with self.assertRaises(ValueError):
            evaluator.validate_dataset_registry(self.registry, self.heldout, "design")

    def test_already_used_formal_episodes_cannot_be_scored_as_unused(self):
        for index, role, selected in [(1, "design", self.design), (2, "heldout", self.heldout)]:
            with self.subTest(role=role):
                bad = copy.deepcopy(self.registry); bad["episodes"][index]["usage"] = role.upper() + "_USED"; seal(bad)
                with self.assertRaisesRegex(ValueError, "already used"):
                    evaluator.validate_dataset_registry(bad, selected, role, self.design)

    def test_missing_or_changed_design_evidence_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "lacks original design"):
            evaluator.validate_dataset_registry(self.registry, self.heldout, "heldout")
        changed = dataset([identity(record("static_s30001", b"changed design", "design"))])
        with self.assertRaisesRegex(ValueError, "design artifact identity"):
            evaluator.validate_dataset_registry(self.registry, self.heldout, "heldout", changed)

    def _files(self, root):
        entries = []
        for index, name in enumerate(["static_s1", "static_s30001", "static_s40001"]):
            episode = root / name; (episode / "bag").mkdir(parents=True)
            (episode / "manifest.json").write_text(json.dumps({"git_commit": "a" * 40, "git_dirty": False,
                                                              "success": True, "evaluation_passed": True}))
            (episode / "bag/metadata.yaml").write_text("synthetic_opaque_metadata: true\n")
            (episode / "bag/data.db3").write_bytes(b"SYNTHETIC_OPAQUE_BYTES_" + str(index).encode())
            evidence = evaluator.episode_evidence(episode)
            entries.append({**evidence, "split": ["development", "design", "heldout"][index],
                            "usage": "DEVELOPMENT" if index == 0 else "UNUSED"})
        reg = seal({"schema": "prediction_calibration_dataset_registry_v1", "episodes": entries})
        registry_path = root / "registry.json"; registry_path.write_text(json.dumps(reg))
        replay = root / "replay_not_executed"; replay.write_text("dummy, never executed\n")
        return reg, registry_path, replay

    def _args(self, root, mode, output, registry=None, artifact=None):
        seed = {"development": 1, "design": 30001, "heldout": 40001}[mode]
        args = ["evaluator", "--mode", mode, "--dataset-root", str(root / f"static_s{seed}"),
                "--replay-executable", str(root / "replay_not_executed"), "--output-dir", str(output)]
        if registry is not None: args += ["--dataset-registry", str(registry)]
        if artifact is not None: args += ["--calibration-artifact", str(artifact)]
        return args

    def test_cli_missing_registry_never_scores_or_creates_output(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td); self._files(root); output = root / "out"
            with patch.object(sys, "argv", self._args(root, "design", output)), patch.object(evaluator, "score_episode") as score:
                with self.assertRaises(SystemExit): evaluator.main()
                score.assert_not_called(); self.assertFalse(output.exists())

    def test_cli_copied_payload_is_rejected_before_score_and_output(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td); reg, rp, _ = self._files(root)
            reg["episodes"][2] = {**reg["episodes"][2], **identity(record("static_s40001", b"different", "heldout"))}
            reg["episodes"][2]["file_sha256"]["bag/data.db3"] = reg["episodes"][1]["file_sha256"]["bag/data.db3"]
            # Recompute episode identity, so the failure tests raw duplication, not a stale hash.
            files = reg["episodes"][2]["file_sha256"]
            reg["episodes"][2]["episode_sha256"] = hashlib.sha256(json.dumps(files, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
            seal(reg); rp.write_text(json.dumps(reg)); output = root / "out"
            with patch.object(sys, "argv", self._args(root, "design", output, rp)), patch.object(evaluator, "score_episode") as score:
                with self.assertRaisesRegex(ValueError, "raw db3 content reused"): evaluator.main()
                score.assert_not_called(); self.assertFalse(output.exists())

    def _mock_score(self, episode, replay, mode, maximum_age):
        scenario, seed = evaluator.parse_episode_name(episode.name)
        samples = [evaluator.HorizonSample(episode.name, scenario, seed, k, 1., 1., .01, h, "VALID",
                   {q: .001 + k * .0001 for q in evaluator.QUANTITIES},
                   {q: (0., 0., 0.) for q in evaluator.VECTOR_QUANTITIES},
                   {q: .02 for q in evaluator.QUANTITIES}) for h in (0., .1) for k in range(100)]
        return samples, {0.: 100, .1: 100}, {"scope": "SYNTHETIC_MOCK_SCORE_ONLY"}

    def test_actual_main_preserves_design_evidence_and_receipt_then_checks_heldout(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td); reg, rp, _ = self._files(root); design_out = root / "design_out"
            with contextlib.redirect_stdout(io.StringIO()), patch.object(evaluator, "score_episode", side_effect=self._mock_score) as score, patch.object(evaluator, "ground_truth_leakage_audit", return_value={"pass": True}):
                with patch.object(sys, "argv", self._args(root, "design", design_out, rp)):
                    self.assertEqual(evaluator.main(), 0)
                self.assertEqual(score.call_count, 1)
                artifact_path = design_out / "calibration_artifact.json"
                artifact = json.loads(artifact_path.read_text())
                self.assertEqual(artifact["schema"], "prediction_uncertainty_calibration_v2")
                self.assertEqual(artifact["dataset_registry_sha256"], reg["registry_sha256"])
                self.assertEqual(artifact["design_dataset"]["episodes"][0]["episode"], "static_s30001")
                self.assertTrue(json.loads((design_out / "dataset_use_receipt.json").read_text())["registry_usage_update_required"])
                reg["episodes"][1]["usage"] = "DESIGN_USED"; seal(reg); rp.write_text(json.dumps(reg))
                with patch.object(sys, "argv", self._args(root, "heldout", root / "heldout_out", rp, artifact_path)):
                    self.assertEqual(evaluator.main(), 0)
                self.assertEqual(score.call_count, 2)

    def test_cli_old_and_corrupt_artifact_are_rejected_before_score(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td); _, rp, _ = self._files(root); ap = root / "artifact.json"
            for artifact in [{"schema": "prediction_uncertainty_calibration_v1"},
                             {"schema": "prediction_uncertainty_calibration_v2", "dataset_registry_sha256": "a" * 64,
                              "artifact_sha256": "f" * 64, "maximum_calibrated_prediction_age_s": .1}]:
                ap.write_text(json.dumps(artifact)); output = root / "rejected_output"
                with patch.object(sys, "argv", self._args(root, "heldout", output, rp, ap)), patch.object(evaluator, "score_episode") as score:
                    with self.assertRaises(ValueError): evaluator.main()
                    score.assert_not_called(); self.assertFalse(output.exists())

    def test_registered_bytes_changing_during_score_produce_no_calibration(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td); _, rp, _ = self._files(root); output = root / "changed_out"
            def change_after_score(episode, replay, mode, maximum_age):
                result = self._mock_score(episode, replay, mode, maximum_age)
                (episode / "bag/data.db3").write_bytes(b"MUTATED_DURING_SYNTHETIC_SCORE")
                return result
            with patch.object(sys, "argv", self._args(root, "design", output, rp)), patch.object(evaluator, "score_episode", side_effect=change_after_score):
                with self.assertRaisesRegex(RuntimeError, "changed during scoring"): evaluator.main()
                self.assertTrue(output.is_dir())
                self.assertEqual(list(output.iterdir()), [])

    def test_development_diagnostics_keep_existing_no_registry_entry(self):
        with tempfile.TemporaryDirectory() as td:
            root = Path(td); self._files(root)
            with contextlib.redirect_stdout(io.StringIO()), patch.object(sys, "argv", self._args(root, "development", root / "out")), patch.object(evaluator, "score_episode", side_effect=self._mock_score), patch.object(evaluator, "ground_truth_leakage_audit", return_value={"pass": True}):
                self.assertEqual(evaluator.main(), 0)
            self.assertFalse((root / "out/dataset_use_receipt.json").exists())


if __name__ == "__main__":
    unittest.main()

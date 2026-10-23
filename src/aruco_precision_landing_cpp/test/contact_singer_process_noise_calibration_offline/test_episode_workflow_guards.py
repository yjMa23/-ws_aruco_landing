import hashlib
import json
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

from run_episode import run, verify_frozen


class EpisodeWorkflowGuards(unittest.TestCase):
    def settings(self, temporary, role, protocol):
        directory = Path(temporary)
        path = directory / "protocol.json"
        path.write_text(json.dumps(protocol))
        return SimpleNamespace(
            protocol=path, protocol_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
            role=role, scene=0, replica=1, profiles=directory / "profiles.csv",
            primary=directory / "primary", secondary=directory / "secondary",
            generator=directory / "generator", sensor_input=None, artifact=None,
            artifact_receipt=None, output=directory / "output",
        )

    def test_unfrozen_calibration_and_test_do_not_create_output(self):
        for role in ("calibration", "test"):
            with tempfile.TemporaryDirectory() as temporary:
                args = self.settings(temporary, role, {"frozen": False})
                with self.assertRaisesRegex(ValueError, "frozen source protocol"):
                    run(args)
                self.assertFalse(args.output.exists())

    def test_test_role_requires_sealed_artifact_before_generation(self):
        protocol = {"seed_domains": {"test": {"base": 1610000000, "replica_min": 1, "replica_max": 100}}}
        with tempfile.TemporaryDirectory() as temporary:
            args = self.settings(temporary, "test", protocol)
            with patch("run_episode.verify_frozen"), patch("run_episode.command") as launch:
                with self.assertRaisesRegex(ValueError, "sealed calibration artifact"):
                    run(args)
                launch.assert_not_called()
            self.assertFalse(args.output.exists())

    def test_existing_development_output_is_preserved(self):
        protocol = {"seed_domains": {"development": {"base": 1100000000, "replica_min": 1, "replica_max": 1}}}
        with tempfile.TemporaryDirectory() as temporary:
            args = self.settings(temporary, "development", protocol)
            args.sensor_input = Path(temporary) / "frozen_sensor"
            args.output.mkdir()
            marker = args.output / "existing"
            marker.write_bytes(b"protected failure evidence")
            with self.assertRaises(FileExistsError):
                run(args)
            self.assertEqual(marker.read_bytes(), b"protected failure evidence")

    def test_changed_frozen_source_is_rejected(self):
        protocol = {"frozen": True, "source_sha256": {
            "src/aruco_precision_landing_cpp/test/contact_singer_process_noise_calibration_offline/run_episode.py": "0" * 64,
        }}
        with tempfile.TemporaryDirectory() as temporary:
            args = self.settings(temporary, "calibration", protocol)
            with self.assertRaisesRegex(ValueError, "implementation changed"):
                verify_frozen(args, protocol)
            self.assertFalse(args.output.exists())

    def test_changed_runtime_dependency_is_rejected(self):
        with tempfile.TemporaryDirectory() as temporary:
            dependency = Path(temporary) / "runtime_fixture"
            dependency.write_bytes(b"changed runtime bytes")
            source = Path(__file__).parent / "run_episode.py"
            protocol = {"frozen": True, "source_sha256": {
                "src/aruco_precision_landing_cpp/test/contact_singer_process_noise_calibration_offline/run_episode.py":
                    hashlib.sha256(source.read_bytes()).hexdigest(),
            }, "external_runtime_sha256": {str(dependency): "0" * 64}}
            args = self.settings(temporary, "calibration", protocol)
            with self.assertRaisesRegex(ValueError, "runtime dependency changed"):
                verify_frozen(args, protocol)
            self.assertFalse(args.output.exists())


if __name__ == "__main__":
    unittest.main(verbosity=2)

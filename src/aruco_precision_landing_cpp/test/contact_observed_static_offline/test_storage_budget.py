import json
from pathlib import Path
import subprocess
import sys
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import patch

try:
    import storage_budget as storage
except ModuleNotFoundError:
    storage = None


class StorageBudgetTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(storage, "storage budget helper is not implemented")
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.free = patch.object(storage.os, "statvfs", return_value=
                                 SimpleNamespace(f_bavail=1000, f_frsize=1))
        self.free.start()
        self.addCleanup(self.free.stop)

    def budget(self, **changes):
        options = dict(persistent_cap_bytes=100, scratch_cap_bytes=80,
                       free_floor_bytes=20, seal_bytes=10)
        options.update(changes)
        return storage.StorageBudget(self.root, **options)

    def test_aggregate_attempts_and_seal_stop_before_prefix_changes(self):
        for name, size in [("attempt_1", 30), ("attempt_2", 40)]:
            (self.root / name).mkdir()
            (self.root / name / "prefix").write_bytes(b"x" * size)
        guard = self.budget()
        self.assertEqual(guard.check(next_bytes=10, inflight_bytes=10)["persistent_bytes"], 70)
        with self.assertRaises(storage.StorageBlocked) as error:
            guard.check(next_bytes=11, inflight_bytes=10)
        self.assertEqual(error.exception.detail["reason"], "persistent_cap")
        self.assertEqual((self.root / "attempt_1/prefix").read_bytes(), b"x" * 30)

    def test_scratch_is_separate_and_bounded(self):
        (self.root / "scratch").mkdir()
        (self.root / "scratch/raw").write_bytes(b"x" * 60)
        (self.root / "trace").write_bytes(b"x" * 50)
        guard = self.budget()
        result = guard.check(next_bytes=20, scratch=True)
        self.assertEqual((result["persistent_bytes"], result["scratch_bytes"]), (50, 60))
        with self.assertRaises(storage.StorageBlocked) as error:
            guard.check(next_bytes=21, scratch=True)
        self.assertEqual(error.exception.detail["reason"], "scratch_cap")

    def test_free_floor_includes_next_inflight_and_seal(self):
        with patch.object(storage.os, "statvfs", return_value=
                          SimpleNamespace(f_bavail=59, f_frsize=1)):
            with self.assertRaises(storage.StorageBlocked) as error:
                self.budget().check(next_bytes=20, inflight_bytes=10)
        self.assertEqual(error.exception.detail["reason"], "free_floor")
        self.assertEqual(error.exception.detail["required_free_bytes"], 60)

    def test_read_only_dependency_symlink_is_not_followed(self):
        with tempfile.TemporaryDirectory() as external:
            Path(external, "old_evidence").write_bytes(b"x" * 200)
            (self.root / "dependency").symlink_to(external, target_is_directory=True)
            self.assertEqual(self.budget().check(next_bytes=0)["persistent_bytes"], 0)

    def test_invalid_sizes_and_external_scratch_fail_closed(self):
        for size in [-1, 1.5, True]:
            with self.assertRaises(ValueError):
                self.budget().check(next_bytes=size)
        with self.assertRaises(ValueError):
            self.budget(scratch_root=self.root.parent)

    def test_scratch_symlink_created_after_gate_is_rejected(self):
        guard = self.budget()
        with tempfile.TemporaryDirectory() as external:
            (self.root / "scratch").symlink_to(external, target_is_directory=True)
            with self.assertRaises(storage.StorageBlocked) as error:
                guard.check(next_bytes=0)
        self.assertEqual(error.exception.detail["reason"], "scratch_path_changed")

    def test_default_gate_reserves_full_record_and_seal_above_floor(self):
        with patch.object(storage.os, "statvfs", return_value=SimpleNamespace(
                f_bavail=2 * 1024 ** 3 + 32 * 1024 ** 2 - 1, f_frsize=1)):
            with self.assertRaises(storage.StorageBlocked) as error:
                storage.StorageBudget(self.root).check()
        self.assertEqual(error.exception.detail["reason"], "free_floor")

    def test_default_twelve_gib_boundary_includes_failure_seal(self):
        with patch.object(storage.os, "statvfs", return_value=SimpleNamespace(
                f_bavail=20 * storage.GIB, f_frsize=1)):
            guard = storage.StorageBudget(self.root)
            self.assertEqual(guard.persistent_cap_bytes, 12 * storage.GIB)
            payload = 12 * storage.GIB - storage.MAX_RECORD_BYTES
            result = guard.check(next_bytes=payload)
            self.assertEqual(result["persistent_cap_bytes"], 12 * storage.GIB)
            self.assertEqual(result["scratch_cap_bytes"], 2 * storage.GIB)
            self.assertEqual(result["free_floor_bytes"], 2 * storage.GIB)
            with self.assertRaises(storage.StorageBlocked) as error:
                guard.check(next_bytes=payload + 1)
        self.assertEqual(error.exception.detail["reason"], "persistent_cap")

    def test_unreadable_tree_cannot_be_reported_as_empty(self):
        with patch.object(storage.os, "scandir", side_effect=PermissionError("cannot inspect")):
            with self.assertRaises(storage.StorageBlocked) as error:
                self.budget().check(next_bytes=0)
        self.assertEqual(error.exception.detail["reason"], "storage_inspection_failed")

    def test_seal_preserves_failure_identity_and_never_overwrites(self):
        prefix = self.root / "prefix.bin"
        prefix.write_bytes(b"complete recorded prefix")
        receipt = self.root / "storage_failure.json"
        detail = {"reason": "free_floor", "free_bytes": 19}
        storage.seal_failure(receipt, detail, {"attempt": 2, "first_blocker": "wrong"})
        recorded = json.loads(receipt.read_text())
        self.assertEqual(recorded["first_blocker"], "BLOCKED_STORAGE")
        self.assertEqual(recorded["storage"], detail)
        self.assertEqual(recorded["attempt"], 2)
        original = receipt.read_bytes()
        with self.assertRaises(FileExistsError):
            storage.seal_failure(receipt, {"reason": "changed"})
        self.assertEqual(receipt.read_bytes(), original)
        self.assertEqual(prefix.read_bytes(), b"complete recorded prefix")

    def test_cli_rejection_is_json_with_nonzero_exit(self):
        command = [sys.executable, "-B", str(Path(storage.__file__)),
                   "--run-root", str(self.root), "--next-bytes", str(12 * storage.GIB)]
        result = subprocess.run(command, capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 2, result.stderr)
        detail = json.loads(result.stdout)
        self.assertEqual(detail["first_blocker"], "BLOCKED_STORAGE")
        self.assertEqual(detail["persistent_cap_bytes"], 12 * storage.GIB)

    def test_cli_default_is_twelve_gib_with_original_scratch_and_floor(self):
        command = [sys.executable, "-B", str(Path(storage.__file__)),
                   "--run-root", str(self.root), "--next-bytes", "0"]
        result = subprocess.run(command, capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        detail = json.loads(result.stdout)
        self.assertEqual(detail["persistent_cap_bytes"], 12 * storage.GIB)
        self.assertEqual(detail["scratch_cap_bytes"], 2 * storage.GIB)
        self.assertEqual(detail["free_floor_bytes"], 2 * storage.GIB)


if __name__ == "__main__":
    unittest.main()

"""Test-only aggregate storage gate; never delete or overwrite evidence.

All writable sinks must stay below run_root. Symlinks are read-only references.
Callers stop new work on rejection, close/fsync their streams, then seal_failure.
The gate is not an atomic reservation: callers must include every concurrent
writer's pending record and compression buffer in inflight_bytes.
"""
import argparse
import json
import os
from pathlib import Path
import stat


GIB = 1024 ** 3
MAX_RECORD_BYTES = 16 * 1024 ** 2


class StorageBlocked(RuntimeError):
    def __init__(self, detail):
        self.detail = {**detail, "first_blocker": "BLOCKED_STORAGE"}
        super().__init__("BLOCKED_STORAGE: " + detail["reason"])


def _size(value):
    if type(value) is not int or value < 0:
        raise ValueError("byte counts must be nonnegative integers")
    return value


def _tree_bytes(path, excluded=None):
    total = 0
    with os.scandir(path) as entries:
        for entry in entries:
            if Path(entry.path) == excluded:
                continue
            info = entry.stat(follow_symlinks=False)
            if stat.S_ISDIR(info.st_mode):
                total += _tree_bytes(Path(entry.path), excluded)
            elif stat.S_ISREG(info.st_mode):
                # Logical lengths also charge sparse files and repeated hard links.
                total += info.st_size
    return total


class StorageBudget:
    def __init__(self, run_root, scratch_root=None, *, persistent_cap_bytes=12 * GIB,
                 scratch_cap_bytes=2 * GIB, free_floor_bytes=2 * GIB,
                 seal_bytes=MAX_RECORD_BYTES):
        self.run_root = Path(run_root).resolve(strict=True)
        if not self.run_root.is_dir():
            raise ValueError("run_root must be an existing directory")
        self.scratch_root = Path(scratch_root or self.run_root / "scratch").resolve()
        if self.run_root not in self.scratch_root.parents:
            raise ValueError("scratch_root must be a child of run_root")
        self.persistent_cap_bytes = _size(persistent_cap_bytes)
        self.scratch_cap_bytes = _size(scratch_cap_bytes)
        self.free_floor_bytes = _size(free_floor_bytes)
        self.seal_bytes = _size(seal_bytes)

    def check(self, next_bytes=MAX_RECORD_BYTES, inflight_bytes=0, scratch=False):
        """Check before each request/record; pending bytes belong to its sink class.

        Scratch verification is sequential with producer work. The real free-space
        floor covers filesystem overhead beyond the logical evidence-byte caps.
        """
        pending = _size(next_bytes) + _size(inflight_bytes)
        try:
            if self.scratch_root.resolve() != self.scratch_root:
                raise StorageBlocked({"reason": "scratch_path_changed"})
            persistent = _tree_bytes(self.run_root, self.scratch_root)
            temporary = _tree_bytes(self.scratch_root) if self.scratch_root.exists() else 0
            filesystem = os.statvfs(self.run_root)
            free = filesystem.f_bavail * filesystem.f_frsize
        except OSError as error:
            raise StorageBlocked({"reason": "storage_inspection_failed",
                                  "error": repr(error)}) from error
        result = dict(persistent_bytes=persistent, scratch_bytes=temporary,
                      free_bytes=free, persistent_cap_bytes=self.persistent_cap_bytes,
                      scratch_cap_bytes=self.scratch_cap_bytes,
                      free_floor_bytes=self.free_floor_bytes, next_bytes=next_bytes,
                      inflight_bytes=inflight_bytes, seal_bytes=self.seal_bytes,
                      required_free_bytes=self.free_floor_bytes + pending + self.seal_bytes)
        reason = None
        if persistent + (0 if scratch else pending) + self.seal_bytes > self.persistent_cap_bytes:
            reason = "persistent_cap"
        elif temporary + (pending if scratch else 0) > self.scratch_cap_bytes:
            reason = "scratch_cap"
        elif free < result["required_free_bytes"]:
            reason = "free_floor"
        if reason:
            raise StorageBlocked({**result, "reason": reason})
        return {**result, "status": "PASS"}


def seal_failure(path, detail, metadata=None):
    """Durably create a receipt after callers stop and fsync existing prefix sinks."""
    document = {**(metadata or {}), "status": "BLOCKED_STORAGE",
                "first_blocker": "BLOCKED_STORAGE", "storage": detail}
    encoded = (json.dumps(document, indent=2, allow_nan=False) + "\n").encode()
    if len(encoded) > MAX_RECORD_BYTES:
        raise ValueError("failure receipt exceeds reserved record size")
    path = Path(path)
    with path.open("xb") as output:
        output.write(encoded)
        output.flush()
        os.fsync(output.fileno())
    directory = os.open(path.parent, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)
    return document


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-root", required=True, type=Path)
    parser.add_argument("--scratch-root", type=Path)
    parser.add_argument("--next-bytes", type=int, default=MAX_RECORD_BYTES)
    parser.add_argument("--inflight-bytes", type=int, default=0)
    parser.add_argument("--scratch", action="store_true")
    args = parser.parse_args()
    try:
        result = StorageBudget(args.run_root, args.scratch_root).check(
            args.next_bytes, args.inflight_bytes, args.scratch)
    except StorageBlocked as error:
        print(json.dumps(error.detail), flush=True)
        return 2
    except (OSError, ValueError) as error:
        print(json.dumps({"first_blocker": "BLOCKED_STORAGE", "reason": "invalid_storage_gate",
                          "error": repr(error)}), flush=True)
        return 2
    print(json.dumps(result), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

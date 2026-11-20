"""Test-only aggregate storage gate; never delete or overwrite evidence.

Writable sinks stay below run_root or its explicitly authorized evidence_root.
Symlinks are read-only references, never writable roots.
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


def _tree_bytes(path, excluded=()):
    total = 0
    with os.scandir(path) as entries:
        for entry in entries:
            if Path(entry.path) in excluded:
                continue
            try:
                info = entry.stat(follow_symlinks=False)
            except FileNotFoundError:
                # 同步归档可在枚举后释放已完整封存的临时raw；消失对象已不占目录字节。
                # 仅忽略此项ENOENT，扫描根/递归目录失败及其他IO异常仍由外层拒绝。
                continue
            if stat.S_ISDIR(info.st_mode):
                total += _tree_bytes(Path(entry.path), excluded)
            elif stat.S_ISREG(info.st_mode):
                # Logical lengths also charge sparse files and repeated hard links.
                total += info.st_size
    return total


class StorageBudget:
    def __init__(self, run_root, scratch_root=None, *, persistent_cap_bytes=96 * GIB,
                 scratch_cap_bytes=2 * GIB, free_floor_bytes=2 * GIB,
                 seal_bytes=MAX_RECORD_BYTES, evidence_root=None, sink_root=None):
        self.explicit_storage = evidence_root is not None
        self.run_root = Path(run_root).resolve(strict=True)
        if not self.run_root.is_dir():
            raise ValueError("run_root must be an existing directory")
        supplied = Path(evidence_root) if evidence_root is not None else self.run_root
        self.evidence_root = supplied.resolve(strict=True)
        if (not supplied.is_absolute() or supplied != self.evidence_root or
                not self.evidence_root.is_dir()):
            raise ValueError("evidence_root must be an existing canonical absolute directory")
        if self.evidence_root != self.run_root and self.evidence_root.is_relative_to(self.run_root / "scratch"):
            raise ValueError("persistent evidence_root cannot be inside scratch")
        self.sink_root = Path(sink_root or self.evidence_root).resolve()
        if not any(self.sink_root.is_relative_to(root) for root in (self.run_root, self.evidence_root)):
            raise ValueError("sink_root is outside authorized storage roots")
        supplied_scratch = Path(scratch_root or self.run_root / "scratch")
        self.scratch_root = supplied_scratch.resolve()
        self.external_scratch = not self.scratch_root.is_relative_to(self.run_root)
        if self.external_scratch and (not self.explicit_storage or not supplied_scratch.is_absolute() or
                supplied_scratch != self.scratch_root or not self.scratch_root.is_dir() or
                self.evidence_root not in self.scratch_root.parents):
            raise ValueError("external scratch_root must be an existing canonical child of evidence_root")
        if self.scratch_root == self.run_root:
            raise ValueError("scratch_root must be a child of run_root or explicit evidence_root")
        # 旧scratch历史与新临时目录共用原上限，不能因迁移而丢失或重复计费。
        self.scratch_roots = ((self.run_root / "scratch", self.scratch_root)
                              if self.external_scratch else (self.scratch_root,))
        if self.explicit_storage and any(self.sink_root.is_relative_to(path) for path in self.scratch_roots):
            raise ValueError("persistent sink cannot be inside original scratch")
        self.persistent_cap_bytes = _size(persistent_cap_bytes)
        self.scratch_cap_bytes = _size(scratch_cap_bytes)
        self.free_floor_bytes = _size(free_floor_bytes)
        self.seal_bytes = _size(seal_bytes)

    def check(self, next_bytes=MAX_RECORD_BYTES, inflight_bytes=0, scratch=False, sink=None):
        """Check before each request/record; pending bytes belong to its sink class.

        Scratch verification is sequential with producer work. The real free-space
        floor covers filesystem overhead beyond the logical evidence-byte caps.
        """
        pending = _size(next_bytes) + _size(inflight_bytes)
        try:
            if (any(root.resolve(strict=True) != root for root in (self.run_root, self.evidence_root)) or
                    self.sink_root.resolve() != self.sink_root):
                raise StorageBlocked({"reason": "storage_root_path_changed"})
            if any(path.resolve() != path for path in self.scratch_roots):
                raise StorageBlocked({"reason": "scratch_path_changed"})
            if self.external_scratch and not self.scratch_root.is_dir():
                raise StorageBlocked({"reason": "external_scratch_missing_or_not_directory",
                                      "scratch_root": str(self.scratch_root)})
            roots = sorted(set((self.run_root, self.evidence_root)), key=lambda path: len(path.parts))
            unique = [root for i, root in enumerate(roots) if not any(root.is_relative_to(parent) for parent in roots[:i])]
            persistent = sum(_tree_bytes(root, self.scratch_roots) for root in unique)
            temporary = sum(_tree_bytes(path) for path in self.scratch_roots if path.exists())
            target = self.run_root if not self.explicit_storage else (self.scratch_root if self.scratch_root.exists() else self.run_root) if scratch else Path(sink or self.sink_root)
            if self.explicit_storage and not scratch and any(target.is_relative_to(path) for path in self.scratch_roots):
                raise StorageBlocked({"reason": "persistent_sink_inside_scratch"})
            if target != target.resolve() or not any(target.is_relative_to(root) for root in roots):
                raise StorageBlocked({"reason": "unauthorized_or_changed_sink"})
            while not target.exists():
                target = target.parent
            filesystem = os.statvfs(target)
            free = filesystem.f_bavail * filesystem.f_frsize
        except OSError as error:
            raise StorageBlocked({"reason": "storage_inspection_failed",
                                  "error": repr(error), "error_filename": error.filename}) from error
        result = dict(persistent_bytes=persistent, scratch_bytes=temporary,
                      free_bytes=free, persistent_cap_bytes=self.persistent_cap_bytes,
                      scratch_cap_bytes=self.scratch_cap_bytes,
                      free_floor_bytes=self.free_floor_bytes, next_bytes=next_bytes,
                      inflight_bytes=inflight_bytes, seal_bytes=self.seal_bytes,
                      required_free_bytes=self.free_floor_bytes + pending + self.seal_bytes)
        if self.explicit_storage:
            result.update(storage_roots=list(map(str, unique)), sink_root=str(target))
        if self.external_scratch:
            result.update(scratch_root=str(self.scratch_root), scratch_roots=list(map(str, self.scratch_roots)))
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


def budget_for_case(case, *, run_root=None, evidence_root=None):
    """Bind receipt storage to a sealed runner command, or explicit standalone roots."""
    import hashlib
    case = Path(case).resolve(strict=True)
    command_path = case / 'command.json'
    if command_path.exists():
        from acceptance_admission import (authorized_evidence_root,
            validate_recovery_storage_command)
        command = json.loads(command_path.read_text())
        environment = command['environment']
        root = Path(environment['CONTACT_OBSERVED_STATIC_RUN_ROOT']).resolve(strict=True)
        evidence = Path(command.get('evidence_root', root)).resolve(strict=True)
        if command.get('cwd') != str(case) or command.get('run_root', str(root)) != str(root):
            raise ValueError('case command storage root changed')
        if environment.get('CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT', str(root)) != str(evidence):
            raise ValueError('case evidence environment changed')
        explicit_storage = 'evidence_root' in command
        if not explicit_storage and ('scratch_root' in command or
                'CONTACT_OBSERVED_STATIC_SCRATCH_ROOT' in environment):
            raise ValueError('scratch routing requires explicit recovery storage authorization')
        if explicit_storage:
            reference = command['authorization_preflight']
            preflight = Path(reference['path'])
            if (preflight != preflight.resolve(strict=True) or not preflight.is_relative_to(root) or
                    hashlib.sha256(preflight.read_bytes()).hexdigest() != reference['sha256']):
                raise ValueError('case preflight identity changed')
            authorization = json.loads(preflight.read_text())
            config = validate_recovery_storage_command(root, authorization, command, case)
            status = 'PASS_STORAGE_PREFLIGHT_ONLY' if config['routed'] and command['mode'] == 'SOURCE_ONLY' else 'PASS'
            if (authorization.get('status') != status or (config['routed'] and reference.get('status') != status) or authorization.get('run_root') != str(root) or
                    authorized_evidence_root(root, authorization) != evidence or
                    reference.get('evidence_root') != str(evidence)):
                raise ValueError('case evidence root is not explicitly authorized')
        if ((run_root is not None and Path(run_root).resolve(strict=True) != root) or
                (evidence_root is not None and Path(evidence_root).resolve(strict=True) != evidence)):
            raise ValueError('trusted receipt roots differ from command')
    else:
        if evidence_root is not None and run_root is None:
            raise ValueError('standalone evidence root requires explicit ledger root')
        root = Path(run_root or case.parent).resolve(strict=True)
        evidence = Path(evidence_root or root).resolve(strict=True)
        if evidence != root:
            raise ValueError('standalone worker cannot authorize an external evidence root')
        explicit_storage = False
        if not case.is_relative_to(root):
            raise ValueError('standalone receipt case is outside its ledger root')
    options = ({key: config[key] for key in ['persistent_cap_bytes', 'scratch_cap_bytes', 'free_floor_bytes']}
               if explicit_storage else {})
    if explicit_storage and 'scratch_root' in config:
        options['scratch_root'] = config['scratch_root']
    return StorageBudget(root, evidence_root=evidence, sink_root=case, **options) if explicit_storage else StorageBudget(root)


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
    parser.add_argument("--evidence-root", type=Path)
    parser.add_argument("--sink", type=Path)
    parser.add_argument("--next-bytes", type=int, default=MAX_RECORD_BYTES)
    parser.add_argument("--inflight-bytes", type=int, default=0)
    parser.add_argument("--scratch", action="store_true")
    args = parser.parse_args()
    try:
        command = args.sink / 'command.json' if args.sink is not None else None
        if (args.evidence_root is not None and args.sink is not None and
                args.scratch_root is None and command.exists() and
                (not args.scratch or 'scratch_root' in json.loads(command.read_text()))):
            if (not args.sink.is_absolute() or args.sink.is_symlink() or
                    args.sink != args.sink.resolve(strict=True) or
                    command.is_symlink() or not command.is_file()):
                raise ValueError('case sink and command must be canonical regular paths')
            # 与receipt复用同case哈希授权；无command的旧CLI仍维持默认96GiB。
            budget = budget_for_case(args.sink, run_root=args.run_root, evidence_root=args.evidence_root)
        else:
            budget = StorageBudget(args.run_root, args.scratch_root, evidence_root=args.evidence_root,
                                   sink_root=args.sink)
        result = budget.check(args.next_bytes, args.inflight_bytes, args.scratch)
    except StorageBlocked as error:
        print(json.dumps(error.detail), flush=True)
        return 2
    except (OSError, ValueError, KeyError, TypeError) as error:
        print(json.dumps({"first_blocker": "BLOCKED_STORAGE", "reason": "invalid_storage_gate",
                          "error": repr(error)}), flush=True)
        return 2
    print(json.dumps(result), flush=True)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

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


    def test_closed_frame_raw_release_after_enumeration_counts_only_remaining_bytes(self):
        from contextlib import contextmanager
        raw=self.root/'temporary_raw';raw.write_bytes(b'r'*60)
        encoded=self.root/'permanent_gzip';encoded.write_bytes(b'z'*40)
        real_scandir=storage.os.scandir
        @contextmanager
        def remove_after_enumeration(path):
            with real_scandir(path) as entries: snapshot=list(entries)
            if Path(path)==self.root and raw.exists():raw.unlink()
            yield iter(snapshot)
        with patch.object(storage.os,'scandir',side_effect=remove_after_enumeration):
            result=self.budget().check(next_bytes=1)
        self.assertEqual(result['persistent_bytes'],40)
        self.assertEqual(encoded.read_bytes(),b'z'*40)
        with self.assertRaises(storage.StorageBlocked) as failure:self.budget(persistent_cap_bytes=40).check(next_bytes=1)
        self.assertEqual(failure.exception.detail['reason'],'persistent_cap')

    def test_missing_scan_root_still_blocks(self):
        guard=self.budget()
        self.root.rmdir()
        with self.assertRaises(storage.StorageBlocked) as failure:guard.check(next_bytes=1)
        self.assertEqual(failure.exception.detail['reason'],'storage_inspection_failed')

    def test_permission_error_during_entry_stat_still_blocks(self):
        from contextlib import contextmanager
        class Entry:
            path=str(self.root/'denied')
            def stat(self,follow_symlinks=False):raise PermissionError(13,'denied',self.path)
        @contextmanager
        def denied(path):yield iter([Entry()])
        with patch.object(storage.os,'scandir',side_effect=denied),self.assertRaises(storage.StorageBlocked) as failure:
            self.budget().check(next_bytes=1)
        self.assertEqual(failure.exception.detail['reason'],'storage_inspection_failed')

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

    def test_default_ninety_six_gib_boundary_includes_failure_seal(self):
        with patch.object(storage.os, "statvfs", return_value=SimpleNamespace(
                f_bavail=120 * storage.GIB, f_frsize=1)):
            guard = storage.StorageBudget(self.root)
            self.assertEqual(guard.persistent_cap_bytes, 96 * storage.GIB)
            payload = 96 * storage.GIB - storage.MAX_RECORD_BYTES
            result = guard.check(next_bytes=payload)
            self.assertEqual(result["persistent_cap_bytes"], 96 * storage.GIB)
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
                   "--run-root", str(self.root), "--next-bytes", str(96 * storage.GIB)]
        result = subprocess.run(command, capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 2, result.stderr)
        detail = json.loads(result.stdout)
        self.assertEqual(detail["first_blocker"], "BLOCKED_STORAGE")
        self.assertEqual(detail["persistent_cap_bytes"], 96 * storage.GIB)

    def test_cli_default_is_ninety_six_gib_with_original_scratch_and_floor(self):
        command = [sys.executable, "-B", str(Path(storage.__file__)),
                   "--run-root", str(self.root), "--next-bytes", "0"]
        result = subprocess.run(command, capture_output=True, text=True, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        detail = json.loads(result.stdout)
        self.assertEqual(detail["persistent_cap_bytes"], 96 * storage.GIB)
        self.assertEqual(detail["scratch_cap_bytes"], 2 * storage.GIB)
        self.assertEqual(detail["free_floor_bytes"], 2 * storage.GIB)




class StorageCliCaseAuthorizationTest(unittest.TestCase):
    def fixture(self,old=False):
        import test_recovery_storage_routing as routing
        unit=routing.RecoveryRoutingTest();unit.setUp();self.addCleanup(unit.doCleanups)
        if old:
            unit.auth.pop('storage_routing');unit.auth['persistent_cap_bytes']=96*storage.GIB
            unit.auth.update(full_functional_attempts_used=7,full_functional_attempts_limit=8,source_prefix_sequence=359)
        case,command,preflight=unit.command()
        return unit,case,command,preflight

    def cli(self,unit,case,*extra):
        command=[sys.executable,'-B',str(Path(storage.__file__)),
                 '--run-root',str(unit.root),'--evidence-root',str(unit.ext),'--sink',str(case),
                 '--next-bytes','0',*extra]
        result=subprocess.run(command,capture_output=True,text=True,check=False)
        self.assertTrue(result.stdout,result.stderr)
        return result,json.loads(result.stdout)

    def test_cli_uses_exact_hashed_case_authorization(self):
        unit,case,_,_=self.fixture();result,detail=self.cli(unit,case)
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(detail['persistent_cap_bytes'],112*storage.GIB)
        self.assertEqual(detail['scratch_cap_bytes'],2*storage.GIB)
        self.assertEqual(detail['free_floor_bytes'],2*storage.GIB)

    def test_cli_old_scope_and_no_command_stay_ninety_six(self):
        unit,case,_,_=self.fixture(old=True);result,detail=self.cli(unit,case)
        self.assertEqual(result.returncode,0,result.stderr);self.assertEqual(detail['persistent_cap_bytes'],96*storage.GIB)
        (case/'command.json').unlink();result,detail=self.cli(unit,case)
        self.assertEqual(result.returncode,0,result.stderr);self.assertEqual(detail['persistent_cap_bytes'],96*storage.GIB)

    def test_cli_tampered_identity_scope_and_cap_are_rejected(self):
        for mode in ['sha','cap','purpose','environment','mode']:
            with self.subTest(mode=mode):
                unit,case,command,preflight=self.fixture()
                if mode in ['sha','cap','purpose']:
                    auth=json.loads(preflight.read_text())
                    auth['persistent_cap_bytes']=113*storage.GIB if mode!='purpose' else auth['persistent_cap_bytes']
                    if mode=='purpose':auth['storage_purpose']='SOURCE_ONLY'
                    preflight.write_text(json.dumps(auth))
                    if mode!='sha':
                        import hashlib
                        command['authorization_preflight']['sha256']=hashlib.sha256(preflight.read_bytes()).hexdigest()
                elif mode=='environment':command['environment']['CONTACT_OBSERVED_STATIC_RUN_ROOT']=str(unit.ext)
                else:command['mode']='strict';command['environment']['CONTACT_OBSERVED_STATIC_MODE']='strict'
                (case/'command.json').write_text(json.dumps(command));result,detail=self.cli(unit,case)
                self.assertEqual(result.returncode,2,result.stderr);self.assertEqual(detail['first_blocker'],'BLOCKED_STORAGE')

    def test_cli_third_root_and_persistent_scratch_case_are_rejected(self):
        for mode in ['third','scratch']:
            with self.subTest(mode=mode):
                unit,case,command,_=self.fixture()
                target=unit.base/'third' if mode=='third' else unit.root/'scratch/diagnostic_9'
                target.mkdir(parents=True);command['cwd']=str(target);(target/'command.json').write_text(json.dumps(command))
                result,detail=self.cli(unit,target)
                self.assertEqual(result.returncode,2,result.stderr);self.assertEqual(detail['first_blocker'],'BLOCKED_STORAGE')

    def test_cli_case_or_command_symlink_is_rejected(self):
        for mode in ['case','command']:
            with self.subTest(mode=mode):
                unit,case,_,_=self.fixture()
                if mode=='case':
                    alias=unit.root/'alias';alias.symlink_to(case,target_is_directory=True);case=alias
                else:
                    original=case/'command.json';target=case/'command.saved.json';original.rename(target);original.symlink_to(target)
                result,detail=self.cli(unit,case)
                self.assertEqual(result.returncode,2,result.stderr);self.assertEqual(detail['first_blocker'],'BLOCKED_STORAGE')

    def test_cli_new_scratch_profile_uses_same_case_hashed_authorization(self):
        import hashlib
        unit,case,command,preflight=self.fixture();selected=unit.ext/'scratch';selected.mkdir()
        auth=json.loads(preflight.read_text());auth['scratch_root']=str(selected);preflight.write_text(json.dumps(auth))
        command['authorization_preflight']['sha256']=hashlib.sha256(preflight.read_bytes()).hexdigest()
        command['scratch_root']=str(selected)
        command['environment'].update({key:str(selected) for key in ['TMPDIR','TMP','TEMP','CONTACT_OBSERVED_STATIC_SCRATCH_ROOT']})
        command['environment']['CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET']=str(selected/'proof.sock')
        (case/'command.json').write_text(json.dumps(command))
        result,detail=self.cli(unit,case,'--scratch')
        self.assertEqual(result.returncode,0,result.stderr)
        self.assertEqual(detail['persistent_cap_bytes'],112*storage.GIB)
        self.assertEqual(detail['scratch_root'],str(selected))

    def test_cli_scratch_mode_keeps_original_cap_and_bound(self):
        unit,case,_,_=self.fixture();(unit.root/'scratch').mkdir()
        result,detail=self.cli(unit,case,'--scratch')
        self.assertEqual(result.returncode,0,result.stderr);self.assertEqual(detail['persistent_cap_bytes'],96*storage.GIB)
        with (unit.root/'scratch/sparse').open('wb') as stream:stream.truncate(2*storage.GIB+1)
        result,detail=self.cli(unit,case,'--scratch')
        self.assertEqual(result.returncode,2,result.stderr);self.assertEqual(detail['reason'],'scratch_cap')


class ExternalScratchTest(unittest.TestCase):
    def setUp(self):
        self.temp=tempfile.TemporaryDirectory(dir='/dev/shm');self.addCleanup(self.temp.cleanup)
        self.base=Path(self.temp.name);self.root=self.base/'R';self.ext=self.base/'E'
        self.root.mkdir();self.ext.mkdir();self.old=self.root/'scratch';self.old.mkdir()
        self.scratch=self.ext/'scratch';self.scratch.mkdir()
        (self.old/'history').write_bytes(b'o'*10);(self.scratch/'future').write_bytes(b'n'*15)
        (self.root/'trace').write_bytes(b'p'*20);(self.ext/'trace').write_bytes(b'q'*30)

    def guard(self):
        try:return storage.StorageBudget(self.root,self.scratch,evidence_root=self.ext,
            persistent_cap_bytes=100,scratch_cap_bytes=30,free_floor_bytes=20,seal_bytes=10)
        except ValueError as error:self.fail('Explicit authorized external scratch must be supported: '+str(error))

    def test_old_and_external_scratch_share_one_cap_without_persistent_duplication(self):
        guard=self.guard()
        with patch.object(storage.os,'statvfs',return_value=SimpleNamespace(f_bavail=1000,f_frsize=1)):
            result=guard.check(next_bytes=5,scratch=True)
            self.assertEqual((result['persistent_bytes'],result['scratch_bytes']),(50,25))
            self.assertEqual(result['scratch_roots'],[str(self.old),str(self.scratch)])
            with self.assertRaises(storage.StorageBlocked) as error:guard.check(next_bytes=6,scratch=True)
            self.assertEqual(error.exception.detail['reason'],'scratch_cap')
        self.assertEqual((self.old/'history').read_bytes(),b'o'*10)

    def test_scratch_free_check_uses_selected_external_filesystem(self):
        guard=self.guard();targets=[]
        def free(path):
            targets.append(Path(path));return SimpleNamespace(f_bavail=100 if Path(path).is_relative_to(self.ext) else 1,f_frsize=1)
        with patch.object(storage.os,'statvfs',side_effect=free):
            self.assertEqual(guard.check(next_bytes=0,scratch=True)['free_bytes'],100)
            self.assertEqual(targets[-1],self.scratch)
            with self.assertRaises(storage.StorageBlocked):guard.check(next_bytes=0,sink=self.root)

    def test_both_scratch_paths_cannot_become_persistent_sinks_or_symlinks(self):
        guard=self.guard()
        for path in [self.old,self.scratch]:
            with self.subTest(path=path),self.assertRaises(storage.StorageBlocked):guard.check(next_bytes=0,sink=path)
        self.old.rename(self.root/'saved_old');self.old.symlink_to(self.ext,target_is_directory=True)
        with self.assertRaises(storage.StorageBlocked) as error:guard.check(next_bytes=0)
        self.assertEqual(error.exception.detail['reason'],'scratch_path_changed')

    def test_missing_external_scratch_never_falls_back_to_home(self):
        guard=self.guard();self.scratch.rename(self.ext/'saved_scratch')
        with patch.object(storage.os,'statvfs',return_value=SimpleNamespace(f_bavail=1000,f_frsize=1)) as free:
            with self.assertRaises(storage.StorageBlocked) as error:guard.check(next_bytes=1,scratch=True)
            self.assertEqual(error.exception.detail['reason'],'external_scratch_missing_or_not_directory')
            free.assert_not_called()

    def test_external_scratch_replaced_by_file_is_explicitly_blocked(self):
        guard=self.guard();self.scratch.rename(self.ext/'saved_scratch');self.scratch.write_bytes(b'not a directory')
        with self.assertRaises(storage.StorageBlocked) as error:guard.check(next_bytes=1,scratch=True)
        self.assertEqual(error.exception.detail['reason'],'external_scratch_missing_or_not_directory')

    def test_external_scratch_requires_canonical_authorized_existing_child(self):
        for path in [self.base,self.ext,self.ext/'missing']:
            with self.subTest(path=path),self.assertRaises(ValueError):
                storage.StorageBudget(self.root,path,evidence_root=self.ext)
        link=self.ext/'alias';link.symlink_to(self.scratch,target_is_directory=True)
        with self.assertRaises(ValueError):storage.StorageBudget(self.root,link,evidence_root=self.ext)
        with self.assertRaises(ValueError):storage.StorageBudget(self.root,self.scratch)


if __name__ == "__main__":
    unittest.main()

"""Frozen-only overlay validation and exact integer timing conversion."""
import fractions,math,os,random,struct,subprocess,tempfile,unittest
from pathlib import Path
import prepare
import run as diagnostic_run
from unittest.mock import patch

class Overlay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.original=Path(os.environ['CAUSAL_FROZEN_SOURCE'])/'src/aruco_precision_landing_cpp/test'
    def test_every_worker_math_token_is_preserved_by_insertions(self):
        for relative in prepare.INSERTS:
            original=(self.original/relative).read_bytes();changed=prepare.transform(relative,original).decode()
            for needle,addition in reversed(prepare.INSERTS[relative]):
                self.assertEqual(changed.count(needle+addition),1);changed=changed.replace(needle+addition,needle,1)
            self.assertEqual(changed.encode(),original)
    def test_diagnostic_parent_removes_only_frontier_merge_dispatch(self):
        original=(self.original/prepare.COORDINATOR).read_bytes();changed=prepare.transform(prepare.COORDINATOR,original).decode();start=original.decode().index(prepare.QUERY_BEGIN);end=original.decode().index(prepare.QUERY_END,start)
        self.assertEqual(changed,original.decode()[:start]+'            # Diagnostic only: no frontier or merge dispatch.\n'+original.decode()[end:]);self.assertNotIn("stdin.write(b'{\"record\":\"query\"}",changed)
    def test_drift_or_unknown_file_is_not_patched(self):
        for relative in prepare.EXPECTED:
            with self.assertRaises(ValueError):prepare.transform(relative,(self.original/relative).read_bytes()+b'\n')
        with self.assertRaises(ValueError):prepare.transform('unknown.cpp',b'')
    def test_ambiguous_or_absent_anchor_rejects(self):
        for text in ('none','anchor anchor'):
            with self.assertRaises(ValueError):prepare.insert(text,'anchor','extra')
    def test_failed_validation_creates_no_output(self):
        with tempfile.TemporaryDirectory()as td:
            root=Path(td);source=root/'source';test=source/'src/aruco_precision_landing_cpp/test'
            for relative in prepare.EXPECTED:
                p=test/relative;p.parent.mkdir(parents=True,exist_ok=True);p.write_bytes((self.original/relative).read_bytes())
            (test/prepare.WORKER).write_bytes(b'wrong source')
            with self.assertRaises(ValueError):prepare.prepare(source,root/'output',Path.cwd())
            self.assertFalse((root/'output').exists())
    def test_existing_output_is_preserved(self):
        with tempfile.TemporaryDirectory()as td:
            p=Path(td);(p/'keep').write_text('original')
            with self.assertRaises(ValueError):prepare.prepare(p/'absent',p,Path.cwd())
            self.assertEqual((p/'keep').read_text(),'original')
    def test_missing_build_and_fixture_inputs_are_fixed_to_the_recorded_git_ref(self):
        repository=Path(os.environ['CAUSAL_REPOSITORY']);source=Path(os.environ['CAUSAL_FROZEN_SOURCE']);files=prepare.recover_build_files(repository,source)
        self.assertIn('src/aruco_precision_landing_cpp/test/contact_owned_source_offline/CMakeLists.txt',files)
        for name in prepare.BUILD_FIXTURES:self.assertIn(name,files)
        for name,data in files.items():self.assertEqual(data,subprocess.check_output(['git','-C',str(repository),'show',prepare.BUILD_REF+':'+name]))
    def test_complete_runtime_import_is_checked_before_any_process_can_start(self):
        with patch('subprocess.Popen',side_effect=AssertionError('no process on import')):
            coordinator,wire=diagnostic_run.load(Path(os.environ['CAUSAL_INSTRUMENTED_SOURCE']))
        self.assertTrue(callable(coordinator.run));self.assertTrue(callable(wire.packets));self.assertTrue(callable(wire.control))

class IntegerTime(unittest.TestCase):
    def test_compiled_conversion_matches_independent_fraction_including_all_exponents(self):
        rng=random.Random(193);values=[(e<<52)|f|s for e in range(2048)for f in (0,0xfffffffffffff)for s in (0,1<<63)]+[rng.getrandbits(64)for _ in range(5000)]
        p=subprocess.run([str(Path(os.environ['CAUSAL_COST_BUILD'])/'cost_quantize')],input=''.join(f'{v:016x}\n'for v in values).encode(),capture_output=True,timeout=10.);self.assertEqual(p.returncode,0,p.stderr);out=p.stdout.decode().splitlines();self.assertEqual(len(out),len(values))
        for bits,line in zip(values,out):
            x=struct.unpack('>d',bits.to_bytes(8,'big'))[0];valid=math.isfinite(x)and x>=0;exact=(fractions.Fraction.from_float(x)*1_000_000_000).__floor__()if valid else 0;valid=valid and exact<1<<64;ns,ok=map(int,line.split());self.assertEqual(ok,valid,hex(bits));self.assertEqual(ns,exact if valid else 0,hex(bits))

if __name__=='__main__':unittest.main()

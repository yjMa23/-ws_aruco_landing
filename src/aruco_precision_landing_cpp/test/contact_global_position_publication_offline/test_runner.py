"""Runner guard/fault tests prohibit real native execution."""
from pathlib import Path
import hashlib
import json
import os
from types import SimpleNamespace
from unittest import mock
import tempfile
import unittest
import subprocess
import run_publication as run


class Runner(unittest.TestCase):
    def fixture(self,folder):
        root=Path(folder);files=[]
        for name in ('input','mapping','binary','library'):
            path=root/name;path.write_bytes(name.encode());path.chmod(0o700);files.append(dict(path=str(path),bytes=path.stat().st_size,sha256=hashlib.sha256(path.read_bytes()).hexdigest()))
        manifest=dict(output_path=str(root/'actual'),input=files[0],mapping=files[1],binary=files[2],libraries=[files[3]],cpu_seconds=1,wall_seconds=3,fixed_transaction_not_previously_run=True,ld_library_path=str(root));frozen=root/'frozen.json';frozen.write_text(json.dumps(manifest));return manifest,frozen,root/'actual'

    def execute_mocked(self,folder,effect=None):
        m,frozen,out=self.fixture(folder)
        with mock.patch.object(run,'INPUT_SHA',m['input']['sha256']),mock.patch.object(run,'OWNER_SHA',m['mapping']['sha256']),mock.patch.object(run.subprocess,'run',side_effect=effect,return_value=SimpleNamespace(returncode=0)) as child:
            run.execute(frozen,out)
        return json.loads((out/'runner.json').read_bytes()),child

    def test_cpu_limit_is_original_one_second(self):
        with mock.patch.object(run.resource,'setrlimit') as call:run.limits()
        call.assert_called_once_with(run.resource.RLIMIT_CPU,(1,1))

    def test_original_timeout_and_full_nonqualifying_result(self):
        with tempfile.TemporaryDirectory() as folder:result,child=self.execute_mocked(folder)
        self.assertEqual(child.call_args.kwargs['timeout'],3.);self.assertIs(child.call_args.kwargs['preexec_fn'],run.limits);self.assertEqual(result['exit'],0);self.assertTrue(result['subprocess_executed']);self.assertFalse(result['source_gate_pass']);self.assertFalse(result['adoptable'])

    def test_timeout_retains_files_and_null_exit(self):
        with tempfile.TemporaryDirectory() as folder:
            result,_=self.execute_mocked(folder,subprocess.TimeoutExpired('synthetic',3.));self.assertIsNone(result['exit']);self.assertEqual(result['failure'],'PARENT_WALL_WATCHDOG_3S');self.assertTrue((Path(folder)/'actual/raw.cpj').exists())

    def test_bad_input_and_executable_permissions_cannot_spawn(self):
        for kind in ('hash','permission','gate'):
            with tempfile.TemporaryDirectory() as folder:
                m,frozen,out=self.fixture(folder)
                if kind=='hash':Path(m['input']['path']).write_bytes(b'tampered')
                if kind=='permission':Path(m['binary']['path']).chmod(0o600)
                if kind=='gate':m['wall_seconds']=4;frozen.write_text(json.dumps(m))
                with mock.patch.object(run,'INPUT_SHA',m['input']['sha256']),mock.patch.object(run,'OWNER_SHA',m['mapping']['sha256']),mock.patch.object(run.subprocess,'run',side_effect=AssertionError('NO_NATIVE')) as child:run.execute(frozen,out)
                child.assert_not_called();result=json.loads((out/'runner.json').read_bytes());self.assertFalse(result['subprocess_executed']);self.assertIsNone(result['exit'])

    def test_existing_evidence_directory_is_never_overwritten(self):
        with tempfile.TemporaryDirectory() as folder:
            _,frozen,out=self.fixture(folder);out.mkdir();(out/'evidence').write_bytes(b'keep')
            with self.assertRaises(FileExistsError):run.execute(frozen,out)
            self.assertEqual((out/'evidence').read_bytes(),b'keep')

class SingleOutput(unittest.TestCase):
    def test_another_output_cannot_restart_frozen_transaction(self):
        with tempfile.TemporaryDirectory() as folder:
            fixture=Runner();_,frozen,_=fixture.fixture(folder);other=Path(folder)/"another_actual"
            with mock.patch.object(run.subprocess,"run",side_effect=AssertionError("NO_RESTART")) as child:run.execute(frozen,other)
            child.assert_not_called();self.assertIn("FROZEN_SINGLE_OUTPUT_PATH",json.loads((other/"runner.json").read_bytes())["failure"])

"""The native tool accepts only six-axis scalar math, including on failure paths."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from causal_reference_math import affine


class Probe(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binary=Path(os.environ['REFERENCE_BUILD'])/'reference_probe'
        if not cls.binary.is_file():raise ValueError('BUILT_SCALAR_REFERENCE_PROBE_REQUIRED')

    def run_case(self,data,flag=True):
        with tempfile.TemporaryDirectory()as directory:
            path=Path(directory)/'input.json';path.write_text(json.dumps(data));return subprocess.run([str(self.binary),*(['--math-only']if flag else []),str(path)],text=True,capture_output=True,timeout=3)

    def test_complete_scalar_reference_always_denies_source_adoption_and_full_goal(self):
        bounds=[[[4.9,5.1],[4.91,5.15]]]*6;r=self.run_case(bounds);self.assertEqual(r.returncode,0,r.stderr);v=json.loads(r.stdout);self.assertEqual(v['mean_pva'],[affine(b)for b in bounds]);self.assertTrue(v['scalar_reference_only'])
        for k in ('source_gate_pass','adoptable','full_offline_goal_pass'):self.assertIs(v[k],False)

    def test_bad_shape_order_and_nonfinite_json_keep_no_partial_reference_output(self):
        for data in ([],[[[0.,1.],[0.,1.]]]*5,[[[2.,1.],[0.,1.]]]*6,[[[None,1.],[0.,1.]]]*6):
            r=self.run_case(data);self.assertNotEqual(r.returncode,0);self.assertEqual(r.stdout,'');self.assertTrue(r.stderr)

    def test_explicit_math_only_switch_is_required(self):
        r=self.run_case([[[0.,1.],[0.,1.]]]*6,False);self.assertNotEqual(r.returncode,0);self.assertEqual(r.stdout,'')

"""Independent Fraction/80-digit checks of compiled physical ranges on every original cell."""
from copy import deepcopy
from fractions import Fraction as F
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from verify_position import check_snapshot,physical


class PhysicalReader(unittest.TestCase):
    def execute(self,value):
        with tempfile.TemporaryDirectory()as folder:
            p=Path(folder)/'input.json';p.write_text(json.dumps(value,allow_nan=False));result=subprocess.run([str(Path(os.environ['GLOBAL_POSITION_BUILD'])/'global_physical_probe'),str(p)],capture_output=True,timeout=3)
        self.assertEqual(result.returncode,0,result.stderr.decode());return json.loads(result.stdout)

    def test_all200_nonzero_physical_curvature_and_reference_acceleration_cells_match_exact_outer(self):
        for harmonic in (False,True):
            models=[];leaves=[];means=[]
            for axis in range(6):
                mean=[0.,.001,.001];means.append(mean);m=dict(id=axis,axis=axis,spec=dict(harmonic=harmonic,amplitude=.01 if harmonic else 0.),interval=[1.,2.]if harmonic else None);models.append(m);M,acc,J=physical.constants(m,mean);leaves.append(dict(id=axis,axis=axis,revision=9,upper=[[.001,.002],[.002,.001]],curvature=physical.outward(M),jerk=physical.outward(J),acceleration=[physical.outward(acc[0],False),physical.outward(acc[1])]))
            value=dict(synthetic=True,origin=1009.65,mean=means,leaves=leaves);snapshot=self.execute(value);data=dict(origin=1009.65,axes=[dict(models=[m])for m in models],reference_axes=[dict(curve=dict(kind='current_state_taylor',reference=1009.65,mean_pva=mean))for mean in means]);check_snapshot(data,leaves,snapshot)

    def test_analytic_stationary_point_can_lie_inside_a_narrow_original_cell(self):
        M=F(1);a=F(.001);c=M*F(.16)**2/2;theta=F(.0775)/F(.16);b=a+c*(2*theta-1);b=physical.outward(b);models=[dict(id=j,axis=j,spec=dict(harmonic=True,amplitude=1.),interval=[1.,1.])for j in range(6)];leaves=[dict(id=j,axis=j,revision=1,upper=[[.001,float(a)],[.001,b]],curvature=1.,jerk=1.,acceleration=[-1.,1.])for j in range(6)];value=dict(synthetic=True,origin=1009.65,mean=[[0.,0.,0.]]*6,leaves=leaves);snapshot=self.execute(value);data=dict(origin=1009.65,axes=[dict(models=[m])for m in models],reference_axes=[dict(curve=dict(kind='current_state_taylor',reference=1009.65,mean_pva=[0.,0.,0.]))for _ in models]);check_snapshot(data,leaves,snapshot);required=physical.restricted(a,F(b),M,(F(.075),F(.08)));self.assertGreaterEqual(F(snapshot['cells'][15]['axis_error'][0][0][1]),required)

    def test_invalid_small_probe_cannot_be_used_to_execute_large_original_model_set(self):
        value=dict(synthetic=False,leaves=[])
        with tempfile.TemporaryDirectory()as folder:
            p=Path(folder)/'bad.json';p.write_text(json.dumps(value));r=subprocess.run([str(Path(os.environ['GLOBAL_POSITION_BUILD'])/'global_physical_probe'),str(p)],capture_output=True,timeout=3)
        self.assertEqual(r.returncode,1);self.assertIn(b'synthetic only',r.stderr)

"""Independent closed-form/provenance checks; all data are already frozen regressions."""
from pathlib import Path
import hashlib, json, sys, unittest
from fractions import Fraction
import numpy as np
from scipy.linalg import expm
from scipy.spatial.transform import Rotation
from independent_replay import flow, bounds, distance


class IndependentSingerContinuous(unittest.TestCase):
    def test_closed_form_agrees_with_independent_exponential(self):
        m = np.zeros(20); m[1:10] = np.arange(9)*.017; m[10] = 1.
        for d in [0., .005, .017, .025, .049, .05]:
            actual = flow(m, np.array(d)); A = np.array([[0,1,0],[0,0,1],[0,0,-4.]])
            for k in range(3):
                expected = expm(d*A) @ m[[1+k,4+k,7+k]]
                np.testing.assert_allclose(actual[[1+k,4+k,7+k]], expected, atol=2e-15, rtol=0)

    def test_quaternion_sign_does_not_change_geodesic_error(self):
        q = Rotation.from_rotvec([.2,-.1,.01]).as_quat()[[3,0,1,2]]
        self.assertLess(float(distance(q,-q)), 1e-15)
        m = np.zeros(20); m[10:14] = q; m[14:17] = [.1,.2,-.3]; m[17:20] = [.2,-.3,.1]
        neg = m.copy(); neg[10:14] *= -1
        self.assertLess(float(distance(flow(m,np.array(.027))[10:14],flow(neg,np.array(.027))[10:14])), 1e-15)

    def test_conditional_envelope_contains_independent_accelerated_truth(self):
        left = np.zeros(20); left[10] = 1.; left[4:7] = [.1,-.2,.03]; left[7:10] = [.2,.1,-.1]
        right = flow(left, np.array(.05)); right[1:4] += [.001,-.002,.001]
        d = np.arange(1,50)*.001; prediction = flow(left,d)
        truth = lambda x: np.array([.001,0,0])+x*np.array([.101,-.199,.03])+.5*x*x*np.array([.5,-.3,.1])
        vel = lambda x: np.array([.101,-.199,.03])+x*np.array([.5,-.3,.1])
        L = np.array([np.linalg.norm(left[1:4]-truth(0)),np.linalg.norm(left[4:7]-vel(0)),0.,0.])
        R = np.array([np.linalg.norm(right[1:4]-truth(.05)),np.linalg.norm(right[4:7]-vel(.05)),0.,0.])
        radius = bounds(left,right,L,R,d)
        self.assertTrue(np.all(np.linalg.norm(prediction[:,1:4]-np.array([truth(t)for t in d]),axis=1)<=radius[:,0]))
        self.assertTrue(np.all(np.linalg.norm(prediction[:,4:7]-np.array([vel(t)for t in d]),axis=1)<=radius[:,1]))

    def test_artifact_proof_and_all84_literal_bounds_remain_frozen(self):
        r = Path(sys.argv[1]); sha = lambda p:hashlib.sha256(Path(p).read_bytes()).hexdigest()
        self.assertEqual(sha(r/'parent_artifact.json'),'6d150f79decf5bc7aa5b6e5d08134e9429e8640e74617a0f649aea1c552b1ccc')
        with (r/'derived_proof.json').open() as stream:
            proof = json.load(stream)
        self.assertEqual(proof['qualification_sha256'],sha(r/'qualification_contract.json'))
        root = Path.cwd()
        for name, value in proof['implementation'].items(): self.assertEqual(sha(root/name),value)
        with (r/'parent_artifact.json').open() as stream:
            artifact = json.load(stream)
        grid = artifact['global_bounds']; self.assertEqual(np.array(grid).shape,(21,4))
        self.assertTrue(all(Fraction.from_float(row[0])>Fraction.from_float(.005)for row in grid[1:]))

    def test_strict_wire_boundary_has_no_horizon_tolerance(self):
        now = 1023.15; wire = now+1.
        exact = Fraction.from_float(wire)-Fraction.from_float(now)
        self.assertEqual(exact,Fraction.from_float(wire-now))
        self.assertGreater(exact,1)
        self.assertEqual(sum((now+j*.05)-now<=1. for j in range(1,21)),19)


if __name__ == '__main__':
    unittest.main(argv=[sys.argv[0]],verbosity=2)

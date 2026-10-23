import io
import struct
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from independent_replay import flow_many,read_record,compare,reference


class IndependentReference(unittest.TestCase):
    def curve(self):
        c=np.zeros((21,20));c[:,0]=np.arange(21)*.05;c[:,1]=c[:,0]*.1;c[:,4]=.1;c[:,10]=1.
        return c

    def test_constant_translation_and_declared_midpoint_bounds(self):
        c=self.curve();b=np.tile([.04,.12,.02,.05],(201,1));points,margins=reference(c,b)
        self.assertEqual(points.shape,(401,24));self.assertEqual(margins.shape,(200,5))
        self.assertTrue(np.array_equal(points[:201,20:],b))
        self.assertAlmostEqual(points[-1,0],.9975)
        self.assertAlmostEqual(points[201,20],.04+.5*5*.0025**2+2e-12)
        self.assertAlmostEqual(points[201,21],.12+5*.0025+2e-12)
        self.assertTrue((margins>=0).all())

    def test_noncommuting_rotation_cannot_be_rebased(self):
        c=self.curve();c[:,14:17]=[.5,.4,0.];c[:,17:20]=[.3,-.2,.1]
        actual=flow_many(c,np.array([7]),.0025)[0]
        w=c[0,14:17];alpha=c[0,17:20];d=.0375
        expected=Rotation.from_rotvec(w*d+.5*alpha*d*d)
        wrong=Rotation.from_rotvec((w+alpha*.035)*.0025+.5*alpha*.0025**2)*Rotation.from_rotvec(w*.035+.5*alpha*.035**2)
        r=Rotation.from_quat(actual[[11,12,13,10]])
        self.assertLess((r.inv()*expected).magnitude(),1e-14)
        self.assertGreater((r.inv()*wrong).magnitude(),1e-10)

    def test_bad_count_truncation_and_nonfinite_are_rejected(self):
        for raw in [b'',struct.pack('<II',1,1),struct.pack('<II',0,1),struct.pack('<II',0,1)+struct.pack('<d',float('nan'))]:
            with self.assertRaises(ValueError):read_record(io.BytesIO(raw),0,1,{1})

    def test_last_cell_corruption_is_detected(self):
        expected=np.zeros((401,24));changed=expected.copy();changed[-1,-1]=.0001
        with self.assertRaises(ValueError):compare(changed,expected)
        with self.assertRaises(ValueError):compare(np.full((401,24),np.nan),expected)


if __name__=='__main__':unittest.main()

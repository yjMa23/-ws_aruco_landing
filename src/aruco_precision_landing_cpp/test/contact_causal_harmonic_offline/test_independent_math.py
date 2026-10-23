import copy,unittest
import numpy as np
from scipy.spatial.transform import Rotation
import independent_math as math
from verify_development import compare,TOLERANCE


def fixture():
    t=np.arange(201)*.05;values=np.array([.3+.02*t,-.1+.01*t,.08*np.sin(.7*t),.4+.05*np.sin(.7*t+.2),.03*np.cos(.7*t),.02*np.sin(.7*t-.3)]).T
    return math.fit((t+1000.).tolist(),values.tolist(),1010.)


class IndependentMathTest(unittest.TestCase):
    def test_svd_noiseless_curve_and_positive_joint_shape(self):
        model=fixture();points=math.predict(model,[0.,.25,1.],np.zeros(3),np.zeros(3))
        for tau,p in zip([0.,.25,1.],points):
            t=10+tau;expected=[.3+.02*t,-.1+.01*t,.08*np.sin(.7*t)]
            self.assertLess(np.linalg.norm(p['p']-expected),1e-7);self.assertGreater(np.linalg.eigvalsh(p['shape'])[0],0)
    def test_matrix_angular_acceleration_derivative(self):
        angle=np.array([.7,.12,-.2]);rates=np.array([.13,-.08,.04]);h=1e-5
        grad=np.stack([np.imag(math.angular_velocity(angle.astype(complex)+np.eye(3)[j]*1e-20j,rates))/1e-20 for j in range(3)],axis=1)
        finite=(math.angular_velocity(angle+h*rates,rates)-math.angular_velocity(angle-h*rates,rates))/(2*h)
        self.assertLess(np.linalg.norm(finite-grad@rates),1e-8)
    def test_corrupted_joint_shape_is_rejected(self):
        model=fixture();point=math.predict(model,[.25],np.zeros(3),np.zeros(3))[0]
        raw=dict(episode='unit',tick='1',**{'uav_p'+a:'0'for a in 'xyz'},**{'uav_v'+a:'0'for a in 'xyz'})
        numeric=np.r_[point['p'],point['v'],point['a'],point['q'],point['w'],point['alpha'],point['chart'],point['shape'][np.triu_indices(12)]]
        recorded=np.r_[1010.,.25,point['domain'],numeric][None,:];compare(model,raw,recorded,TOLERANCE)
        bad=recorded.copy();bad[0,3+31]=-1.
        with self.assertRaises(AssertionError):compare(model,raw,bad,TOLERANCE)
    def test_yaw_unwrap_and_long_alias_recapture(self):
        history=([],[],0)
        for time,yaw in [(1000.,3.13),(1000.05,3.16),(1002.,3.18)]:
            q=np.roll(Rotation.from_matrix(math.angular_matrices([yaw,.1,-.1])[0]).as_quat(),1)
            raw=dict(available='1',time_s=str(time),**dict(zip(['qw','qx','qy','qz'],map(str,q))),**{'rel_p'+a:'0'for a in 'xyz'},**{'uav_p'+a:'0'for a in 'xyz'})
            history,status=math.ingest(history,raw)
            if time==1000.05:self.assertGreater(history[1][-1][3],np.pi)
        self.assertEqual(status,1);self.assertEqual(history[2],1);self.assertEqual(len(history[0]),1)


if __name__=='__main__':unittest.main()

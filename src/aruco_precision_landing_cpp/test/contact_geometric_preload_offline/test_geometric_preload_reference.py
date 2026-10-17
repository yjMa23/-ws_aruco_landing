"""不调用CPP的测量几何/锁存参考；该布尔只是控制切换，不是触地评价。"""
import unittest
import numpy as np

from pathlib import Path
import importlib.util
path=Path(__file__).resolve().parents[1]/'contact_actual_contact_offline/test_actual_contact_reference.py'
spec=importlib.util.spec_from_file_location('actual_independent',path);reader=importlib.util.module_from_spec(spec);spec.loader.exec_module(reader)
near_contact=reader.measured_geometry_near_contact

class GeometricPreloadReference(unittest.TestCase):
    def test_strict_band_direction_and_each_foot(self):
        p=np.zeros((4,3));v=np.zeros((4,3));self.assertTrue(near_contact(p,v,1.,1.));p[:,2]=.002;self.assertTrue(near_contact(p,v,1.,1.))
        for gap in [-1e-20,np.nextafter(.002,np.inf)]:
            q=p.copy();q[3,2]=gap;self.assertFalse(near_contact(q,v,1.,1.))
        speed=v.copy();speed[1,2]=1e-20;self.assertFalse(near_contact(p,speed,1.,1.))
        q=p.copy();q[2,0]=np.nextafter(1.,np.inf);self.assertFalse(near_contact(q,v,1.,1.))
    def test_unknown_never_becomes_trigger(self):
        p=np.zeros((4,3));v=np.zeros((4,3))
        for value in [np.nan,np.inf,-np.inf]:
            q=p.copy();q[2,0]=value;self.assertIsNone(near_contact(q,v,1.,1.))
            q=v.copy();q[3,1]=value;self.assertIsNone(near_contact(p,q,1.,1.))
        self.assertIsNone(near_contact(p[:3],v,1.,1.))

if __name__=='__main__':unittest.main()

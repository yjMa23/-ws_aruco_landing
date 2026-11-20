"""Portable SO3 cases; mp80 geometry is independent of interval implementation."""
import copy
import ctypes
from itertools import product
import math
import struct
import unittest
import mpmath as mp
try:
    from physical_orientation_reference import refine_orientation
except ModuleNotFoundError:
    refine_orientation=None

# Actual new C++ helper world C2, saved_world_output.json.gz SHA c11c0d5b...6d3fc.
SAVED_MEAN=[[5.9149812929509826e-05,1.7693643306355283e-05,5.68295410730002e-14],
 [-2.4165118640720115e-05,-4.6188426982094605e-06,-1.1370765440332775e-13],
 [-0.0004072052230865708,0.0015043907262501932,0.0002630850579947719],
 [-0.0010281667518939263,0.00046818243892637543,-5.336876773842647e-15],
 [-0.000792748275050666,-9.227809640055648e-05,-8.139717689945774e-05],
 [9.985461547858381e-05,4.264360682992179e-05,5.411591759808994e-06]]


def mul(a,b):
    w,x,y,z=a;p,q,r,s=b
    return [w*p-x*q-y*r-z*s,w*q+x*p+y*s-z*r,w*r-x*s+y*p+z*q,w*s+x*r-y*q+z*p]


def quaternion(means,t,errors=(0,0,0)):
    with mp.workdps(80):
        y,r,p=[mp.mpf(m[0])+mp.mpf(t)*m[1]+mp.mpf(t)**2*m[2]/2+mp.mpf(e) for m,e in zip(means[3:],errors)]
        return mul(mul(mul([0,1,0,0],[mp.cos(y/2),0,0,mp.sin(y/2)]),[mp.cos(r/2),mp.sin(r/2),0,0]),[mp.cos(p/2),0,mp.sin(p/2),0])


def inputs(means=None,error=.01):
    means=copy.deepcopy(means if means is not None else [[0.,0.,0.] for _ in range(6)])
    cells=[dict(start=k/200.,end=(k+1)/200.,axis_error=[[[(-error if a>=3 and d==0 else 0.),(error if a>=3 and d==0 else 0.)] for d in range(3)] for a in range(6)],balls=[1.,2.,3*error+1e-8,4.],marker={'unchanged':[k]}) for k in range(200)]
    # The consumer creates these actual binary64 quaternions once. The tested
    # helper receives and certifies them; it must not regenerate or normalize.
    nodes=[dict(tau=k/200.,q_wxyz=list(map(float,quaternion(means,k/200.))),balls=[1.,2.,3.,4.]) for k in range(201)]
    return cells,means,nodes


class OrientationTest(unittest.TestCase):
    def setUp(self):self.assertIsNotNone(refine_orientation,'independent SO3 reader helper is missing')

    def test_zero_roll_analytic_bound_and_input_immutability(self):
        cells,means,nodes=inputs();old=copy.deepcopy((cells,means,nodes))
        refined,required,diagnostic=refine_orientation(cells,means,nodes)
        self.assertEqual((cells,means,nodes),old);self.assertEqual(len(required),200)
        self.assertTrue(all(.0173<r<.018 for r in required))
        self.assertEqual(len(diagnostic['nodes']),201)
        for a,b,r in zip(cells,refined,required):
            self.assertEqual(a['axis_error'],b['axis_error']);self.assertEqual(b['balls'],[1.,2.,r,4.])
        refined[0]['marker']['unchanged'][0]=-1;self.assertEqual(cells[0]['marker']['unchanged'][0],0)

    def test_saved_cpp_mean_actual_qhat_and_matrix_defects_mp80(self):
        cells,means,nodes=inputs(SAVED_MEAN,.002)
        bits=[struct.pack('>4d',*x['q_wxyz']) for x in nodes]
        refined,required,diagnostic=refine_orientation(cells,means,nodes)
        self.assertEqual(bits,[struct.pack('>4d',*x['q_wxyz']) for x in nodes])
        with mp.workdps(80):
            for index in (0,37,100,199,200):
                proof=diagnostic['nodes'][index];q=list(map(mp.mpf,nodes[index]['q_wxyz']));exact=quaternion(means,nodes[index]['tau'])
                self.assertLessEqual(mp.sqrt(sum((a-b)**2 for a,b in zip(q,exact))),mp.mpf(proof['quaternion_epsilon_upper']))
                w,x,y,z=q
                raw=mp.matrix([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                               [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                               [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])
                actual=proof['raw_eigen_matrix']
                error=mp.sqrt(sum((raw[i,j]-mp.mpf(actual[i][j]))**2 for i in range(3) for j in range(3)))
                self.assertLessEqual(error,mp.mpf(proof['matrix_arithmetic_defect_upper']))
                self.assertLessEqual(2*abs(sum(v*v for v in q)-1),mp.mpf(proof['nonunit_defect_upper']))
        self.assertTrue(all(r<.004 for r in required));self.assertEqual(len(refined),200)

    def test_whole_cell_roll_hull_gimbal_and_corner_geodesics(self):
        means=[[0.,0.,0.] for _ in range(6)];means[4]=[0.,math.pi,0.]
        cells,means,nodes=inputs(means,.015)
        refined,required,diagnostic=refine_orientation(cells,means,nodes)
        self.assertGreater(diagnostic['cells'][99]['sigma_upper'],.999)
        self.assertLess(diagnostic['cells'][0]['sigma_upper'],.04)
        with mp.workdps(80):
            for k in (0,49,99,149,199):
                for t in (cells[k]['start'],(cells[k]['start']+cells[k]['end'])/2,cells[k]['end']):
                    nominal=quaternion(means,t)
                    for errors in product((-.015,.015),repeat=3):
                        true=quaternion(means,t,errors);dot=abs(sum(a*b for a,b in zip(nominal,true)))
                        distance=2*mp.acos(min(mp.mpf(1),dot))
                        self.assertLessEqual(distance,mp.mpf(diagnostic['cells'][k]['path_radius_upper']))
        self.assertGreater(required[99],required[0])

    def test_asymmetric_error_and_nonunit_actual_q_are_not_hidden(self):
        cells,means,nodes=inputs(error=.001)
        for c in cells:c['axis_error'][4][0]=[.2,.21]
        nodes[100]['q_wxyz']=[0.,1.001,0.,0.]
        refined,required,diagnostic=refine_orientation(cells,means,nodes)
        self.assertGreater(diagnostic['cells'][99]['roll_path_outer'][1],.21)
        self.assertGreater(required[99],required[98]);self.assertGreater(required[100],required[101])
        self.assertEqual(nodes[100]['q_wxyz'],[0.,1.001,0.,0.])
        self.assertGreater(diagnostic['nodes'][100]['nonunit_defect_upper'],.004)

    def test_rejects_large_quaternion_or_chord_absorption_without_cap(self):
        for bad_q in ([0.,0.,0.,0.],[0.,-1.,0.,0.],[float('nan'),1.,0.,0.]):
            cells,means,nodes=inputs();nodes[0]['q_wxyz']=bad_q
            with self.assertRaises(ValueError):refine_orientation(cells,means,nodes)
        cells,means,nodes=inputs(error=2.)
        with self.assertRaisesRegex(ValueError,'CHORD'):refine_orientation(cells,means,nodes)

    def test_rejects_grid_shape_nonfinite_negative_and_wrong_clock(self):
        mutations=[lambda c,m,n:c.pop(),lambda c,m,n:n.pop(),lambda c,m,n:n[1].__setitem__('tau',0.),
                   lambda c,m,n:c[10].__setitem__('end',.1),lambda c,m,n:c[0]['axis_error'][3].__setitem__(0,[1.,-1.]),
                   lambda c,m,n:c[0]['balls'].__setitem__(3,-1.),lambda c,m,n:m[4].__setitem__(0,float('inf')),
                   lambda c,m,n:n[0].__setitem__('q_wxyz',[True,1.,0.,0.])]
        for mutate in mutations:
            with self.subTest(mutation=mutate):
                cells,means,nodes=inputs();mutate(cells,means,nodes)
                with self.assertRaises(ValueError):refine_orientation(cells,means,nodes)

    def test_wrong_rounding_environment_fails_before_refinement(self):
        cells,means,nodes=inputs();lib=ctypes.CDLL(None);old=lib.fegetround()
        self.assertEqual(lib.fesetround(0x400),0)
        try:
            with self.assertRaisesRegex(ValueError,'ROUNDING'):refine_orientation(cells,means,nodes)
        finally:self.assertEqual(lib.fesetround(old),0)


if __name__=='__main__':unittest.main(verbosity=2)

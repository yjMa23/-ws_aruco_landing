"""独立微分恒等式与四足行消元的数学正反例，不运行完整任务。"""
import itertools
import unittest
from observed_normal_slew_reference import scalar,projection,mean_state,mp,check_schedule,preload_at


class ObservedNormalReferenceTest(unittest.TestCase):
    def setUp(self):
        self.physical=[1.5,9.81,.025,.03,.045,0,0,0,.02,-.01,.03,0,0,.227,
                       0,0,0,-.125,-.132,.227,.125,-.132,.227,-.125,.132,.227,.125,.132,.227,1.2,1.2,.15,.0001]
        self.state=[.01,-.02,-.15,.02,-.01,.004,1,0,0,0]
        self.mean=[[.03,.02,.001],[-.01,-.02,-.001],[.001,.07,-.03],
                   [.10,.08,-.01],[.02,.04,.003],[-.03,.06,-.004]]
        self.holds=[.03,.05,.05]

    def test_complete_moving_normal_derivative_is_the_derivative_of_gap(self):
        t=scalar(.11)
        for foot in range(4):
            p=projection(self.state,self.physical,self.mean,1000.,1000.,self.holds,t,foot)
            derivative=mp.diff(lambda s:projection(self.state,self.physical,self.mean,1000.,1000.,self.holds,s,foot)[0],t)
            self.assertLess(abs(derivative-p[1]),scalar('1e-70'))
            for j in range(3):
                derivative=mp.diff(lambda s:projection(self.state,self.physical,self.mean,1000.,1000.,self.holds,s,foot)[2][j],t)
                self.assertLess(abs(derivative-p[3][j]),scalar('1e-70'))
        static=[row[:] for row in self.mean]
        for row in static[3:]:row[1]=row[2]=0.
        moving=projection(self.state,self.physical,self.mean,1000.,1000.,self.holds,t,0)
        frozen=projection(self.state,self.physical,static,1000.,1000.,self.holds,t,0)
        self.assertGreater(abs(moving[1]-frozen[1]),scalar('1e-4'))

    def test_all_four_gap_rows_have_identical_coefficients_and_exact_minimum_elimination(self):
        feet=[projection(self.state,self.physical,self.mean,1000.,1000.,self.holds,scalar(.11),f) for f in range(4)]
        self.assertTrue(all(f[2]==feet[0][2] for f in feet))
        for control in itertools.product([0,5,15,30],repeat=3):
            term=sum(a*scalar(b) for a,b in zip(feet[0][2],control))
            original=min(f[0]+sum(a*scalar(b) for a,b in zip(f[2],control)) for f in feet)
            compressed=min(f[0] for f in feet)+term
            self.assertLess(abs(original-compressed),scalar('1e-70'))
            self.assertEqual(original>=0,compressed>=0)

    def test_original_rotation_order_preserves_fixed_positive_tilts(self):
        mean=[[0,0,0] for _ in range(6)];mean[4][0]=.02;mean[5][0]=.03
        _,(d,first,omega,alpha)=mean_state(mean,scalar(0),second=True)
        self.assertGreater(d[0][2],0);self.assertGreater(d[1][2],0);self.assertLess(d[2][2],0)
        self.assertEqual(omega,[0,0,0]);self.assertEqual(alpha,[0,0,0])
        self.assertTrue(all(value==0 for row in first for value in row))

    def test_positive_endpoints_have_a_strictly_closing_interior_root(self):
        gap=scalar('2e-7');velocity=-scalar('.0002');acceleration=scalar('.1')/scalar('1.5')
        polynomial=lambda t:gap+velocity*t+acceleration*t*t/2
        self.assertGreater(polynomial(scalar(0)),0);self.assertGreater(polynomial(scalar('.005')),0)
        root=(-velocity-mp.sqrt(velocity*velocity-2*acceleration*gap))/acceleration
        self.assertTrue(0<root<scalar('.005'));self.assertLess(abs(polynomial(root)),scalar('1e-75'))
        self.assertTrue(-scalar('.010')<=velocity+acceleration*root<0)

    def test_schedule_binds_first_hold_and_original_target_tolerance(self):
        e=dict(time=1000.,hold=.03)
        check_schedule(e,[.03,.05,.05],1000.13)
        with self.assertRaises(AssertionError):check_schedule(e,[.001]*3,1000.13)
        with self.assertRaises(AssertionError):check_schedule(e,[.03,.05,.05],1000.130000001)

    def test_preload_uses_current_moving_normal_and_original_point_one_newton(self):
        e=dict(state=self.state,physical=self.physical,time=1000.2,
               source_identity=dict(world_mean_pva=self.mean,packet=dict(origin=1000.)))
        _,(d,_)=mean_state(self.mean,scalar(e['time'])-scalar(1000.))
        expected=(scalar(1.5)*scalar(9.81)*d[2][2]+scalar(.1))/d[2][2]
        self.assertLess(abs(preload_at(e,0)-expected),scalar('1e-75'))
        self.assertNotEqual(preload_at(e,.05),preload_at(e,0))


if __name__=='__main__':unittest.main()

import math,unittest
from fractions import Fraction as F
from continuous_envelope import cell_grid,error_cell,polynomial_range,predict,weights


def evaluate(coefficients,x,order=0):
    return sum((v*F(math.factorial(k),math.factorial(k-order))*x**(k-order)for k,v in enumerate(coefficients)if k>=order),F(0))


class ContinuousEnvelopeTest(unittest.TestCase):
    def test_bernstein_internal_extremum_and_short_extrapolation(self):
        for coefficients,left,right in [([0,1,-1],F(0),F(1)),([1,-3,2,4,-1],F(-1,4),F(3,4))]:
            lo,hi=polynomial_range(coefficients,left,right)
            for i in range(101):self.assertTrue(lo<=evaluate(coefficients,left+(right-left)*F(i,100))<=hi)
        lo,hi=polynomial_range([0,1,-1],F(0),F(1));self.assertLessEqual(lo,0);self.assertGreaterEqual(hi,F(1,4))
    def test_invalid_polynomial_cell_rejected(self):
        for args in [([],0,1),([1],1,0),([float('nan')],0,1)]:
            with self.assertRaises(ValueError):polynomial_range(*args)
        anchor=[[(-F(1),F(1))]*3 for _ in range(3)]
        for interval in [(-.01,0),(.9,1.01),(.2,.1),(float('nan'),.1)]:
            with self.assertRaises(ValueError):error_cell(anchor,0,interval,{4:0,5:0,6:0})
    def test_weight_endpoint_derivative_cardinality(self):
        h=F(1,5)
        for output_order in range(3):
            for side,order,poly in weights(output_order,h):
                for endpoint in [0,1]:
                    for derivative in range(3-output_order):
                        actual=evaluate(poly,F(endpoint),derivative)/h**derivative
                        self.assertEqual(actual,F(int(endpoint==side and derivative==order-output_order)))
    def test_degree_five_and_all_three_derivative_remainders(self):
        tau=[F(.05),F(.25),F(1.)];poly=[F(0)]*5+[F(1)]
        anchor=[[(evaluate(poly,t,j),evaluate(poly,t,j))for t in tau]for j in range(3)]
        for cell in cell_grid()[:50]:
            for j in range(3):
                lo,hi=error_cell(anchor,j,cell,{4:F(30),5:F(120),6:F(0)})
                for t in [cell[0],sum(cell)/2,cell[1]]:self.assertTrue(lo<=evaluate(poly,t,j)<=hi)
    def test_known_harmonic_including_first_short_extrapolation(self):
        tau=[.05,.25,1.];omega=.7
        anchor=[[tuple(F(omega**j*math.sin(omega*t+j*math.pi/2))+sign*F(2e-10)for sign in [-1,1])for t in tau]for j in range(3)]
        for cell in cell_grid()[::9]:
            for j in range(3):
                lo,hi=error_cell(anchor,j,cell,{k:F(omega)**k for k in [4,5,6]})
                for t in [cell[0],sum(cell)/2,cell[1]]:
                    value=F(omega**j*math.sin(omega*float(t)+j*math.pi/2));self.assertTrue(lo<=value<=hi)
    def test_linear_error_and_grid_have_no_holes(self):
        grid=cell_grid();self.assertEqual(len(grid),200);self.assertEqual(grid[0][0],0);self.assertEqual(grid[-1][1],1)
        self.assertTrue(all(a[1]==b[0]for a,b in zip(grid,grid[1:])))
        anchor=[[(F(1)+2*F(t),F(1)+2*F(t))for t in [.05,.25,1.]],[(F(2),F(2))]*3,[(F(0),F(0))]*3]
        for cell in grid:
            for j in range(3):
                lo,hi=error_cell(anchor,j,cell,{4:0,5:0,6:0});expected=1+sum(cell)if j==0 else 2 if j==1 else 0
                self.assertTrue(lo<=expected<=hi)
    def test_complete_known_curve_uses_uniform_cells(self):
        from bounded_harmonic import basis
        from verify_forecast_consistency import check
        channels=[];bases=[]
        for i in range(5):
            frequency=None if i<2 else .7;coefficient=[.1,.02]if i<2 else [.1,.02,.02,-.01]
            mean=[[float(basis(1.+tau,frequency,j)@coefficient)for tau in [.05,.25,1.]]for j in range(3)]
            channel=dict(channel=i,complete=True,reference=0.,nominal=dict(frequency=frequency,coefficient=coefficient),mean=mean,
                         lower=[[v-.001 for v in row]for row in mean],upper=[[v+.001 for v in row]for row in mean])
            if i>=2:channel['refinements']=[dict(parent_index=0,kind='CONTRACTED_LEAF',amplitude=.03)]
            channels.append(channel);bases.append(dict(leaves=[0],nodes=[dict(interval=[.6,.8])]))
        result=predict(dict(origin=1.),channels,bases)
        self.assertEqual(len(result['cells']),200);self.assertEqual(len(result['forecast']),201)
        for channel in result['channels']:
            self.assertNotIn('lower',channel);self.assertNotIn('upper',channel)
        for k,point in enumerate(result['forecast']):
            check(result['channels'],point,k);self.assertEqual(point['bounds'],result['cells'][min(k,199)]['bounds'])


if __name__=='__main__':unittest.main()

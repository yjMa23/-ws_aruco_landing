"""Whole-span dominance must preserve cell maxima and the original union, including ties."""
from fractions import Fraction as F
import unittest
from coverage_math import physical
from coverage_polynomial import maximum,frontier,functions,intervals,H


class Polynomial(unittest.TestCase):
    def test_whole_span_endpoints_and_interior_stationary_point(self):
        self.assertEqual(maximum((0,H,-1)),H*H/4);self.assertEqual(maximum((0,0,1)),H*H);self.assertEqual(maximum((0,1,0),(F(0),H/2)),H/2)
        self.assertGreater(maximum((-H*H/8,H,-1)),0)

    def test_interior_crossing_cannot_be_pruned_by_endpoints_only(self):
        f=frontier([(1,(0,0,0)),(2,(-H*H/8,H,-1))]);self.assertEqual(f['kept'],[1,2])

    def test_equal_functions_keep_original_lowest_id_and_chains_cover_every_model(self):
        f=frontier([(1,(0,0,0)),(2,(0,0,0)),(3,(1,0,0)),(4,(2,0,0))]);self.assertEqual(f['kept'],[4]);self.assertEqual(f['terminal'],{1:4,2:4,3:4,4:4});self.assertEqual(f['witness'][2],1)
        self.assertEqual(frontier([(1,(1,2,3)),(2,(1,2,3))])['kept'],[1])

    def test_four_physical_functions_match_original_cellwise_exact_formulas(self):
        E0=(-F('.001'),F('.002'));EH=(-F('.002'),F('.001'));M=F('.3');polys=functions(E0,EH,M)
        for k in range(32):
            t=(F(k/200.),F((k+1)/200.));self.assertEqual(maximum(polys[0],t),physical.restricted(E0[1],EH[1],M,t));self.assertEqual(maximum(polys[1],t),physical.restricted(-E0[0],-EH[0],M,t));v=physical.secant(E0,EH,M,t);self.assertEqual(maximum(polys[2],t),v[1]);self.assertEqual(maximum(polys[3],t),-v[0])

    def test_full200_cells_exactly_equal_unpruned_original_physical_union(self):
        models=[];endpoints={};means=[[0.,0.,.001]for _ in range(6)]
        for axis in range(6):
            for j in range(4):
                id_=axis*10+j;models.append(dict(id=id_,axis=axis,spec=dict(harmonic=True,amplitude=.01),interval=[1.,2.]));endpoints[id_]=[[-.001*(j+1),.002*(j+1)],[-.002*(j+1),.001*(j+1)]]
        reduced,frontiers,work=intervals(models,endpoints,means);self.assertEqual(reduced,physical.errors(models,endpoints,means));self.assertEqual(len(reduced),200);self.assertTrue(all(set(f['terminal'])==set(f['original_ids'])for axis in frontiers for f in axis));self.assertTrue(all(w['dominance_checks']>0 for w in work))

    def test_mixed_binary64_and_fraction_coefficients_do_not_round_away_a_positive_difference(self):
        tiny=F(1,10**30);base=F(.1);f=frontier([(1,(base-tiny,0,0)),(2,(.1,0,0))]);self.assertEqual(f['kept'],[2])

    def test_unsorted_duplicate_nonfinite_and_bad_domain_are_rejected(self):
        for values in ([(2,(0,0,0)),(1,(0,0,0))],[(1,(0,0,0)),(1,(1,0,0))]):
            with self.assertRaises(ValueError):frontier(values)
        with self.assertRaises((ValueError,OverflowError)):maximum((float('nan'),0,0))
        with self.assertRaises(ValueError):maximum((0,0,0),(-1,H))

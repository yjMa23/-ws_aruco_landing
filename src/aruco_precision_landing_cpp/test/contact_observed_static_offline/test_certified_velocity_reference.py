"""Pure Fraction and original-checker reuse tests; fixtures do not confer Source qualification."""
import copy
from fractions import Fraction as F
import hashlib
import json
from pathlib import Path
import unittest
import certified_velocity_reference as ref
import verify_source as source


class CertifiedVelocityReferenceTest(unittest.TestCase):
    def axis(self):
        return dict(current_time=1009.,current_lower=[-1.,-.125,-.5],current_upper=[1.,.125,.5],physical_jerk_cap=2.,curve=dict(kind='current_state_taylor',reference=1009.,mean_pva=[0.,0.,0.]))

    def synthetic(self):
        axes=[];models=[];leaves=[]
        for j in range(6):
            axes.append(dict(current_time=1001.,current_lower=[-.01,-.001,0.],current_upper=[.01,.001,0.],physical_jerk_cap=0.,curve=dict(kind='current_state_taylor',reference=1001.,mean_pva=[0.,0.,0.])))
            models.append(dict(models=[dict(id=j,axis=j,interval=None,spec=dict(amplitude=0.,harmonic=False))]))
            leaves.append(dict(id=j,upper=[[.01,.01],[.01,.01]]))
        return dict(origin=1001.,axes=models,reference_axes=axes),leaves

    def test_exact_dyadic_whole_cell_and_unchanged_input(self):
        a=self.axis();before=copy.deepcopy(a)
        self.assertEqual(ref.velocity_error(a,1009.,[.125,.25]),(F(-.3125),F(.3125)))
        self.assertEqual(ref.intersection((F(-.25),F(.5)),(F(-.3125),F(.3125))),(F(-.25),F(.3125)))
        self.assertEqual(a,before)

    def test_invalid_clock_center_jerk_and_empty_are_rejected(self):
        for mutation in [lambda a:a.update(current_time=1008.),lambda a:a['curve'].update(reference=1008.),lambda a:a['curve'].update(mean_pva=[0.,.01,0.]),lambda a:a.update(physical_jerk_cap=-1.),lambda a:a.update(physical_jerk_cap=float('nan'))]:
            a=self.axis();mutation(a)
            with self.assertRaises(ref.Rejected):ref.velocity_error(a,1009.,[.125,.25])
        with self.assertRaises(ref.Rejected):ref.intersection((F(0),F(1)),(F(2),F(3)))

    def test_fixed_frame193_preserves_other_derivatives_and_covers_full200(self):
        p=Path(__file__).parent/'fixtures/frame193_velocity.json';raw=p.read_bytes()
        self.assertEqual(hashlib.sha256(raw).hexdigest(),'68394bd8e6a7beccde66260c0193b64fb8e3d1f6806fe8079eba80cb08121275')
        f=json.loads(raw);old=[[list(map(tuple,a)) for a in c['axis_error']] for c in f['strip_publication']['cells']]
        new=ref.intersect_errors(old,f['reference_axes'],f['origin']);self.assertEqual(len(new),200)
        for k in range(200):
            for j in range(6):
                for d in range(3):
                    if not(j<3 and d==1):self.assertEqual(new[k][j][d],tuple(map(F,old[k][j][d])))
        with self.assertRaises(ref.Rejected):ref.intersect_errors(old[:-1],f['reference_axes'],f['origin'])

    def test_legacy_default_and_new_explicit_expected_both_keep_original_checker(self):
        data,leaves=self.synthetic();math=source.position_math
        models=[m for axis in data['axes'] for m in axis['models']];endpoints={l['id']:[[-x[0],x[1]] for x in l['upper']] for l in leaves}
        old=math.physical.errors(models,endpoints,[[0.,0.,0.]]*6);legacy=math.physical.snapshot(data,old)
        legacy['ideal_inside_cells']=sum(c['ideal_cell_sufficient'] for c in legacy['cells'])
        math.check_snapshot(data,leaves,legacy)
        new=source.current_velocity_errors(data,leaves,dict(enumerate(data['reference_axes'])))
        publication=math.physical.snapshot(data,new)
        publication['ideal_inside_cells']=sum(c['ideal_cell_sufficient'] for c in publication['cells'])
        math.check_snapshot(data,leaves,publication,expected_errors=new)
        with self.assertRaises(ValueError):math.check_snapshot(data,leaves,publication)
        for mutation in [lambda p:p['cells'][0]['balls'].__setitem__(1,0.),lambda p:p['cells'][0]['axis_error'][0].__setitem__(1,[0.,0.]),lambda p:p['cells'][0].update(ideal_gap_budget_m=0.),lambda p:p['cells'].pop(),lambda p:p['cells'][0].update(start=.001)]:
            bad=copy.deepcopy(publication);mutation(bad)
            with self.assertRaises((ValueError,AssertionError)):math.check_snapshot(data,leaves,bad,expected_errors=new)

    def test_original_current_support_certificates_still_reject_lambda_pad_and_bound_pollution(self):
        import test_verify_source as legacy
        from types import SimpleNamespace
        def current():
            verifier,problem=legacy.SourceReceiptMathTest().affine_problem();verifier.current_problem(problem)
            verifier.bootstrap[0,0]=SimpleNamespace(complete=True)
            supports=[]
            for d in range(3):
                for sign in (-1,1):
                    q=[sign*.02,0.] if d==0 else [0.,sign*8.] if d==1 else [0.,0.]
                    rows=[1 if sign<0 else 0] if d==0 else [5 if sign<0 else 4] if d==1 else []
                    weights=[1.] if d==0 else [8.] if d==1 else []
                    bound=.02 if d==0 else 8. if d==1 else 0.
                    supports.append(dict(q=q,rows=rows,weights=weights,sparse_bound=bound,bound=bound,backend_attempted=False,used_backend=False,backend=None,derivative=d,sign=sign,tau=0.,pad=2e-10))
            pool=[dict(id=j,a=problem['problem']['a'][2*j:2*j+2],b=b) for j,b in enumerate(problem['problem']['b'])]
            event=dict(record='current_query_proof',axis=0,axis_generation=0,leaf=0,samples=1,initial_samples=1,interval=None,rhs_revision=0,initial_rows=2,row_caps=[0.],extra_a=[],extra_b=[],spec=problem['spec'],row_pool=pool,query_time=1000.,time=1000.,supports=supports,
                lower=[source.down(-F(x)-F(2e-10)) for x in (.02,8.,0.)],upper=[source.up(F(x)+F(2e-10)) for x in (.02,8.,0.)])
            return verifier,event
        verifier,event=current();verifier.event(event,1000.);self.assertIn((0,0,0),verifier.queries)
        for mutation in [lambda e:e['supports'][2]['weights'].__setitem__(0,-8.),lambda e:e['supports'][2].update(pad=0.),lambda e:e['supports'][2].update(bound=7.),lambda e:e.update(rhs_revision=1)]:
            verifier,event=current();mutation(event)
            with self.assertRaises((ValueError,AssertionError)):verifier.event(event,1000.)

    def test_source_expected_rejects_unbound_current_metadata_and_incomplete_members(self):
        data,leaves=self.synthetic();predictions=copy.deepcopy(dict(enumerate(data['reference_axes'])))
        data['reference_axes'][0]['physical_jerk_cap']=.1
        with self.assertRaises(source.ProofRejected):source.current_velocity_errors(data,leaves,predictions)
        data['reference_axes'][0]['physical_jerk_cap']=0.
        with self.assertRaises(source.ProofRejected):source.current_velocity_errors(data,leaves[:-1],predictions)
        bad=copy.deepcopy(data);bad['reference_axes'][0]['curve']['mean_pva'][1]=.01;predictions=dict(enumerate(bad['reference_axes']))
        with self.assertRaises(ref.Rejected):source.current_velocity_errors(bad,leaves,predictions)


if __name__=='__main__':unittest.main()

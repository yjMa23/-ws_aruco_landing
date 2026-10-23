import copy,unittest
from verify_stream import certificate,histories,check_pool,apply_rhs_event,current_rows,initialize_products,coefficient_event,product_requirements,check_product_bounds
class IndependentStream(unittest.TestCase):
    def test_support_and_phase_reject_corrupt_bounds(self):
        pool={0:((1.,),-.5),1:((-1.,),-.5)}
        certificate([1.],[0],[1.],pool,-.5)
        certificate([0.],[0,1],[1.,1.],pool,.5,True)
        with self.assertRaises(AssertionError):certificate([1.],[0],[1.],pool,-.6)
        with self.assertRaises(AssertionError):certificate([0.],[0,1],[1.,1.],pool,.6,True)
    def test_negative_and_duplicate_multiplier_ids_rejected(self):
        with self.assertRaises(AssertionError):certificate([1.],[0],[-1.],{0:((1.,),1.)},2.)
        with self.assertRaises(AssertionError):certificate([1.],[0,0],[1.,1.],{0:((1.,),1.)},2.)
    def test_only_yaw_generation_restarts_after_real_recapture(self):
        frames=[{'id':k,'episode':0,'time':float(k),'available':k!=1,'recapture':k==2,'values':[float(k)]*6,'errors':[.1]*6}for k in range(3)]
        h,g=histories(frames);self.assertEqual(len(h[(0,0,0)]['times']),2);self.assertEqual(h[(0,3,0)]['times'],[0.]);self.assertEqual(h[(0,3,1)]['times'],[2.]);self.assertEqual(g[2],(0,0,0,1,0,0))
    def test_actual_measurement_rhs_damage_rejected(self):
        spec={'first':0.,'reference':0.,'offset':1.,'scale':[.01,8.],'harmonic':False,'frequency':0.,'radius':0.,'amplitude':0.,'product_factor':0.}
        context={'spec':spec,'cap':0.,'init':1,'extra_a':[],'extra_b':[],'row_caps':[0.],'pool':{},'cache':{}}
        event={'samples':1,'initial_rows':2,'row_caps':[0.],'extra_a':[],'extra_b':[],'spec':spec,'row_pool':[{'id':0,'a':[.01,0.],'b':.01}],'episode':0,'axis':0,'leaf':0}
        h={'times':[0.],'values':[1.],'errors':[.01]};check_pool(event,copy.deepcopy(context),h,{'physical_rows':0})
        event['row_pool'][0]['b']=.009
        with self.assertRaises(AssertionError):check_pool(event,copy.deepcopy(context),h,{'physical_rows':0})
    def test_affine_null_frequency_requires_zero_amplitude(self):
        from verify_stream import physical_cap
        self.assertEqual(physical_cap([{'cap':0.,'interval':None}],6),0)
        with self.assertRaises(AssertionError):physical_cap([{'cap':1.,'interval':None}],6)
    def test_rhs_transition_requires_prior_cap_and_consecutive_integer_version(self):
        c={'versioned_rhs':True,'pending_rhs':True,'spec':{'harmonic':True},'cap':.25,'row_caps':[.5,.4],'rhs_revision':2,'pool_revision':{0:2}}
        event={'previous_revision':2,'rhs_revision':3,'new_cap':.25,'samples':2,'changed_rows':4};counts={'rhs_updates':0,'rhs_updated_rows':0}
        for key,value in [('previous_revision',1),('rhs_revision',4),('rhs_revision',3.),('samples',2.),('changed_rows',5),('new_cap',.3)]:
            bad=dict(event,**{key:value})
            with self.assertRaises(AssertionError):apply_rhs_event(bad,copy.deepcopy(c),dict(counts))
        with self.assertRaises(AssertionError):apply_rhs_event(event,dict(c,pending_rhs=False),dict(counts))
        apply_rhs_event(event,c,counts);self.assertEqual(c['row_caps'],[.25,.25]);self.assertEqual(counts['rhs_updated_rows'],4)
        with self.assertRaises(AssertionError):current_rows(c,[0])
        c['pool_revision'][0]=3;current_rows(c,[0])
    def test_current_rhs_refresh_requires_known_immutable_A_and_real_new_b(self):
        spec={'first':0.,'reference':0.,'offset':1.,'scale':[.01,8.],'harmonic':False,'frequency':0.,'radius':0.,'amplitude':0.,'product_factor':0.}
        c={'spec':spec,'cap':0.,'init':1,'extra_a':[],'extra_b':[],'row_caps':[0.],'pool':{0:((.01,0.),.02)},'cache':{},'versioned_rhs':True,'rhs_revision':1,'pool_revision':{0:0},'pending_rhs':False}
        event={'samples':1,'initial_rows':2,'row_caps':[0.],'extra_a':[],'extra_b':[],'spec':spec,'row_pool':[{'id':0,'b':.01}],'episode':0,'axis':0,'leaf':0,'rhs_revision':1};h={'times':[0.],'values':[1.],'errors':[.01]};counts={'physical_rows':0,'rhs_refresh_rows':0}
        for row in [{'id':1,'b':.01},{'id':0,'a':[.02,0.],'b':.01},{'id':0,'b':.009},{'id':0,'b':.03}]:
            bad=dict(event,row_pool=[row])
            with self.assertRaises(AssertionError):check_pool(bad,copy.deepcopy(c),h,dict(counts))
        check_pool(event,c,h,counts);current_rows(c,[0]);self.assertEqual(counts['rhs_refresh_rows'],1)
        with self.assertRaises(AssertionError):check_pool(event,c,h,counts)
    def test_cap_increase_cannot_be_used_as_rhs_contraction(self):
        c={'versioned_rhs':True,'pending_rhs':True,'spec':{'harmonic':True},'cap':.5,'row_caps':[.25],'rhs_revision':0}
        e={'previous_revision':0,'rhs_revision':1,'new_cap':.5,'samples':1,'changed_rows':2}
        with self.assertRaises(AssertionError):apply_rhs_event(e,c,{'rhs_updates':0,'rhs_updated_rows':0})
    def test_rhs_refresh_keeps_cap_independent_coefficient_error_only(self):
        from verify_stream import padding
        from fractions import Fraction as F
        spec={'reference':0.,'scale':[1.]*6,'harmonic':True,'frequency':.5,'radius':.1};cache={};q=[1.,.1,0.,0.,0.,0.]
        first=padding(spec,.1,0,q,.5,cache);keys=[k for k in cache if isinstance(k,tuple)and k[0]=='coefficient_error']
        self.assertEqual(len(keys),1);self.assertFalse(any(isinstance(k,tuple)and len(k)==2 for k in cache))
        coefficient=cache[keys[0]];second=padding(spec,.1,0,q,.25,cache)
        self.assertEqual(cache[keys[0]],coefficient);self.assertEqual(first-second,F(.25)*F(.1)**4/2)
    def test_memoized_padding_is_exactly_the_uncached_formula_across_queries(self):
        from verify_stream import padding,recurrence
        spec={'reference':0.,'scale':[1.]*6,'harmonic':True,'frequency':.5,'radius':.1};cache={}
        for t in [-.1,0.,.05,.12345,1.,30.]:
            for derivative in range(3):
                for cap in [0.,.1,.3]:
                    for q in [[1.,.1,0.,0.,0.,0.],[.9,.2,.1,.2,.3,.4]]:
                        self.assertEqual(padding(spec,t,derivative,q,cap,cache),recurrence.padding(spec,t,derivative,q,cap,{}))
    def product_context(self):
        spec={'first':0.,'reference':0.,'offset':1.,'scale':[1.]*7,'harmonic':True,'frequency':.5,'radius':1.,'amplitude':.3,'product_factor':1.}
        c={'spec':spec,'cap':.3,'init':1,'m0':14,'extra_a':[],'extra_b':[],'row_caps':[.3],'pool':{},'cache':{},'versioned_rhs':True,'rhs_revision':0,'pool_revision':{},'pending_rhs':False,'product_expected':True,'product_start':None,'initial_ranges':[[-.25,.25],[-.5,.5]]}
        a=[]
        for j in range(2):
            for sign in [1,-1]:
                q=[0.]*7;q[4+j]=float(sign);a.extend(q)
        e={'initial_samples':1,'old_initial_rows':14,'initial_rows':18,'ranges':c['initial_ranges'],'product_bounds':[.25,.5],'extra_a':a,'extra_b':[.25,.25,.5,.5]}
        counts={k:0 for k in ['product_initializations','product_support_updates','product_only_updates','cap_updates','rhs_updates','rhs_updated_rows','rhs_refresh_rows','physical_rows']}
        return c,e,counts
    def test_product_initialization_has_four_explicit_faces_and_shifted_box(self):
        c,e,counts=self.product_context();initialize_products(e,c,counts)
        self.assertEqual((c['product_start'],c['m0'],counts['product_initializations']),(14,18,1))
        with self.assertRaises(AssertionError):initialize_products(e,c,counts)
        for field,value in [('old_initial_rows',15),('initial_rows',17),('initial_samples',2),('product_bounds',[.125,.5]),('ranges',[[-.125,.25],[-.5,.5]]),('extra_a',[0.]*28),('extra_b',[.25,.5,.5,.5])]:
            c,good,counts=self.product_context()
            with self.assertRaises(AssertionError):initialize_products(dict(good,**{field:value}),c,counts)
    def test_product_bounds_use_exact_physical_scaling_and_reject_nonnumeric(self):
        from fractions import Fraction as F
        c,e,_=self.product_context();s=dict(c['spec'],radius=.25,scale=[1.,1.,.5,.5,.25,.25,.25])
        required=product_requirements(s,e['ranges']);self.assertEqual(required,[F(1,8),F(1,4)])
        check_product_bounds([.125,.25],required)
        for values in [[True,.25],[float('nan'),.25],[-.1,.25],[.125,1.1],[.125,.125],[.2,.25]]:
            with self.assertRaises(AssertionError):check_product_bounds(values,required)
        for ranges in [[[0.,2.],[0.,.5]],[[.25,-.25],[0.,.5]],[[0.,'x'],[0.,.5]]]:
            with self.assertRaises(AssertionError):product_requirements(s,ranges)
    def product_update(self,c):
        ranges=[[-.125,.125],[-.5,.5]];supports=[]
        for j in range(2):
            for sign in [-1,1]:
                q=[0.]*7;q[2+j]=float(sign);supports.append({'q':q,'bound':ranges[j][1]})
        return {'record':'product_support_event','supports':supports,'old_cap':.3,'new_cap':.3,'ranges':ranges,'new_product_bounds':[.125,.5]}
    def test_product_only_update_is_authorized_without_falsely_shrinking_amplitude(self):
        c,e,counts=self.product_context();initialize_products(e,c,counts);update=self.product_update(c)
        # 新矩形范数大于已有幅值上界；仅乘积面收紧仍然合法。
        coefficient_event(update,c,counts);self.assertEqual(c['cap'],.3);self.assertEqual(c['product_bounds'],[.25,.5]);self.assertTrue(c['pending_rhs'])
        rhs={'previous_revision':0,'rhs_revision':1,'new_cap':.3,'samples':1,'changed_rows':2,'product_bounds':[.125,.5]}
        apply_rhs_event(rhs,c,counts);self.assertEqual(c['product_bounds'],[.125,.5]);self.assertEqual(counts['product_only_updates'],1)
    def test_product_update_rejects_unproved_shrink_increase_and_missing_authorization(self):
        for change in [{'new_product_bounds':[.0625,.5]},{'new_product_bounds':[.25,.75]},{'new_product_bounds':[.25,.5]},{'new_cap':.25}]:
            c,e,counts=self.product_context();initialize_products(e,c,counts)
            with self.assertRaises(AssertionError):coefficient_event(dict(self.product_update(c),**change),c,counts)
        c,e,counts=self.product_context();initialize_products(e,c,counts);coefficient_event(self.product_update(c),c,counts)
        rhs={'previous_revision':0,'rhs_revision':1,'new_cap':.3,'samples':1,'changed_rows':2,'product_bounds':[.0625,.5]}
        with self.assertRaises(AssertionError):apply_rhs_event(rhs,c,counts)
    def test_product_rows_require_current_bounds_while_initial_declaration_is_immutable(self):
        c,e,counts=self.product_context();initialize_products(e,c,counts);coefficient_event(self.product_update(c),c,counts)
        apply_rhs_event({'previous_revision':0,'rhs_revision':1,'new_cap':.3,'samples':1,'changed_rows':2,'product_bounds':[.125,.5]},c,counts)
        event={'samples':1,'initial_rows':18,'row_caps':[.3],'extra_a':c['extra_a'],'extra_b':c['extra_b'],'spec':c['spec'],'row_pool':[{'id':14,'a':e['extra_a'][:7],'b':.125}],'rhs_revision':1,'product_bounds':[.125,.5]};h={'times':[0.],'values':[1.],'errors':[.01]}
        for change in [{'row_pool':[{'id':14,'a':e['extra_a'][:7],'b':.25}]},{'extra_b':[.125,.125,.5,.5]},{'product_bounds':[.25,.5]}]:
            with self.assertRaises(AssertionError):check_pool(dict(event,**change),copy.deepcopy(c),h,dict(counts))
        check_pool(event,c,h,counts);current_rows(c,[14])
        # 旧box行已移到18；仍用14将被当作实际乘积面并拒绝。
        old_box=dict(event,row_pool=[{'id':14,'a':[1.,0.,0.,0.,0.,0.,0.],'b':1.}])
        fresh,init,count=self.product_context();initialize_products(init,fresh,count)
        with self.assertRaises(AssertionError):check_pool(dict(old_box,rhs_revision=0,product_bounds=[.25,.5]),fresh,h,count)
    def test_product_stream_rejects_missing_initialization_before_any_consumed_row(self):
        c,e,counts=self.product_context()
        with self.assertRaises(AssertionError):check_pool({'rhs_revision':0},c,{},counts)
if __name__=='__main__':unittest.main()

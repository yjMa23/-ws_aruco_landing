"""Small synthetic full-protocol streams; no solver or actual battery execution."""
import copy
from fractions import Fraction as F
import hashlib
import json
import sys
import unittest

import verify_full as f


def basis(rows,mapping,first):
    count=rows+len(mapping)
    values=first+[k for k in range(1,count+1)if k not in first]
    return [0]+[-k for k in values],[mapping[k-rows-1]for k in first if k>rows]


def result(p,q,revision,mapping,phase=False,state=1):
    rows,bounds,n=f.core.augmented(p);m=len(p['b']);weights=[0.]*(m+2*n)
    if phase:
        weights[0]=weights[1]=.5;proof=f.v.phase_math(rows,bounds,weights,range(m),n)
        primal=[0.,p['b'][2]-.5 if m==3 else 0.,p['b'][0]]
        first=[4,5,mapping.index(2)+4]if m==3 else[4,5,2]
        cert=dict(B=list(proof['B']),C=list(map(list,proof['C'])),U=None,S_I=list(proof['S_I']),D=list(proof['D']),state=state)
    else:
        weights[0]=weights[2]=1.;proof=f.v.support_math(rows,bounds,q,weights)
        primal=[.5,.4];first=[3,5]
        cert=dict(B=list(proof['B']),C=list(map(list,proof['C'])),U=list(proof['U']),S_I=None,D=None,state=0)
    actual_basis,faces=basis(n+int(phase),mapping,first)
    return dict(valid=state!=0 if phase else True,native_called=True,revision=revision,status=0,iterations=1,budget=False,deadline=False,
        callback_error=False,reason='PHASE_UNKNOWN'if phase and not state else'CERTIFIED',library_weights=[weights[k]for k in mapping],weights=weights,
        library_to_canonical=mapping,primal=primal,basis=actual_basis,basis_rows=faces,certificate=cert,total_s=.001)


def dataset(base_state=1):
    counts=dict(bootstrap_base=1,bootstrap_refined=1,state_100=1);inputs=[];raw=[];legacy=[];hashes=[]
    a=[1.,0.,-1.,0.];b=[.5,.5];state_p=dict(columns=2,a=a+[0.,1.],b=b+[.4])
    for i,kind in enumerate(counts):
        p=dict(columns=2,a=a,b=b if base_state==1 else[0.,0.]if base_state==0 else[-.25,-.25])if i==0 else state_p
        queries=[]if i<2 else[dict(id=0,q=[1.,1.],context=dict(kind='current',derivative=0,sign=1,tau=0.)),dict(id=1,q=[0.,0.],context=dict(kind='current',derivative=2,sign=1,tau=0.))]
        case=dict(record='joint_case',id=i,key=[0,0,0,7],kind=kind,problem=p,matrix_sha256=f.old.matrix_sha256(p),frame_id=100,
            samples=93,rhs_revision=i,spec=dict(reference=1000.,first=1000.),queries=queries)
        digest=hashlib.sha256(json.dumps(case,sort_keys=True).encode()).hexdigest();hashes.append(digest);inputs.append((i+1,digest,case))
        phase=None;supports=[]
        if i<2:
            mapping=[0,1,3,4,5,6,2]if i==1 and base_state!=0 else list(range(len(p['b'])+4))
            phase=result(p,[],i,mapping,True,base_state if i==0 else 1)
        else:
            supports=[dict(result(p,[1.,1.],i,list(range(7))),query_id=0,q=[1.,1.]),
                dict(valid=True,native_called=False,revision=i,status=-1,iterations=0,budget=False,deadline=False,callback_error=False,reason='ZERO_DIRECTION',
                     library_weights=[],weights=[0.]*7,library_to_canonical=[],primal=[],basis=[],basis_rows=[],
                     certificate=dict(B=[0.,0.],C=[],U=[0.,0.],S_I=None,D=None,state=0),total_s=.00001,query_id=1,q=[0.,0.])]
        operation='REBUILD'if i==0 or i==1 and base_state==0 else'APPEND'if i==1 else'SAME_A'
        out=dict(record='joint_result',proof_schema='persistent_dual_lp_v1',id=i,case_sha256=digest,phase=phase,supports=supports,
            update=dict(operation=operation,appended_rows=1 if operation=='APPEND'else 0,total_s=.0001),math_s=.001,
            parse_and_validation_s=.0001,H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)
        for name in('matrix_sha256','key','kind','frame_id','samples','rhs_revision'):out[name]=case[name]
        raw.extend([(2*i+1,'raw',out),(2*i+2,'raw',dict(record='joint_case_timing',id=i,case_through_result_flush_s=.005,H_s=0,adoptable=False))])
        legacy.append(dict(case_id=i,kind=kind,matrix_sha256=case['matrix_sha256'],lower_bank=[]))
    identity=dict(case_count=3,support_queries=2,phase_cases=2,case_sha256=hashes)
    inputs.append((4,'summary',dict(record='battery_preparation_summary',cases=3,queries=2,phase_cases=2,kinds=counts,
        H_s=0,source_gate_pass=False,full_offline_goal_pass=False,no_LP_or_QR_executed=True)))
    raw.append((7,'summary',dict(record='joint_summary',proof_schema='persistent_dual_lp_v1',scope='--battery',cases=3,queries=2,phase_cases=2,
        accepted_supports=2,phase_nonempty=2 if base_state==1 else 1,phase_empty=int(base_state==-1),phase_unknown=int(base_state==0),native_solves=3,
        cold100_math_s=.003,frame193_math_s=0.,process_through_before_summary_s=.02,H_s=0,adoptable=False,source_gate_pass=False,full_offline_goal_pass=False)))
    return inputs,raw,identity,legacy,counts


class FullReaderTests(unittest.TestCase):
    def check(self,data=None,additional=None):
        inputs,raw,identity,legacy,counts=dataset()if data is None else data
        return f.verify(inputs,raw,identity,legacy,{}if additional is None else additional,{}, {},counts)

    def test_full_stream_strict_phases_nonzero_and_zero_all_math(self):
        report=self.check();self.assertTrue(report['pass_development_gate']);self.assertEqual(report['phase_qualified'],2)
        self.assertEqual((report['certificate_pass'],report['tightness_pass'],report['lower_pending']),(2,2,0))

    def test_phase_and_support_lazy_maps_are_independent(self):
        data=dataset();self.assertNotEqual(data[1][2][2]['phase']['library_to_canonical'],data[1][4][2]['supports'][0]['library_to_canonical'])
        data[1][4][2]['supports'][0]['library_to_canonical']=data[1][2][2]['phase']['library_to_canonical']
        self.assertFalse(self.check(data)['pass_math'])

    def test_unknown_rejects_and_next_case_rebuilds(self):
        report=self.check(dataset(0));self.assertFalse(report['pass_development_gate']);self.assertEqual(report['phase_qualified'],1)
        self.assertEqual(report['summary']['phase_unknown'],1)

    def test_strict_empty_is_classified_separately(self):
        report=self.check(dataset(-1));self.assertTrue(report['pass_math']);self.assertEqual(report['summary']['phase_empty'],1)

    def test_negative_weights_and_underbound_refused(self):
        for field in('library_weights','U'):
            data=dataset();support=data[1][4][2]['supports'][0]
            if field=='U':support['certificate']['U'][1]=0.
            else:support[field][0]=-1e-300
            self.assertFalse(self.check(data)['pass_math'])

    def test_conservative_valid_upper_is_not_tightness_success(self):
        data=dataset();support=data[1][4][2]['supports'][0];support['weights'][0]=support['weights'][2]=2.
        support['library_weights']=support['weights'][:];p=data[0][2][2]['problem'];rows,b,n=f.core.augmented(p)
        math=f.v.support_math(rows,b,[1.,1.],support['weights']);support['certificate'].update(B=list(math['B']),C=list(map(list,math['C'])),U=list(math['U']))
        report=self.check(data);self.assertEqual(report['certificate_pass'],2);self.assertEqual(report['tightness_pass'],1);self.assertFalse(report['pass_math'])

    def test_no_bank_does_not_use_producer_point_as_lower(self):
        data=dataset();support=data[1][4][2]['supports'][0];support['basis'],support['basis_rows']=basis(2,list(range(7)),[1,2])
        report=self.check(data);self.assertEqual(report['lower_pending'],1);self.assertFalse(report['pass_math'])

    def test_original_metadata_order_scope_and_summary_are_strict(self):
        variants=[]
        data=dataset();data[1][0][2]['case_sha256']='changed';variants.append(data)
        data=dataset();data[1][0][2]['rhs_revision']=88;variants.append(data)
        data=dataset();data[1][-1][2]['native_solves']=0;variants.append(data)
        data=dataset();data[1][-1][2]['adoptable']=True;variants.append(data)
        for data in variants:
            with self.assertRaises(ValueError):self.check(data)

    def test_truncation_and_extra_input_or_output_fail(self):
        for stream in(0,1):
            data=dataset();data[stream].pop()
            with self.assertRaises((ValueError,StopIteration)):self.check(data)
            data=dataset();data[stream].append(data[stream][-1])
            with self.assertRaises(ValueError):self.check(data)

    def test_450ms_gate_cannot_be_replaced_by_math_pass(self):
        data=dataset()
        for i in range(3):data[1][2*i][2]['math_s']=.2;data[1][2*i+1][2]['case_through_result_flush_s']=.3
        data[1][-1][2].update(cold100_math_s=sum([.2]*3),process_through_before_summary_s=1.)
        report=self.check(data);self.assertTrue(report['pass_math']);self.assertFalse(report['pass_cost_gate']);self.assertFalse(report['pass_development_gate'])

    def test_lifecycle_failure_invalidates_both_objects(self):
        life=f.Lifecycle();case=dataset()[0][0][2];state=life.synchronize(case,dict(operation='REBUILD',appended_rows=0))
        life.mapping(state,dict(native_called=True),True);life.after(state,dict(valid=False,native_called=True))
        state=life.synchronize(case,dict(operation='REBUILD',appended_rows=0));self.assertEqual(state['mappings'],dict(support=None,phase=None))
        with self.assertRaises(ValueError):life.synchronize(case,dict(operation='APPEND',appended_rows=0))

    def test_infeasible_frozen_bank_point_refused(self):
        data=dataset();data[3][2]['lower_bank']=[dict(method='ACTUAL_BASIS_FRACTION_VERTEX',point_exact=['1','1'],rows=[0,2])]
        with self.assertRaises(ValueError):self.check(data)

    def test_fixed_736_additional_tags_cannot_be_reselected(self):
        legacy=dict(cases=[dict(case_id=0,supports=[dict(query_id=i,pass_math=False)for i in range(736)])])
        data=dict(tags=[[0,i]for i in range(736)],complete_fixed_attempts=True,actual_attempts=736,expected_attempts=736,
            inputs_unchanged=True,inputs_sha256_before={},inputs_sha256_after={},candidate_output_read=False,retry=False,witnesses=[],
            failures=[dict(case_id=0,query_id=i)for i in range(736)])
        self.assertEqual(f.qualify_additional(data,legacy),{})
        data['tags'][-1]=[0,7350]
        with self.assertRaises(ValueError):f.qualify_additional(data,legacy)

    def test_full_reader_has_no_solver_import(self):
        self.assertNotIn('scipy',sys.modules);self.assertNotIn('ctypes',sys.modules)

    def test_actual_preparation_metadata_are_required_and_typed(self):
        for name,value in(('H_s',False),('source_gate_pass',0),('full_offline_goal_pass',True),('no_LP_or_QR_executed',1)):
            data=dataset();data[0][-1][2][name]=value
            with self.assertRaises(ValueError):self.check(data)
        data=dataset();data[0][-1][2]['unknown']=True
        with self.assertRaises(ValueError):self.check(data)
        data=dataset();del data[0][-1][2]['no_LP_or_QR_executed']
        with self.assertRaises(ValueError):self.check(data)


if __name__=='__main__':unittest.main()

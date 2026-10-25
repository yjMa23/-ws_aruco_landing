"""Independent synthetic owner, fresh200cell and tampering tests; no fixed193 replay."""
from copy import deepcopy
from fractions import Fraction as F
from pathlib import Path
import json
import os
import subprocess
import tempfile
import unittest
from verify_publication import owner_audit,check_snapshot,run,load


def owner_fixture(harmonic=False):
    axes=[];references=[];n=7 if harmonic else 2
    for axis in range(6):
        rows=[]
        for k in range(n):
            for sign in (1,-1):rows += [float(sign) if j==k else 0. for j in range(n)]
        spec=dict(first=1000.,reference=1009.65,offset=0.,amplitude=.01 if harmonic else 0.,frequency=1. if harmonic else 0.,radius=1e-6 if harmonic else 0.,product_factor=1.,harmonic=harmonic,scale=[1.]*n)
        model=dict(id=axis,axis=axis,revision=9,observed=1009.65,samples=171,key=[0,axis,0,9],interval=[1.,1.] if harmonic else [0.,0.],problem=dict(columns=n,a=rows,b=[1./1024.]*(2*n)),spec=spec)
        axes.append(dict(axis=axis,observed=1009.65,models=[model]));references.append(dict(current_time=1009.65,curve=dict(kind='current_state_taylor',reference=1009.65,mean_pva=[0.,0.,0.])))
    source=dict(origin=1009.65,axes=axes,reference_axes=references);assignment=dict(axis=0,owner=0,count=1,model_ids=[0],original_leaf_ids=[9])
    return dict(synthetic=True,mode='owner',source=source,assignment=assignment)


def envelope_fixture(radius=.001):
    leaves=[dict(id=axis,axis=axis,revision=9,upper=[[[radius,radius] for _ in range(3)] for _ in range(2)],curvature=[0.,0.,0.],jerk=0.) for axis in range(6)]
    mean=[[0.,0.,0.] for _ in range(6)]
    return dict(synthetic=True,mode='envelope',origin=1009.65,mean=mean,leaves=leaves)


def snapshot_data(fixture):
    return dict(origin=fixture['origin'],reference_axes=[dict(curve=dict(kind='current_state_taylor',reference=fixture['origin'],mean_pva=m)) for m in fixture['mean']])


class Publication(unittest.TestCase):
    def execute(self,fixture):
        binary=Path(os.environ['DEMAND_PUBLICATION_BUILD'])/'demand_synthetic_probe'
        with tempfile.TemporaryDirectory() as folder:
            source=Path(folder)/'fixture.json';source.write_text(json.dumps(fixture,allow_nan=False));p=subprocess.run([str(binary),str(source)],capture_output=True,timeout=3)
            self.assertEqual(p.returncode,0,p.stderr.decode());raw=Path(folder)/'raw.cpj';raw.write_bytes(p.stdout)
            if fixture['mode']=='owner':return load(raw)[0]
            return json.loads(p.stdout)

    def test_fixed_binary_argument_failure_has_retained_cpj_without_source_qualification(self):
        binary=Path(os.environ['DEMAND_PUBLICATION_BUILD'])/'demand_transaction_probe';p=subprocess.run([str(binary)],capture_output=True,timeout=3);self.assertEqual(p.returncode,1)
        with tempfile.TemporaryDirectory() as folder:
            path=Path(folder)/'raw.cpj';path.write_bytes(p.stdout);records,failure=load(path)
        self.assertIsNone(failure);self.assertEqual(records[-1]['record'],'failure');self.assertFalse(records[-1]['source_gate_pass'])

    def test_fresh_complete_200cell_and_original_geometry(self):
        fixture=envelope_fixture();snapshot=self.execute(fixture);longest,_=check_snapshot(snapshot_data(fixture),fixture['leaves'],snapshot);self.assertGreaterEqual(longest,F('.16'))

    def test_original_current_and_future_owners_are_independently_certified(self):
        for harmonic in (False,True):
            fixture=owner_fixture(harmonic);records=self.execute(fixture);report=owner_audit(fixture['source'],fixture['assignment'],records);self.assertTrue(report['complete']);self.assertEqual(report['groups'],12 if harmonic else 8);self.assertEqual(report['coefficients'],4 if harmonic else 0)

    def test_analytic_zero_cannot_claim_lower_or_recovery(self):
        fixture=owner_fixture();records=self.execute(fixture);p=next(r for r in records if r['record']=='group' and r['analytic_zero']);p['lower']=0.
        with self.assertRaises(ValueError):owner_audit(fixture['source'],fixture['assignment'],records)

    def test_coefficients_cannot_be_scaled_dropped_or_claim_native_tight(self):
        fixture=owner_fixture(True);original=self.execute(fixture)
        for kind in ('scale','drop','tight','native'):
            records=deepcopy(original);index=next(i for i,r in enumerate(records) if r['record']=='coefficient_proposal');r=records[index]
            if kind=='scale':r['q'][r['coordinate']]*=2.
            if kind=='drop':records.pop(index)
            if kind=='tight':r['tight']=True
            if kind=='native':r['native_calls']=1
            with self.assertRaises(ValueError,msg=kind):owner_audit(fixture['source'],fixture['assignment'],records)

    def test_partial_failure_retains_verified_group_prefix_and_missing_clock(self):
        fixture=owner_fixture();original=self.execute(fixture);index=next(i for i,r in enumerate(original) if r['record']=='group');partial=original[:index+1];native=sum(r['raw']['backend_attempted'] if r['record']=='upper' else r['phase_called'] if r['record']=='lower' else 0 for r in partial);phases=sum(r['phase_called'] for r in partial if r['record']=='lower');partial+=[dict(record='owner_failure',reason='synthetic interruption',native_calls=native,phases=phases)];report=owner_audit(fixture['source'],fixture['assignment'],partial);self.assertFalse(report['complete']);self.assertEqual(report['verified_groups'],1)

    def test_valid_but_non_tight_group_is_a_failed_candidate_not_a_reader_crash(self):
        fixture=owner_fixture();records=self.execute(fixture);index=next(i for i,r in enumerate(records) if r['record']=='group');records=records[:index+1];r=records[-1];r['proofs'][0]['upper']+=1e-5;r['upper']=r['proofs'][0]['upper'];r['tight']=False
        native=sum(x['raw']['backend_attempted'] if x['record']=='upper' else x['phase_called'] if x['record']=='lower' else 0 for x in records);phases=sum(x['phase_called'] for x in records if x['record']=='lower');records.append(dict(record='owner_failure',reason='ENDPOINT_NOT_TIGHT',native_calls=native,phases=phases));report=owner_audit(fixture['source'],fixture['assignment'],records)
        self.assertFalse(report['complete']);self.assertTrue(report['failed_groups'][0]['all_certificates_valid']);self.assertFalse(report['failed_groups'][0]['tight']);self.assertEqual(report['executed_native_calls'],native)

    def test_old_bounds_cannot_replace_fresh200cells(self):
        fixture=envelope_fixture();snapshot=self.execute(fixture);snapshot['cells'][40]['axis_error'][0][0]=[-999.,999.]
        with self.assertRaises(ValueError):check_snapshot(snapshot_data(fixture),fixture['leaves'],snapshot)

    def test_cell_missing_geometry_ball_and_acceptance_tamper_fail(self):
        fixture=envelope_fixture();original=self.execute(fixture)
        for kind in ('missing','geometry','ball','flag'):
            snapshot=deepcopy(original)
            if kind=='missing':snapshot['cells'].pop()
            if kind=='geometry':snapshot['cells'][0]['ideal_gap_budget_m']=0.
            if kind=='ball':snapshot['cells'][0]['balls'][0]=0.
            if kind=='flag':snapshot['cells'][0]['ideal_cell_sufficient']=False
            with self.assertRaises(ValueError,msg=kind):check_snapshot(snapshot_data(fixture),fixture['leaves'],snapshot)

    def test_exact_continuous_cell_edges_determine_160ms_gate(self):
        cells=[dict(start=k/200,end=(k+1)/200,ideal_cell_sufficient=k<32) for k in range(200)];length,runs=run(cells);self.assertGreaterEqual(length,F('.16'));self.assertLess(length-F('.16'),F('1e-16'));self.assertEqual(len(runs),1)

    def test_missing_original_owner_identity_fails(self):
        fixture=owner_fixture();records=self.execute(fixture);fixture['assignment']['original_leaf_ids']=[10]
        with self.assertRaises(ValueError):owner_audit(fixture['source'],fixture['assignment'],records)


if __name__=='__main__':unittest.main()

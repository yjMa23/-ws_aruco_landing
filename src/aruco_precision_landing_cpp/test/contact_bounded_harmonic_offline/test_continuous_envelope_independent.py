import copy,json,os,tempfile,unittest
from fractions import Fraction as F
from pathlib import Path
from bounded_harmonic import basis
from continuous_envelope import predict
from run_continuous_envelope import check_parent_gate
from verify_continuous_envelope import verify_payload


def fixture():
    parents=[];bases=[]
    for i in range(5):
        w=None if i<2 else .7;coefficient=[.1,.02]if i<2 else [.1,.02,.02,-.01]
        mean=[[float(basis(1.+t,w,j)@coefficient)for t in [.05,.25,1.]]for j in range(3)]
        channel=dict(channel=i,complete=True,reference=0.,nominal=dict(frequency=w,coefficient=coefficient),mean=mean,
                     lower=[[v-.001 for v in row]for row in mean],upper=[[v+.001 for v in row]for row in mean])
        if i>=2:channel['refinements']=[dict(parent_index=0,kind='CONTRACTED_LEAF',amplitude=.03)]
        parents.append(channel);bases.append(dict(leaves=[0],nodes=[dict(interval=[.6,.8])]))
    job=dict(origin=1.);return job,parents,bases,predict(job,parents,bases)


class IndependentContinuousTest(unittest.TestCase):
    def test_independent_system_and_collocation_proof(self):
        job,parents,bases,result=fixture();self.assertLess(verify_payload(job,parents,bases,result),2e-10)
    def test_missing_cell_or_time_hole_rejected(self):
        job,parents,bases,result=fixture();bad=copy.deepcopy(result);bad['cells'].pop()
        with self.assertRaises(AssertionError):verify_payload(job,parents,bases,bad)
        bad=copy.deepcopy(result);bad['cells'][1]['start']+=.00001
        with self.assertRaises(AssertionError):verify_payload(job,parents,bases,bad)
    def test_forged_derivative_cap_or_cell_support_rejected(self):
        job,parents,bases,result=fixture();bad=copy.deepcopy(result);bad['error_derivative_caps'][2]['6']='0'
        with self.assertRaises(AssertionError):verify_payload(job,parents,bases,bad)
        bad=copy.deepcopy(result);value=F(bad['cells'][0]['axis_error'][2][0][1]);bad['cells'][0]['axis_error'][2][0][1]=str(value-F(1,1000000))
        with self.assertRaises(AssertionError):verify_payload(job,parents,bases,bad)
    def test_missing_parent_receipt_blocks_data_entry(self):
        with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR'))as directory:
            with self.assertRaises(FileNotFoundError):check_parent_gate(Path(directory),{})
    def test_partial_parent_report_blocks_data_entry(self):
        import hashlib
        with tempfile.TemporaryDirectory(dir=os.environ.get('TMPDIR'))as directory:
            run=Path(directory);report=run/'parent.json';report.write_text(json.dumps(dict(pass_=True,complete_20=False,cases=[])))
            (run/'verified_parent_receipt.json').write_text(json.dumps(dict(pass_=True,report=dict(path=str(report),sha256=hashlib.sha256(report.read_bytes()).hexdigest()))))
            with self.assertRaises(AssertionError):check_parent_gate(run,dict(expected_parent_proof=str(report),expected_parent_exit=str(run/'exit.json')))


if __name__=='__main__':unittest.main()

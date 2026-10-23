"""Check actual consumed fixture fields against all qualified parent payloads."""
import argparse
from pathlib import Path
from fractions import Fraction as F
from continuous_io import load,save,sha
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1];parent=root/'build/contact_joint_continuous_20261019';receipt=load(r/'verified_input_receipt.json');assert receipt['pass_']and load(parent/'independent_report.json')['pass_'];assert sha(parent/'independent_report.json')==receipt['parent_independent_receipt_sha256']
    for name,h in receipt['parent_field_hashes'].items():assert sha(root/name)==h,name
    rows=load(r/'inputs/fixtures.json');entries=load(parent/'development_index.json')['cases'];assert len(rows)==len(entries)==20
    for index,(row,entry)in enumerate(zip(rows,entries)):
        result_path=parent/'cases'/entry['file'];input_path=parent/'inputs'/entry['file'];assert sha(result_path)==row['parent_result_sha256']==entry['sha256'];assert sha(input_path)==row['parent_input_sha256']==entry['input_sha256'];actual=load(result_path);source=load(input_path);assert row['id']==index and row['case']==entry['case']and row['origin']==entry['origin'];assert row['exact']['anchor']==actual['anchor_error'];assert row['exact']['cap']==[[actual['derivative_caps'][axis][str(k)]for k in [4,5,6]]for axis in range(6)]
        for i,rate in zip([4,5],row['exact']['rate']):
            c=source['axes'][i]['curve'];assert F(rate)==abs(F(c['coefficients'][1]))+F(actual['nominal_amplitudes'][i])*abs(F(c['frequency']))
    save(r/'independent_transfer_receipt.json',{'pass_':True,'cases':20,'parent_payloads_independently_rehashed':40,'fields_exact_match':True,'GT_read':False})
    print('INDEPENDENT_TRANSFER_20_PARENT40_PASS')
if __name__=='__main__':main()

"""Transfer qualified parent anchor/cap fields exactly, retaining all rational inputs."""
import argparse,json,os
from pathlib import Path
from fractions import Fraction as F
from continuous_io import load,save,sha,directed,tokens
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1]
    for name,h in load(r/'protocol_before_code.json')['source_sha256'].items():assert sha(root/name)==h,name
    parent=root/'build/contact_joint_continuous_20261019';assert load(parent/'independent_report.json')['pass_'];entries=load(parent/'development_index.json')['cases'];assert len(entries)==20
    fixtures=[];hashes={}
    for index,entry in enumerate(entries):
        result_path=parent/'cases'/entry['file'];assert sha(result_path)==entry['sha256'];source_path=parent/'inputs'/entry['file'];assert sha(source_path)==entry['input_sha256'];result=load(result_path);source=load(source_path)
        curves=[x['curve']for x in source['axes']];amplitudes=list(map(F,result['nominal_amplitudes']));rates=[abs(F(c['coefficients'][1]))+a*abs(F(c['frequency']))for c,a in zip(curves,amplitudes)];exact={'anchor':result['anchor_error'],'cap':[[result['derivative_caps'][axis][str(k)]for k in [4,5,6]]for axis in range(6)],'rate':list(map(str,rates[4:]))}
        fixtures.append({'id':index,'case':entry['case'],'origin':entry['origin'],'exact':exact,'anchor':[[[[directed(pair[0],-1),directed(pair[1],1)]for pair in order]for order in axis]for axis in exact['anchor']],'cap':[[directed(v,1)for v in axis]for axis in exact['cap']],'rate':[directed(v,1)for v in exact['rate']],'parent_result_sha256':sha(result_path),'parent_input_sha256':sha(source_path)})
        hashes[str(result_path.relative_to(root))]=sha(result_path);hashes[str(source_path.relative_to(root))]=sha(source_path)
    output=r/'inputs';output.mkdir();save(output/'fixtures.json',fixtures)
    with(output/'fixtures.txt').open('x')as f:
        for row in fixtures:f.write(' '.join(map(str,tokens(row)))+'\n')
        f.flush();os.fsync(f.fileno())
    save(r/'verified_input_receipt.json',{'pass_':True,'GT_read':False,'cases':20,'parent_independent_receipt_sha256':sha(parent/'independent_report.json'),'parent_field_hashes':hashes,'fixtures_sha256':sha(output/'fixtures.json'),'text_sha256':sha(output/'fixtures.txt'),'conditional_source_inputs_only':True})
    print('QUALIFIED_INPUT_TRANSFER_20',flush=True)
if __name__=='__main__':main()

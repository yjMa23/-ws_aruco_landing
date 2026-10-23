"""Independent direct comparison of every consumed field/leaf to sealed full sources."""
import argparse,hashlib,json,lzma,os
from pathlib import Path
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);r=parser.parse_args().run.resolve();root=r.parents[1];p=root/'build/contact_local_coefficient_20261019';b=root/'build/contact_retained_halfspace_20261019';source=load(p/'development_index.json')['cases'];old=load(b/'development_index.json')['cases'];inputs=load(r/'inputs/index.json')['cases'];assert len(source)==len(old)==len(inputs)==20;leaves=0;pins={}
    assert load(p/'independent_report.json')['pass_'];assert sha(p/'original_reference.tar.xz')==load(r/'inputs/index.json')['full_parent_literal_sha256']
    for entry,first,second in zip(inputs,source,old):
        path=r/'inputs'/entry['file'];assert sha(path)==entry['sha256'];snapshot=load(path);assert all(snapshot[key]==first[key]==second[key]for key in ['case','episode','tick']);assert snapshot['qualified_compact_input']and snapshot['source_case_input_sha256']==first['input_sha256'];job=load(p/'cases'/entry['case']/'input.json');assert snapshot['origin']==job['origin'];assert snapshot['job']=={k:job[k]for k in ['origin','first_time','first_body','first_velocity','generation','last_visible']};assert len(snapshot['axes'])==6
        for axis,compact in enumerate(snapshot['axes']):
            filename='axis'+str(axis)+'.json.xz';parent=p/'cases'/entry['case']/filename;base=b/'cases'/entry['case']/filename;assert sha(parent)==compact['source_axis_sha256']==first['axis_sha256'][filename]and sha(base)==compact['base_axis_sha256']==second['axis_result_sha256'][filename];a=load(parent);z=load(base)
            for key in ['curve','lower','upper','mean']:assert compact[key]==a[key]
            expected=[{'parent_leaf':a['nodes'][i]['parent_leaf'],'interval':z['nodes'][a['nodes'][i]['parent_leaf']]['interval'],'cap':a['nodes'][i]['cap']}for i in a['kept']];assert compact['retained']==expected;assert all(a['nodes'][i]['kind']=='RETAINED'for i in a['kept']);leaves+=len(expected)
        pins[str(path.relative_to(r))]=sha(path)
    assert leaves==35523;pins['inputs/index.json']=sha(r/'inputs/index.json');receipt={'pass_':True,'GT_read':False,'cases':20,'axes':120,'all35523_retained_caps_and_closed_intervals_compared':True,'all_curves_and_value_d1_d2_supports_compared':True,'parent_full_math_report_sha256':sha(p/'independent_report.json'),'full_parent_literal_sha256':load(r/'inputs/index.json')['full_parent_literal_sha256'],'sha256':pins,'not_reproof_of_parent820694_certificates':True}
    with(r/'verified_input_receipt.json').open('x')as f:json.dump(receipt,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())


if __name__=='__main__':main()

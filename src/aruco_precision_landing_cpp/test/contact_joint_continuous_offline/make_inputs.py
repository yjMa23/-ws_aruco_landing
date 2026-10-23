"""Extract only consumed fields; full certificates remain in the qualified parent."""
import argparse,hashlib,json,lzma,os
from pathlib import Path


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def save(p,value,compressed=False):
    with(lzma.open(p,'xt',preset=1)if compressed else p.open('x'))as f:json.dump(value,f,separators=(',',':'),allow_nan=False);f.write('\n')
    with p.open('rb')as f:os.fsync(f.fileno())
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);r=parser.parse_args().run.resolve();root=r.parents[1]
    for name,digest in load(r/'snapshot_protocol_before_execution.json')['sha256'].items():assert sha(root/name)==digest,name
    parent=root/'build/contact_local_coefficient_20261019';base=root/'build/contact_retained_halfspace_20261019';assert load(parent/'independent_report.json')['pass_']and load(parent/'finite_development_decision.json')['finite_development_diagnostic_gate_pass'];current=load(parent/'development_index.json')['cases'];previous=load(base/'development_index.json')['cases'];assert len(current)==len(previous)==20;output=r/'inputs';output.mkdir();entries=[]
    for entry,old in zip(current,previous):
        assert entry['case']==old['case'];case=entry['case'];directory=parent/'cases'/case;job=load(directory/'input.json');assert sha(directory/'input.json')==entry['input_sha256'];snapshot={'qualified_compact_input':True,'case':case,'episode':entry['episode'],'tick':entry['tick'],'origin':job['origin'],'job':{k:job[k]for k in ['origin','first_time','first_body','first_velocity','generation','last_visible']},'source_case_input_sha256':entry['input_sha256'],'axes':[]}
        for axis in range(6):
            filename='axis'+str(axis)+'.json.xz';path=directory/filename;old_path=base/'cases'/case/filename;assert sha(path)==entry['axis_sha256'][filename]and sha(old_path)==old['axis_result_sha256'][filename];source=load(path);tree=load(old_path);assert source['complete']and tree['complete'];assert [node['parent_leaf']for node in source['nodes']]==tree['leaves'];retained=[]
            for index in source['kept']:
                node=source['nodes'][index];assert node['kind']=='RETAINED';retained.append({'parent_leaf':node['parent_leaf'],'interval':tree['nodes'][node['parent_leaf']]['interval'],'cap':node['cap']})
            snapshot['axes'].append({'curve':source['curve'],'lower':source['lower'],'upper':source['upper'],'mean':source['mean'],'retained':retained,'source_axis_sha256':entry['axis_sha256'][filename],'base_axis_sha256':old['axis_result_sha256'][filename]})
        target=output/(case+'.json.xz');save(target,snapshot,True);entries.append({'case':case,'episode':entry['episode'],'tick':entry['tick'],'file':target.name,'sha256':sha(target)});print(json.dumps({'case':case,'axes':6,'retained':sum(len(x['retained'])for x in snapshot['axes'])}),flush=True)
    save(output/'index.json',{'cases':entries,'GT_read':False,'full_parent_literal_archive':'build/contact_local_coefficient_20261019/original_reference.tar.xz','full_parent_literal_sha256':load(parent/'original_manifest.json')['archive_sha256'],'requires_independent_field_receipt_before_use':True})


if __name__=='__main__':main()

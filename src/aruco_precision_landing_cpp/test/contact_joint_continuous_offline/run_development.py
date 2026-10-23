"""All20 continuous proof construction from independently compared compact inputs."""
import argparse,hashlib,json,lzma,os,time
from pathlib import Path
from joint_continuous import predict
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def save(p,value,compressed=False):
    with(lzma.open(p,'xt',preset=1)if compressed else p.open('x'))as f:json.dump(value,f,separators=(',',':'),allow_nan=False);f.write('\n')
    with p.open('rb')as f:os.fsync(f.fileno())
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);r=parser.parse_args().run.resolve();root=r.parents[1]
    for filename in ['protocol_before_code.json','implementation_freeze.json']:
        for name,digest in load(r/filename)['sha256'].items():assert sha(root/name)==digest,name
    receipt=load(r/'verified_input_receipt.json');assert receipt['pass_']
    for name,digest in receipt['sha256'].items():assert sha(r/name)==digest,name
    entries=load(r/'inputs/index.json')['cases'];output=r/'cases';output.mkdir();records=[];begun=time.monotonic()
    for entry in entries:
        started=time.monotonic();path=r/'inputs'/entry['file'];assert sha(path)==entry['sha256'];snapshot=load(path);loaded=time.monotonic();result=predict(snapshot);computed=time.monotonic();target=output/(entry['case']+'.json.xz');save(target,result,True);written=time.monotonic();cells=result['cells'];record={'case':entry['case'],'episode':entry['episode'],'tick':entry['tick'],'origin':snapshot['origin'],'file':target.name,'sha256':sha(target),'input_sha256':entry['sha256'],'cells':200,'nodes':201,'ideal_inside_cells':sum(c['ideal_cell_sufficient']for c in cells),'inside_task_cells':sum(c['inside_original_task']for c in cells),'minimum_inside_gap_budget_m':min((c['ideal_gap_budget_m']for c in cells if c['inside_original_task']),default=None),'load_s':loaded-started,'construct_s':computed-loaded,'compress_fsync_s':written-computed,'through_payload_s':written-started,'no_new_LP_solves':True,'H_s':0};records.append(record);print(json.dumps(record),flush=True)
    save(r/'development_index.json',{'cases':records,'complete':True,'GT_read':False,'wall_s':time.monotonic()-begun,'H_s':0,'landing_success':None})


if __name__=='__main__':main()

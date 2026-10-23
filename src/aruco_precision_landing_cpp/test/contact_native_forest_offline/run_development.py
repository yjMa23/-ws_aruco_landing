"""Full20 native snapshots; preserve all native failures without replacing inputs."""
import argparse,hashlib,json,lzma,os,subprocess,time
from pathlib import Path
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,x):
    with p.open('x')as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1];freeze=json.loads((r/'implementation_freeze.json').read_text())
    for name,h in freeze['sha256'].items():assert sha(root/name)==h,name
    binary=r/'native/export_forest';assert sha(binary)==freeze['binary_sha256'];entries=json.loads((r/'inputs/index.json').read_text())['cases'];assert len(entries)==20;out=r/'cases';out.mkdir();records=[]
    for entry in entries:
        source=r/'inputs'/entry['file'];assert sha(source)==entry['sha256'];start=time.monotonic();child=subprocess.run([str(binary)],input=source.read_bytes(),stdout=subprocess.PIPE,stderr=subprocess.PIPE);native_s=time.monotonic()-start;before=time.monotonic();target=out/(entry['case']+'.jsonl.xz')
        with lzma.open(target,'xb',preset=1)as f:f.write(child.stdout)
        with target.open('rb')as f:os.fsync(f.fileno())
        (out/(entry['case']+'.stderr')).write_bytes(child.stderr);rows=[json.loads(x)for x in child.stdout.splitlines()];axes=[x for x in rows if x['record']=='axis'];summary=[x for x in rows if x['record']=='case'];record={'case':entry['case'],'exit_code':child.returncode,'raw_sha256':sha(target),'uncompressed_bytes':len(child.stdout),'native_child_parse_forest_json_communicate_s':native_s,'compress_fsync_parse_summary_s':time.monotonic()-before,'whole_s':time.monotonic()-start,'nodes':sum(x['nodes']for x in axes),'retained':sum(len(x['retained'])for x in axes),'axes':axes,'native_summary':summary,'source_input_sha256':sha(source)};records.append(record);print(json.dumps({k:v for k,v in record.items()if k not in ['axes','native_summary']}),flush=True)
    save(r/'development_index.json',{'cases':records,'all_native_exit0':all(x['exit_code']==0 for x in records),'GT_read':False,'H_s':0,'not_actual_window_or_control':True})
    if not all(x['exit_code']==0 for x in records):raise SystemExit(1)
if __name__=='__main__':main()

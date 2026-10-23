"""Run all original40/16080 directions without consuming original fixed seeds."""
import argparse,hashlib,json,lzma,os,subprocess,time
from pathlib import Path

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);p.add_argument('--raw-output',type=Path);args=p.parse_args();r=args.run.resolve();root=r.parents[1];freeze=json.loads((r/'implementation_freeze.json').read_text())
    for name,h in freeze['sha256'].items():assert sha(root/name)==h,name
    for name,h in json.loads((r/'verified_input_receipt.json').read_text())['sha256'].items():assert sha(r/name)==h,name
    logical=r/'native_raw.jsonl.xz';out=args.raw_output.resolve()if args.raw_output else logical
    assert not logical.exists()and not logical.is_symlink()and not out.exists();out.parent.mkdir(parents=True,exist_ok=True)
    binary=r/'native/export_query_slot';assert sha(binary)==freeze['binary_sha256'];begin=time.monotonic();data=lzma.decompress((r/'fixtures.txt.xz').read_bytes());loaded=time.monotonic();child=subprocess.run([str(binary)],input=data,stdout=subprocess.PIPE,stderr=subprocess.PIPE);computed=time.monotonic()
    with lzma.open(out,'xb',preset=1)as f:f.write(child.stdout)
    with out.open('rb')as f:os.fsync(f.fileno())
    if out!=logical:logical.symlink_to(os.path.relpath(out,r))
    (r/'native_stderr.txt').write_bytes(child.stderr);rows=child.stdout.count(b'\n');report={'exit_code':child.returncode,'records':rows,'decompress_s':loaded-begin,'child_parse_construct_queries_json_flush_communicate_s':computed-loaded,'compress_fsync_s':time.monotonic()-computed,'whole_s':time.monotonic()-begin,'raw_sha256':sha(out),'raw_logical_path':str(logical),'raw_physical_path':str(out),'six_fixed_input_seeds_not_used':True,'not_full_source_or_control_timing':True}
    with(r/'native_wrapper.json').open('x')as f:json.dump(report,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps(report),flush=True);assert child.returncode==0 and rows==16160
if __name__=='__main__':main()

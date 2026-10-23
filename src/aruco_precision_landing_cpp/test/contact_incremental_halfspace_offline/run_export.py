import argparse,json,lzma,os,subprocess,time
from pathlib import Path
from incremental_io import load,save,sha,non_time
def execute(binary,data,path):
    start=time.monotonic();p=subprocess.run([str(binary)],input=data,stdout=subprocess.PIPE,stderr=subprocess.PIPE);compute=time.monotonic()-start;before=time.monotonic()
    with lzma.open(path,'xb',preset=1)as f:f.write(p.stdout)
    with path.open('rb')as f:os.fsync(f.fileno())
    path.with_suffix('.stderr').write_bytes(p.stderr);return p,{'exit_code':p.returncode,'records':p.stdout.count(b'\n'),'child_parse_math_print_communicate_s':compute,'compression_fsync_s':time.monotonic()-before,'whole_s':time.monotonic()-start,'raw_sha256':sha(path),'uncompressed_bytes':len(p.stdout)}
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);p.add_argument('--regression',action='store_true');args=p.parse_args();r=args.run.resolve();root=r.parents[1];freeze=load(r/'implementation_freeze.json')
    for name,h in freeze['sha256'].items():assert sha(root/name)==h,name
    if args.regression:
        binary=r/'native/reoptimized_support/export_reoptimized';parent=root/'build/contact_support_hybrid_20261019';data=lzma.decompress((parent/'fixtures.txt.xz').read_bytes());raw=r/'regression16080.jsonl.xz';result,report=execute(binary,data,raw);save(r/'regression_wrapper.json',report);assert result.returncode==0
        old=[non_time(json.loads(x))for x in lzma.decompress((parent/'native_raw.jsonl.xz').read_bytes()).splitlines()];new=[non_time(json.loads(x))for x in result.stdout.splitlines()];assert len(old)==len(new)==16120;assert old==new
        save(r/'regression_non_time_same.json',{'pass_':True,'records':16120,'queries':16080,'same_all_non_time_fields':True,'old_raw_sha256':sha(parent/'native_raw.jsonl.xz'),'new_raw_sha256':sha(raw)});print('ORIGINAL_FIXED16080_NON_TIME_IDENTICAL',flush=True)
    else:
        binary=r/'native/export_incremental';assert sha(binary)==freeze['binary_sha256'];receipt=load(r/'verified_input_receipt.json');assert receipt['pass_']and sha(r/'inputs/frames.txt')==receipt['frames_text_sha256'];data=(r/'inputs/frames.txt').read_bytes();result,report=execute(binary,data,r/'native_raw.jsonl.xz');save(r/'native_wrapper.json',report);print(json.dumps(report),flush=True);assert result.returncode==0 and report['records']==8170
if __name__=='__main__':main()

"""Fixed bounded fixture: communicate in memory, then lossless compress/fsync after child exit."""
import argparse,hashlib,json,lzma,os,subprocess,time
from pathlib import Path
parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--binary',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1];binary=args.binary.resolve();protocol=json.loads((r/'benchmark_protocol_before_execution.json').read_text())
for name,h in protocol['sha256'].items():assert hashlib.sha256((root/name).read_bytes()).hexdigest()==h,name
assert protocol['sha256'][str(binary.relative_to(root))]==hashlib.sha256(binary.read_bytes()).hexdigest()
begin=time.monotonic();data=lzma.decompress((r/'fixtures.txt.xz').read_bytes());input_s=time.monotonic()-begin;start=time.monotonic();result=subprocess.run([str(binary)],input=data,stdout=subprocess.PIPE,check=False);child_s=time.monotonic()-start;start=time.monotonic();storage=r/'raw_storage';storage.mkdir(exist_ok=True);raw=storage/'native_raw.jsonl.xz'
with lzma.open(raw,'xb',preset=1)as f:f.write(result.stdout)
with raw.open('rb')as f:os.fsync(f.fileno())
(r/'native_raw.jsonl.xz').symlink_to('raw_storage/native_raw.jsonl.xz');compress_s=time.monotonic()-start;lines=result.stdout.count(b'\n');summary={'exit_code':result.returncode,'lines':lines,'input_decompress_s':input_s,'child_communicate_s':child_s,'output_compress_fsync_s':compress_s,'wrapper_s':time.monotonic()-begin,'uncompressed_output_bytes':len(result.stdout),'raw_sha256':hashlib.sha256(raw.read_bytes()).hexdigest(),'scope':'ACTUAL_FIXED_INPUT_DECOMPRESS_NATIVE_PARSE_PREPARE_QUERY_STDOUT_PIPE_OUTPUT_COMPRESS_FSYNC; EXCLUDES_IMPORTS_AND_FINAL_SUMMARY','reference_values_reused_not_recomputed':True,'physical_raw_path':str(raw.resolve())}
with(r/'native_wrapper.json').open('x')as f:json.dump(summary,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
print(json.dumps(summary),flush=True);assert result.returncode==0 and lines==16120

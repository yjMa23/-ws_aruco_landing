import argparse,hashlib,json,lzma,os,subprocess,time
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);p.add_argument('--binary',required=True,type=Path);args=p.parse_args();r=args.run.resolve();root=r.parents[1];protocol=json.loads((r/'benchmark_protocol_before_execution.json').read_text());binary=args.binary.resolve()
for name,h in protocol['sha256'].items():assert hashlib.sha256((root/name).read_bytes()).hexdigest()==h,name
assert protocol['external_binary_sha256']==hashlib.sha256(binary.read_bytes()).hexdigest()
start=time.monotonic();data=lzma.decompress((r/'frame_inputs/fixtures.txt.xz').read_bytes());read_s=time.monotonic()-start;before=time.monotonic();result=subprocess.run([str(binary)],input=data,stdout=subprocess.PIPE,check=False);child_s=time.monotonic()-before;storage=r/'raw_storage';storage.mkdir(exist_ok=True);raw=storage/'native_raw.jsonl.xz';before=time.monotonic()
with lzma.open(raw,'xb',preset=1)as out:out.write(result.stdout)
with raw.open('rb')as f:os.fsync(f.fileno())
(r/'native_raw.jsonl.xz').symlink_to('raw_storage/native_raw.jsonl.xz');summary={'exit_code':result.returncode,'records':result.stdout.count(b'\n'),'input_read_decompress_s':read_s,'child_parse_math_print_communicate_s':child_s,'compress_fsync_s':time.monotonic()-before,'whole_wrapper_s':time.monotonic()-start,'uncompressed_bytes':len(result.stdout),'raw_sha256':hashlib.sha256(raw.read_bytes()).hexdigest(),'physical_raw':str(raw.resolve()),'scope':'INPUT_READ_DECOMPRESS_CHILD_PARSE_POINT_MATH_PRINT_STDOUT_COMPRESS_FSYNC; EXCLUDES_IMPORTS_FINAL_SUMMARY'}
with(r/'native_wrapper.json').open('x')as f:json.dump(summary,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
print(json.dumps(summary),flush=True);assert result.returncode==0 and summary['records']==8060

"""Stream all16k sparse and fixed1680 full reference records; stop child on write failure."""
import argparse,hashlib,json,lzma,os,subprocess,threading,time
from pathlib import Path
parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--binary',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
for name,h in json.loads((r/'sparse_benchmark_protocol_before_execution.json').read_text())['sha256'].items():assert hashlib.sha256((root/name).read_bytes()).hexdigest()==h,name
begin=time.monotonic();p=subprocess.Popen([str(args.binary.resolve())],stdin=subprocess.PIPE,stdout=subprocess.PIPE);errors=[]
def send():
    try:
        with lzma.open(r/'fixtures.txt.xz','rb')as f:
            while block:=f.read(65536):p.stdin.write(block)
        p.stdin.close()
    except BaseException as e:errors.append(repr(e));p.stdin.close()
thread=threading.Thread(target=send);thread.start();lines=0;failure=None;raw=r/'native_sparse_201_reference_21.jsonl.xz'
try:
    with lzma.open(raw,'xb',preset=1)as out:
        for line in p.stdout:out.write(line);lines+=1
except BaseException as e:
    failure=repr(e);p.terminate()
finally:
    p.stdout.close();thread.join();rc=p.wait()
if raw.exists():
    with raw.open('rb')as f:os.fsync(f.fileno())
summary={'exit_code':rc,'lines':lines,'wrapper_s':time.monotonic()-begin,'writer_errors':errors,'output_failure':failure,'native_raw_sha256':hashlib.sha256(raw.read_bytes()).hexdigest()if raw.exists()else None,'reference_grid_count_fixed':1680,'scope':'COMPRESSED_INPUT_READ_DECOMPRESS_STDIN_NATIVE_PARSE_PREPARE_QUERY_REFERENCE_STDOUT_COMPRESS_FSYNC; EXCLUDES_PYTHON_IMPORTS_AND_FINAL_SUMMARY','native_and_reference_work_interleaved':True}
with(r/'native_wrapper_sparse.json').open('x')as f:json.dump(summary,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
print(json.dumps(summary),flush=True);assert rc==0 and lines==16120 and not errors and failure is None

"""Run the fixed native20; persist stdout even when the native process fails."""
import argparse,json,lzma,os,subprocess,time
from pathlib import Path
from continuous_io import load,save,sha
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run.resolve();root=r.parents[1];protocol=load(r/'implementation_freeze.json')
    for name,h in protocol['sha256'].items():assert sha(root/name)==h,name
    binary=r/'native/export_native_continuous';assert sha(binary)==protocol['binary_sha256'];receipt=load(r/'verified_input_receipt.json');assert receipt['pass_'];assert sha(r/'inputs/fixtures.txt')==receipt['text_sha256']
    start=time.monotonic();data=(r/'inputs/fixtures.txt').read_bytes();before=time.monotonic();child=subprocess.run([str(binary)],input=data,stdout=subprocess.PIPE,stderr=subprocess.PIPE);child_s=time.monotonic()-before
    raw=r/'native_raw.jsonl.xz';before=time.monotonic()
    with lzma.open(raw,'xb',preset=1)as f:f.write(child.stdout)
    with raw.open('rb')as f:os.fsync(f.fileno())
    (r/'native_stderr.txt').write_bytes(child.stderr)
    report={'exit_code':child.returncode,'raw_records':child.stdout.count(b'\n'),'uncompressed_bytes':len(child.stdout),'child_parse_math_print_communicate_s':child_s,'compression_fsync_s':time.monotonic()-before,'whole_wrapper_s':time.monotonic()-start,'raw_sha256':sha(raw),'scope':'input read + child parse/construct/two predict/serialize/flush + communicate + compression/fsync; not full source or closed loop'};save(r/'native_wrapper.json',report);print(json.dumps(report),flush=True)
    assert child.returncode==0 and report['raw_records']==40
if __name__=='__main__':main()

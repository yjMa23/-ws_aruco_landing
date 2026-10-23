"""Execute frozen native source; retain exact timing literals beside immutable base."""
import argparse,csv,hashlib,json,lzma,os,re,subprocess,threading,time
from pathlib import Path

KEYS='append_s backend_whole_s basis_s build_s cache_s certify_s continuous_s envelope_construct_s initialize_s input_tree_refinement_support_nominal_json_flush_s parse_s pivot_s predict_s prepare_s refined_build_s scan_s solve_s through_frame_json_flush_s total_s whole_s'.split()
TOKEN=re.compile(rb'("(?:'+b'|'.join(k.encode()for k in KEYS)+rb')":)(-?[0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?)')
def sha(p):
    h=hashlib.sha256()
    with p.open('rb')as f:
        for block in iter(lambda:f.read(1048576),b''):h.update(block)
    return h.hexdigest()
def save(p,d):
    with p.open('x')as f:json.dump(d,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def restore(base,overlay,target,expected):
    with lzma.open(base,'rb')as source,lzma.open(overlay,'rb')as patch,target.open('xb')as output:
        compressor=lzma.LZMACompressor(preset=1)
        for line in source:
            row=patch.readline();assert row.endswith(b'\n');values=iter(row.rstrip(b'\n').split())
            result=TOKEN.sub(lambda m:m[1]+next(values),line);assert next(values,None)is None
            output.write(compressor.compress(result))
        assert not patch.readline();output.write(compressor.flush());output.flush();os.fsync(output.fileno())
    assert sha(target)==expected
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);p.add_argument('--base',type=Path,required=True);p.add_argument('--frames',type=Path,required=True);a=p.parse_args();r=a.run.resolve();base=a.base.resolve();frames=a.frames.resolve();protocol=json.loads((r/'cold_protocol.json').read_text());binary=r/'native/export_persistent_stream'
    assert sha(binary)==protocol['binary_sha256']and sha(base)==protocol['base_sha256']and sha(frames)==protocol['frames_sha256']and KEYS==protocol['timing_keys']
    errors=[];count=tokens=frame_count=cold_bytes=0;current=None;timing=[];compressor=lzma.LZMACompressor(preset=1);digest=hashlib.sha256();start=time.monotonic()
    with(r/'native_stderr.txt').open('xb')as stderr:
        child=subprocess.Popen([str(binary)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=stderr)
        def feed():
            try:
                for frame in json.loads(frames.read_text()):child.stdin.write((json.dumps(frame,separators=(',',':'),allow_nan=False)+'\n').encode())
                child.stdin.close()
            except Exception as e:errors.append(repr(e))
        writer=threading.Thread(target=feed);writer.start()
        try:
            with lzma.open(base,'rb')as source,lzma.open(r/'cold_timing_literals.xz','xb',preset=1)as patch:
                for line in child.stdout:
                    first=source.readline();assert first
                    if TOKEN.sub(rb'\1#',first)!=TOKEN.sub(rb'\1#',line):
                        save(r/'first_mismatch.json',{'record':count,'base':first.decode(),'cold':line.decode()});raise AssertionError('non-timing literal mismatch')
                    values=[m[2]for m in TOKEN.finditer(line)];patch.write(b' '.join(values)+b'\n');tokens+=len(values);count+=1
                    compressed=compressor.compress(line);digest.update(compressed);cold_bytes+=len(compressed)
                    if b'"record":"frame"'in line:
                        current=json.loads(line);frame_count+=1
                        if current['tick']%100==0:print(json.dumps({'episode':current['episode'],'tick':current['tick'],'frames':frame_count}),flush=True)
                    elif b'"record":"frame_timing"'in line:
                        rec=json.loads(line);assert rec['id']==current['id'];timing.append({'id':rec['id'],'episode':current['episode'],'tick':current['tick'],'ready':current['ready'],'includes_initialization':rec['includes_initialization'],'whole_native_through_frame_flush_s':rec['through_frame_json_flush_s']})
                assert not source.readline()
        except BaseException:
            child.terminate();raise
        finally:
            try:rc=child.wait(timeout=5)
            except subprocess.TimeoutExpired:child.kill();rc=child.wait()
            writer.join(timeout=5);assert not writer.is_alive();child.stdout.close();stderr.flush();os.fsync(stderr.fileno())
    compressed=compressor.flush();digest.update(compressed);cold_bytes+=len(compressed)
    with(r/'cold_timing_literals.xz').open('rb')as f:os.fsync(f.fileno())
    with(r/'timing_samples.csv').open('x')as f:w=csv.DictWriter(f,fieldnames=timing[0]);w.writeheader();w.writerows(timing);f.flush();os.fsync(f.fileno())
    assert rc==0 and not errors and frame_count==3005 and len(timing)==3005
    save(r/'cold_stream_report.json',{'pass_':True,'native_exit':rc,'all_non_timing_literal_records_identical':count,'physical_seconds_never_masked':True,'timing_tokens':tokens,'frames':frame_count,'base_sha256':sha(base),'overlay_sha256':sha(r/'cold_timing_literals.xz'),'cold_xz_sha256':digest.hexdigest(),'cold_xz_bytes':cold_bytes,'wrapper_whole_s':time.monotonic()-start,'GT_read':False,'H_s':0,'not_actual_controller_or_plant':True})
    print('COMPLETE_COLD_STREAM_NON_TIME_IDENTITY_PASS',count,frame_count,flush=True)
if __name__=='__main__':main()

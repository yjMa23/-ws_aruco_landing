"""Causal original3005 streaming native source with bounded failure-safe logging."""
import argparse,csv,hashlib,json,lzma,os,subprocess,threading,time,traceback
from pathlib import Path

def sha(p):
    h=hashlib.sha256()
    with p.open('rb')as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def save(p,d):
    with p.open('x')as f:json.dump(d,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);p.add_argument('--raw-output',type=Path);p.add_argument('--current-state-taylor',action='store_true');args=p.parse_args();r=args.run.resolve();root=r.parents[1];freeze=json.loads((r/'implementation_freeze.json').read_text())
    for name,h in freeze['sha256'].items():assert sha(root/name)==h,name
    for name,h in json.loads((r/'verified_input_receipt.json').read_text())['sha256'].items():assert sha(r/name)==h,name
    binary=r/'native/export_persistent_stream';assert sha(binary)==freeze['binary_sha256'];frames=json.loads((r/'inputs/frames.json').read_text());assert len(frames)==3005;output=r/'snapshots';output.mkdir();logical=r/'native_raw.jsonl.xz';raw=args.raw_output.resolve()if args.raw_output else logical;start=time.monotonic();timing=[];snapshots=[];writer_errors=[];native_exception=None;summary=None;seen=0;events={}
    assert not logical.exists()and not logical.is_symlink()and not raw.exists();raw.parent.mkdir(parents=True,exist_ok=True)
    def available(path):return os.statvfs(path).f_bavail*os.statvfs(path).f_frsize
    assert available(raw.parent)>100*1024*1024 and available(r)>8*1024*1024,'source stream needs raw and metadata reserves'
    with(r/'native_stderr.txt').open('xb')as stderr:
        command=[str(binary)]+(['--current-state-taylor']if args.current_state_taylor else [])
        child=subprocess.Popen(command,stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=stderr)
        save(r/'native_process_identity.json',{'pid':child.pid,'start_stat':Path('/proc/'+str(child.pid)+'/stat').read_text(),'binary_sha256':sha(binary),'argv':command,'start_epoch':time.time()})
        def write():
            try:
                for frame in frames:child.stdin.write((json.dumps(frame,separators=(',',':'),allow_nan=False)+'\n').encode())
                child.stdin.close()
            except Exception as e:writer_errors.append(repr(e))
        writer=threading.Thread(target=write);writer.start()
        current=None
        try:
            with lzma.open(raw,'xb',preset=1)as destination:
                for line in child.stdout:
                    if min(available(raw.parent),available(r))<8*1024*1024:raise OSError('output reserve exhausted; terminate and preserve prefix')
                    destination.write(line);record=json.loads(line);kind=record['record'];events[kind]=events.get(kind,0)+1
                    if kind=='frame':
                        assert record['id']==seen;seen+=1;current=record
                        if record['proof_snapshot']:
                            name=str(record['episode'])+'_'+str(record['tick'])+'.json.xz';target=output/name
                            with lzma.open(target,'xt',preset=1)as f:json.dump(record,f,separators=(',',':'),allow_nan=False);f.write('\n')
                            snapshots.append({'episode':record['episode'],'tick':record['tick'],'file':name,'sha256':sha(target),'ready':record['ready']})
                        if record['tick']%100==0:print(json.dumps({'episode':record['episode'],'tick':record['tick'],'ready':record['ready'],'continuous_min_ideal_m':record['continuous']['minimum_inside_ideal_gap_m']if record['continuous']else None,'elapsed_s':time.monotonic()-start}),flush=True)
                    elif kind=='frame_timing':
                        assert current is not None and record['id']==current['id'];timing.append({'id':record['id'],'episode':current['episode'],'tick':current['tick'],'ready':record['ready'],'includes_initialization':record['includes_initialization'],'whole_native_through_frame_flush_s':record['through_frame_json_flush_s'],**{k:current[k]for k in ['parse_s','append_s','initialize_s','predict_s','continuous_s']}})
                    elif kind=='summary':summary=record
        except Exception as e:
            native_exception={'repr':repr(e),'traceback':traceback.format_exc()};child.terminate()
        finally:
            try:rc=child.wait(timeout=5)
            except subprocess.TimeoutExpired:child.kill();rc=child.wait()
            child.stdout.close();writer.join(timeout=5);assert not writer.is_alive();stderr.flush();os.fsync(stderr.fileno())
    with raw.open('rb')as f:os.fsync(f.fileno())
    if raw!=logical:logical.symlink_to(os.path.relpath(raw,r))
    if timing:
        with(r/'timing_samples.csv').open('x')as f:writer_csv=csv.DictWriter(f,fieldnames=timing[0]);writer_csv.writeheader();writer_csv.writerows(timing);f.flush();os.fsync(f.fileno())
    report={'exit_code':rc,'frames_received':seen,'timing_frames':len(timing),'snapshots':snapshots,'events':events,'native_summary':summary,'writer_errors':writer_errors,'reader_exception':native_exception,'raw_sha256':sha(raw),'raw_bytes':raw.stat().st_size,'raw_logical_path':str(logical),'raw_physical_path':str(raw),'wrapper_whole_s':time.monotonic()-start,'GT_read':False,'H_s':0,'not_actual_control_or_plant':True,'timing_scope':'NATIVE_PARSE_APPEND_INITIALIZATION_CONTRACTION_ALL_SUPPORT_NOMINAL_200CELL_IDEAL_GEOMETRY_FRAME_JSON_FLUSH; final timing-record write/reader/compression/fsync outside native timer, wrapper includes them','excluded':['pixel/observation-generation','coordinate/time alignment','window-owner-NMPC','actual command adoption','plant/contact']}
    save(r/'native_wrapper.json',report);print(json.dumps({k:v for k,v in report.items()if k not in ['snapshots','events']}),flush=True)
    assert rc==0 and seen==3005 and len(timing)==3005 and len(snapshots)==20 and summary is not None and native_exception is None
if __name__=='__main__':main()

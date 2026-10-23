"""Four independent development processes; the solver never receives profiles or GT."""
from __future__ import annotations
import argparse,csv,hashlib,json,os,time,traceback
from concurrent.futures import ProcessPoolExecutor,as_completed
from pathlib import Path
import multiprocessing
import numpy as np
from bounded_harmonic import angles,solve_channel,trajectory

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()
def save(path,value):
    with path.open('x')as f:json.dump(value,f,ensure_ascii=False,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def worker(job):
    directory=Path(job['directory']);directory.mkdir();save(directory/'input.json',job)
    start=time.monotonic();result=dict(episode=job['episode'],tick=job['tick'],origin=job['origin'],
        raw_supported=job['raw_supported'],H_s=0,PID=os.getpid(),input_sha256=sha(directory/'input.json'))
    try:
        if not job['raw_supported']:
            result.update(complete=False,reason='RAW_SOURCE_UNSUPPORTED',channels=[],forecast=None)
        else:
            channels=[solve_channel(job['times'],column,noise,i,job['origin'])
                      for i,(column,noise)in enumerate(zip(job['values'],job['noise']))]
            result.update(complete=all(c['complete']for c in channels),channels=channels,forecast=trajectory(channels))
            result['reason']='CONDITIONAL_DEVELOPMENT_SET'if result['complete']else 'INCOMPLETE_CHANNEL'
        result['operational_pass']=True
    except Exception:
        result.update(operational_pass=False,reason='OPERATIONAL_FAILURE',traceback=traceback.format_exc())
    result['elapsed_s']=time.monotonic()-start
    save(directory/'result.json',result)
    save(directory/'receipt.json',dict(result_sha256=sha(directory/'result.json'),input_sha256=result['input_sha256'],
        elapsed_s=result['elapsed_s'],operational_pass=result['operational_pass']))
    return dict(episode=job['episode'],tick=job['tick'],directory=str(directory),
                result_sha256=sha(directory/'result.json'),operational_pass=result['operational_pass'],elapsed_s=result['elapsed_s'])

def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True);args=parser.parse_args()
    run=args.run.resolve();root=run.parents[1];protocol=json.loads((run/'protocol_pose_order_corrected.json').read_text())
    assert protocol['origins']==[100,300,400,600] and protocol['workers']==4
    for name,expected in protocol['inputs'].items():assert sha(name)==expected
    freeze=json.loads((run/'implementation_freeze.json').read_text())
    for name,expected in freeze['source_sha256'].items():assert sha(root/name)==expected
    paths=list(protocol['inputs']);observations=next(Path(p)for p in paths if Path(p).name=='observations.csv')
    metadata=next(Path(p)for p in paths if Path(p).name=='frame_meta.csv')
    meta={(row['episode'],int(row['tick'])):row for row in csv.DictReader(metadata.open())}
    episodes={}
    for row in csv.DictReader(observations.open()):
        assert row['split']=='development'
        episodes.setdefault(row['episode'],[]).append(row)
    assert len(episodes)==5
    jobs=[]
    for episode,rows in episodes.items():
        assert len(rows)==601 and [int(r['tick'])for r in rows]==list(range(601))
        times=[];columns=[[]for _ in range(5)]
        for row in rows:
            tick=int(row['tick']);m=meta[episode,tick]
            if int(m['status'])in [0,1,2]:
                assert int(row['available'])==1
                position=[float(row['rel_p'+a])+float(row['uav_p'+a])for a in 'xyz']
                attitude=angles([float(row[k])for k in ['qw','qx','qy','qz']])
                times.append(float(row['time_s'])-1000.)
                for col,value in zip(columns,position+attitude):col.append(value)
            if tick in protocol['origins']:
                supported=int(m['supported'])==1
                jobs.append(dict(episode=episode,tick=tick,origin=float(row['time_s'])-1000.,raw_supported=supported,
                    times=list(times),values=[list(v)for v in columns],noise=[np.sqrt(3.)*.01,np.sqrt(3.)*.01,np.sqrt(3.)*.015,.010,.010],
                    directory=str(run/'cases'/(episode+'_tick'+str(tick))),
                    observation_prefix_rows=tick+1,observation_sha256=sha(observations),metadata_sha256=sha(metadata),
                    protocol_sha256=sha(run/'protocol_pose_order_corrected.json')))
    assert len(jobs)==20
    (run/'cases').mkdir();save(run/'jobs.json',jobs)
    start=time.monotonic();results=[]
    with ProcessPoolExecutor(max_workers=4,mp_context=multiprocessing.get_context('spawn'))as pool:
        for future in as_completed([pool.submit(worker,job)for job in jobs]):
            result=future.result();results.append(result)
            print(json.dumps(result),flush=True)
    results.sort(key=lambda x:(x['episode'],x['tick']))
    save(run/'development_index.json',dict(cases=results,elapsed_s=time.monotonic()-start,workers=4,
        operational_pass=all(r['operational_pass']for r in results),calibration_or_test_generated=False,H_s=0,GOAL='ACTIVE'))
    if not all(r['operational_pass']for r in results):raise RuntimeError('preserved operational failure; no case replaced')

if __name__=='__main__':main()

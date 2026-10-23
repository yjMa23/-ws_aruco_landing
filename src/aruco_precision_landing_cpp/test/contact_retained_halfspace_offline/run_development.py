"""Single finite original20 development audit; no GT, tuning or calibration."""
import argparse,csv,hashlib,json,lzma,os,time
from pathlib import Path
from retained_halfspace import histories,solve_axis,ideal_points


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,value,compressed=False):
    opener=lzma.open if compressed else open
    with opener(p,'xt',**({'preset':1}if compressed else{}))as f:json.dump(value,f,separators=(',',':'),allow_nan=False);f.write('\n')
    with p.open('rb')as f:os.fsync(f.fileno())
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for freeze in ['protocol_before_code.json','implementation_freeze.json']:
        for name,digest in json.loads((r/freeze).read_text())['sha256'].items():assert sha(root/name)==digest,name
    start=time.monotonic();raw=list(csv.DictReader((r/'inputs/observations.csv').open()));assert len(raw)==3005
    episodes=list(dict.fromkeys(x['episode']for x in raw));assert len(episodes)==5;output=r/'cases';output.mkdir();records=[]
    with(r/'timing.csv').open('x')as log:
        writer=csv.writer(log);writer.writerow(['case','axis','elapsed_math_s','serialize_compress_fsync_s','through_result_s','nodes','leaves','complete']);log.flush();os.fsync(log.fileno())
        for episode in episodes:
            for tick in [100,300,400,600]:
                begun=time.monotonic();prefix=[x for x in raw if x['episode']==episode and int(x['tick'])<=tick];case=episode+'_'+str(tick);job=histories(prefix);assert len(prefix)==tick+1 and job['ready'];d=output/case;d.mkdir();save(d/'input.json',job);channels=[]
                for axis,h in enumerate(job['axes']):
                    before=time.monotonic();result=solve_axis(h,axis,job['origin']);math_end=time.monotonic();channels.append(result);file=d/('axis'+str(axis)+'.json.xz');save(file,result,True);end=time.monotonic()
                    writer.writerow([case,axis,math_end-before,end-math_end,end-before,len(result['nodes']),len(result.get('leaves',[])),int(result['complete'])]);log.flush();os.fsync(log.fileno());print(json.dumps({'case':case,'axis':axis,'complete':result['complete'],'nodes':len(result['nodes']),'leaves':len(result.get('leaves',[])),'through_result_s':end-before}),flush=True)
                points=ideal_points(channels,job['origin']);summary={'case':case,'episode':episode,'tick':tick,'complete':all(x['complete']for x in channels),'points':points,'H_s':0,'landing_success':None,'value_only_not_full_12_state':True,'elapsed_s':time.monotonic()-begun,'input_sha256':sha(d/'input.json'),'axis_result_sha256':{p.name:sha(p)for p in sorted(d.glob('axis*.json.xz'))}};save(d/'summary.json',summary);records.append(summary)
    complete=all(x['complete']for x in records);save(r/'development_index.json',{'cases':records,'complete':complete,'GT_read':False,'H_s':0,'landing_success':None,'wall_s':time.monotonic()-start,'no_actual_continuous_window_claim':True});print(json.dumps({'cases':len(records),'complete':complete}),flush=True)
    if not complete:raise SystemExit(1)


if __name__=='__main__':main()

"""No GT: independently replay every original development frame and recorded joint matrix."""
import argparse,csv,hashlib,json,os
from concurrent.futures import ProcessPoolExecutor,as_completed
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import independent_math as independent
TOLERANCE=dict(mean_abs=2e-6,shape_abs=5e-10,shape_relative=1e-3)


def load(path):return json.loads(path.read_text())
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def predictions(path):
    result={}
    with path.open()as stream:
        reader=csv.reader(stream);header=next(reader)
        assert header[:5]==['episode','tick','origin','tau','grid_motion_valid']and len(header)==114
        for row in reader:result.setdefault((row[0],int(row[1])),[]).append([float(x)for x in row[2:]])
    return {k:np.array(v)for k,v in result.items()}


def compare(model,raw,recorded,tolerance):
    tau=recorded[:,1];body=np.array([float(raw['uav_p'+a])for a in 'xyz']);velocity=np.array([float(raw['uav_v'+a])for a in 'xyz'])
    points=independent.predict(model,tau,body,velocity);maximum_mean=0.;maximum_shape=0.
    for actual,point in zip(recorded,points):
        a=actual[3:];assert len(a)==109 and actual[2]==point['domain']
        expected=np.r_[point['p'],point['v'],point['a'],point['q'],point['w'],point['alpha'],point['chart']]
        error=max(float(np.max(np.abs(a[:9]-expected[:9]))),float(np.max(np.abs(a[13:31]-expected[13:31]))),
                  float((Rotation.from_quat(np.roll(a[9:13],-1)).inv()*Rotation.from_quat(np.roll(point['q'],-1))).magnitude()))
        assert error<=tolerance['mean_abs'],('mean',raw['episode'],raw['tick'],actual[1],error)
        assert abs(np.linalg.norm(a[9:13])-1)<1e-12
        matrix=np.zeros((12,12));index=31
        for i in range(12):
            for j in range(i,12):matrix[i,j]=matrix[j,i]=a[index];index+=1
        assert np.all(np.isfinite(matrix))and np.linalg.eigvalsh(matrix)[0]>0
        delta=float(np.max(np.abs(matrix-point['shape'])));scale=float(np.max(np.abs(matrix)))
        assert delta<=tolerance['shape_abs']+tolerance['shape_relative']*scale,('shape',raw['episode'],raw['tick'],actual[1],delta,scale)
        maximum_mean=max(maximum_mean,error);maximum_shape=max(maximum_shape,delta/max(scale,1e-30))
    return dict(points=len(points),mean_error=maximum_mean,shape_relative_error=maximum_shape)


def verify_episode(task):
    episode,raws,journal,stream,prefix,parameters,tolerance=task;history=([],[],0);metrics=[];points=0;prefix_points=0
    for raw in raws:
        tick=int(raw['tick']);history,status=independent.ingest(history,raw);times,values,generation=history;now=float(raw['time_s']);entry=journal[tick]
        assert int(entry['update_status'])==status and int(entry['generation'])==generation and int(entry['samples'])==len(times)
        model=independent.fit(times,values,now);valid=model is not None
        assert int(entry['fit_valid'])==valid and int(entry['prediction_valid'])==valid
        if not valid:
            assert tick not in stream;metrics.append(dict(tick=tick,valid=False));continue
        assert abs(float(entry['age'])-(now-times[-1]))<1e-12
        recorded=stream[tick];assert recorded.shape==(21,112)and np.array_equal(recorded[:,1],np.arange(21)/20.)
        metric=compare(model,raw,recorded,tolerance);points+=metric['points']
        for axis,row in enumerate(parameters[tick]):
            assert int(row['axis'])==axis and float(row['reference'])==model['reference']and int(row['samples'])==len(times)
            w=float(row['frequency']);n=2 if axis<2 else 4;assert (w==0 if axis<2 else .1<=w<=3.)
            local=independent.solve(np.array(times)-model['reference'],np.array(values)[:,axis:axis+1],w)[0]
            beta=np.array([float(row['b'+str(i)])for i in range(4)]);design=independent.basis(np.array(times)-model['reference'],w)
            assert np.max(np.abs(design@(beta-local['beta'])))<2e-8
            assert abs(float(row['rss'])-local['rss'])<1e-9
            minimum=model['models'][axis][model['best'][axis]]['rss']
            assert local['rss']<=minimum+1e-8,('objective',episode,tick,axis,local['rss'],minimum)
        if tick in prefix:
            original=prefix[tick];assert original.shape==(201,112)
            # 两种运行方式都只使用当时前缀，所有重合锚须逐binary64相同。
            assert np.array_equal(recorded,original[::10])
            other=compare(model,raw,original,tolerance);prefix_points+=other['points']
            metric['mean_error']=max(metric['mean_error'],other['mean_error']);metric['shape_relative_error']=max(metric['shape_relative_error'],other['shape_relative_error'])
        metric.update(tick=tick,valid=True);metrics.append(metric)
    return dict(episode=episode,frames=len(raws),valid=sum(x['valid']for x in metrics),stream_points=points,prefix_points=prefix_points,
                maximum_mean_error=max(x.get('mean_error',0)for x in metrics),maximum_shape_relative_error=max(x.get('shape_relative_error',0)for x in metrics),metrics=metrics)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);args=parser.parse_args();run=args.run.resolve()
    for name,value in load(run/'development_freeze.json')['sha256'].items():assert sha(run/name)==value
    tolerance=TOLERANCE
    observations={};journal={};parameters={}
    for raw in csv.DictReader((run/'inputs/observations.csv').open()):
        assert raw['split']=='development';observations.setdefault(raw['episode'],[]).append(raw)
    for raw in csv.DictReader((run/'development_stream/journal.csv').open()):journal.setdefault(raw['episode'],{})[int(raw['tick'])]=raw
    for raw in csv.DictReader((run/'development_stream/parameters.csv').open()):parameters.setdefault(raw['episode'],{}).setdefault(int(raw['tick']),[]).append(raw)
    stream=predictions(run/'development_stream/predictions.csv');prefix=predictions(run/'development_prefixes/predictions.csv');assert len(prefix)==20
    tasks=[]
    for episode,raws in observations.items():
        assert len(raws)==601 and [int(r['tick'])for r in raws]==list(range(601))
        tasks.append((episode,raws,journal[episode],{k[1]:v for k,v in stream.items()if k[0]==episode},
                      {k[1]:v for k,v in prefix.items()if k[0]==episode},parameters[episode],tolerance))
    results=[]
    with ProcessPoolExecutor(max_workers=4)as pool:
        for future in as_completed([pool.submit(verify_episode,t)for t in tasks]):
            result=future.result();results.append(result);print(json.dumps({k:v for k,v in result.items()if k!='metrics'}),flush=True)
    report=dict(pass_=True,episodes=results,frames=sum(r['frames']for r in results),valid=sum(r['valid']for r in results),stream_points=sum(r['stream_points']for r in results),prefix_points=sum(r['prefix_points']for r in results),
                maximum_mean_error=max(r['maximum_mean_error']for r in results),maximum_shape_relative_error=max(r['maximum_shape_relative_error']for r in results),GT_read=False,H_s=0,landing_success=None)
    assert report['frames']==3005 and report['prefix_points']==4020
    with args.output.open('x')as f:json.dump(report,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps({k:v for k,v in report.items()if k!='episodes'}),flush=True)


if __name__=='__main__':main()

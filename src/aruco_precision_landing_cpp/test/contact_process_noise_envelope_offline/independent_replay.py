"""Independent SciPy reference for the original coarse-cell curve and conditional envelopes."""
from pathlib import Path
from functools import lru_cache
import argparse
import csv
import hashlib
import json
import struct
import numpy as np
from scipy.linalg import expm
from scipy.spatial.transform import Rotation

ARTIFACT='da020f2b387ec39bfebaac7d4099ac5bc864f79dc43ca6589e073ecd375dc67a'
SCENES=('static','constant','heave','rollpitch','combined')
STEP=.005


def sha(path):
    h=hashlib.sha256()
    with Path(path).open('rb')as source:
        for part in iter(lambda:source.read(1024*1024),b''):h.update(part)
    return h.hexdigest()


@lru_cache(None)
def transition(dt):
    return expm(np.array([[0.,1.,0.],[0.,0.,1.],[0.,0.,-4.]])*dt)


def flow_many(coarse,k,s):
    k=np.asarray(k);d=(k%10)*STEP+s;c=coarse[k//10]
    matrices=np.array([transition(float(t))for t in d])
    states=np.stack((c[:,1:4],c[:,4:7],c[:,7:10]),axis=2)
    state=np.einsum('nij,naj->nai',matrices,states)
    q=(Rotation.from_rotvec(c[:,14:17]*d[:,None]+.5*c[:,17:20]*d[:,None]**2)*
       Rotation.from_quat(c[:,[11,12,13,10]])).as_quat()[:,[3,0,1,2]]
    out=np.column_stack((k*STEP+s,state[:,:,0],state[:,:,1],state[:,:,2],q,
                         c[:,14:17]+c[:,17:20]*d[:,None],c[:,17:20]))
    # Preserve the actual coarse numeric anchors, rather than normalizing them again.
    out[d==0.]=c[d==0.]
    return out


def reference(coarse,bounds):
    anchors=flow_many(coarse,np.arange(201),0.)
    k=np.arange(200);d0=(k%10)*STEP;c=coarse[k//10]
    left,right=anchors[:-1],anchors[1:];end=flow_many(coarse,k,STEP)
    A=np.column_stack((np.linalg.norm(end[:,1:4]-right[:,1:4],axis=1),
       np.linalg.norm(end[:,4:7]-right[:,4:7],axis=1),
       (Rotation.from_quat(end[:,[11,12,13,10]]).inv()*Rotation.from_quat(right[:,[11,12,13,10]])).magnitude(),
       np.linalg.norm(end[:,14:17]-right[:,14:17],axis=1)))
    B=5.+np.linalg.norm(left[:,7:10],axis=1);C=1.+np.linalg.norm(c[:,17:20],axis=1)
    L,R=bounds[:-1],bounds[1:];s=STEP/2;e=STEP-s
    def path(a,b):
        return .5*(b-a)*(np.linalg.norm(c[:,14:17]+c[:,17:20]*a[:,None],axis=1)+
                         np.linalg.norm(c[:,14:17]+c[:,17:20]*b[:,None],axis=1))
    middle=np.column_stack(((e*L[:,0]+s*(R[:,0]+A[:,0]))/STEP+.5*B*s*e+2e-12,
      np.minimum(L[:,1]+B*s,R[:,1]+A[:,1]+B*e)+2e-12,
      np.minimum(L[:,2]+3*s+path(d0,d0+s),R[:,2]+A[:,2]+3*e+path(d0+s,d0+STEP))+2e-12,
      np.minimum(L[:,3]+C*s,R[:,3]+A[:,3]+C*e)+2e-12))
    V=np.maximum(np.linalg.norm(left[:,4:7],axis=1),np.linalg.norm(end[:,4:7],axis=1))
    W=np.maximum(np.linalg.norm(left[:,14:17],axis=1),np.linalg.norm(end[:,14:17],axis=1))
    rv=np.maximum(L[:,1],R[:,1]+A[:,1])+B*STEP/2+2e-12
    rw=np.maximum(L[:,3],R[:,3]+A[:,3])+C*STEP/2+2e-12
    rr=np.maximum(L[:,2],R[:,2]+A[:,2])+(3+W)*STEP/2+2e-12
    margins=np.column_stack((2.-V-rv,5.-np.linalg.norm(left[:,7:10],axis=1),
      1.-np.linalg.norm(left[:,17:20],axis=1),np.pi-rr,3.-W-rw-2*np.sin(rr/2)*W))
    return np.vstack((np.column_stack((anchors,bounds)),np.column_stack((flow_many(coarse,k,s),middle)))),margins


def read_record(stream,tick,width,allowed):
    raw=stream.read(8)
    if len(raw)!=8:raise ValueError('truncated record header')
    actual,n=struct.unpack('<II',raw)
    if actual!=tick or n not in allowed:raise ValueError('record identity/count')
    raw=stream.read(n*width*8)
    if len(raw)!=n*width*8:raise ValueError('truncated record payload')
    data=np.frombuffer(raw,dtype='<f8').reshape(n,width)
    if not np.isfinite(data).all():raise ValueError('nonfinite recorded value')
    return data


def compare(actual,expected):
    if actual.shape!=expected.shape:raise ValueError('reference shape mismatch')
    difference=np.max(np.abs(actual-expected),initial=0.)
    if not np.isfinite(difference) or difference>2e-9:raise ValueError(f'independent reference difference {difference}')
    return float(difference)


def costs(values):
    a=np.asarray(values)
    return dict(n=len(a),mean=float(a.mean()),P95=float(np.percentile(a,95)),
                P99=float(np.percentile(a,99)),max=float(a.max()),above50ms=int((a>.05).sum()))


def replay(coarse_path,meta_path,artifact_path,actual):
    assert sha(artifact_path)==ARTIFACT
    bounds=np.array(json.loads(Path(artifact_path).read_text())['global_bounds']);assert bounds.shape==(201,4)
    metadata=list(csv.DictReader(Path(meta_path).open()));assert len(metadata)==3005
    result={};maximum=0.;total=0;domain=0;timing={}
    with Path(coarse_path).open('rb')as coarse:
        assert coarse.readline()==b'SINGER_COARSE_V1\n'
        for si,scene in enumerate(SCENES):
            root=Path(actual)/scene
            frames=list(csv.DictReader((root/'frames.csv').open()));times=list(csv.DictReader((root/'timing.csv').open()))
            assert len(frames)==len(times)==601
            for key in ('input_read_parse_s','envelope_s','through_output_s','through_cost_record_s'):
                timing.setdefault(key,[]).extend(float(row[key])for row in times)
            points_count=0;accepted=0;reasons={}
            with (root/'points.bin').open('rb')as points,(root/'motion_margins.bin').open('rb')as margins:
                assert points.readline()==b'PROCESS_NOISE_CONDITIONAL_POINTS_V1\n'
                assert margins.readline()==b'PROCESS_NOISE_CELL_MARGINS_V1\n'
                for tick in range(601):
                    row=metadata[si*601+tick];frame=frames[tick]
                    assert int(row['tick'])==tick and row['scene']==scene and row['split']=='development'
                    assert int(row['seed'])==1100000000+si*100000+1 and int(row['epoch'])==si+1
                    c=read_record(coarse,tick,20,{0,21});p=read_record(points,tick,24,{0,401});m=read_record(margins,tick,5,{0,200})
                    support=bool(int(row['valid']) and float(row['age'])==0. and int(row['supported']) and
                                 int(row['status'])==1 and int(row['accepted_count'])>=20)
                    assert int(frame['tick'])==tick and int(frame['H'])==0 and bool(int(frame['valid']))==bool(int(row['valid']))
                    assert bool(int(frame['supported']))==bool(int(row['supported']))
                    assert len(p)==(401 if support else 0) and len(m)==(200 if support else 0)
                    if support:
                        expected,em=reference(c,bounds)
                        maximum=max(maximum,compare(p,expected),compare(m,em))
                        # Endpoint radii must remain the frozen binary64 values, not just close.
                        assert np.array_equal(p[:201,20:],bounds)
                        passes=bool((em>=0.).all());assert bool(int(frame['conditional_domain']))==passes
                        domain+=passes;accepted+=passes
                    else:assert not int(frame['conditional_domain'])
                    reasons[frame['reason']]=reasons.get(frame['reason'],0)+1
                    points_count+=len(p);total+=len(p)
                assert points.read()==margins.read()==b''
            result[scene]=dict(frames=601,points=points_count,conditional_domain=accepted,reasons=reasons)
        assert coarse.read()==b''
    summary=json.loads((Path(actual)/'summary.json').read_text())
    assert summary['frames']==3005 and summary['points']==total and summary['conditional_domain']==domain and summary['H']==0
    return dict(pass_=True,scope='conditional_math_only_unregistered',frames=3005,points=total,
       conditional_domain=domain,maximum_independent_difference=maximum,scenes=result,
       timing_seconds={k:costs(v)for k,v in timing.items()},H_s=0,controller_or_plant=False,
       continuous_statistical_or_execution_qualified=False,landing_success=None,GOAL='ACTIVE',
       inputs_sha256={str(p):sha(p)for p in (coarse_path,meta_path,artifact_path)},reader_sha256=sha(__file__))


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--coarse',type=Path,required=True);p.add_argument('--meta',type=Path,required=True)
    p.add_argument('--artifact',type=Path,required=True);p.add_argument('--actual',type=Path,required=True);p.add_argument('--output',type=Path,required=True)
    a=p.parse_args();report=replay(a.coarse,a.meta,a.artifact,a.actual)
    with a.output.open('x')as out:json.dump(report,out,indent=2);out.write('\n')
    print(json.dumps({k:report[k]for k in ['pass_','frames','points','maximum_independent_difference','H_s','GOAL']}))

"""Verify final 6DoF outputs using rotation matrices and their time derivatives."""
import argparse,hashlib,json,lzma,os
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation


def check(channels,forecast,k):
    mean=np.array([channel['mean']for channel in channels]);r,p=mean[3,0,k],mean[4,0,k]
    rd,pd=mean[3,1,k],mean[4,1,k];rdd,pdd=mean[3,2,k],mean[4,2,k]
    sr,cr=np.sin(r),np.cos(r);sp,cp=np.sin(p),np.cos(p)
    rx=np.array([[1,0,0],[0,cr,-sr],[0,sr,cr]])
    ry=np.array([[cp,0,sp],[0,1,0],[-sp,0,cp]])
    dr=np.array([[0,0,0],[0,-sr,-cr],[0,cr,-sr]])
    dp=np.array([[-sp,0,cp],[0,0,0],[-cp,0,-sp]])
    ddr=np.array([[0,0,0],[0,-cr,sr],[0,-sr,-cr]])
    ddp=np.array([[-cp,0,-sp],[0,0,0],[sp,0,-cp]])
    level=np.diag([1.,-1.,-1.]);rotation=level@rx@ry
    first=level@(dr*rd@ry+rx@dp*pd)
    second=level@((ddr*rd**2+dr*rdd)@ry+2*dr*rd@dp*pd+rx@(ddp*pd**2+dp*pdd))
    w=first@rotation.T;alpha=second@rotation.T+first@first.T
    vee=lambda matrix:[matrix[2,1],matrix[0,2],matrix[1,0]]
    for field in ['p','v','q','w','alpha']:assert np.all(np.isfinite(forecast[field]))
    assert abs(np.linalg.norm(forecast['q'])-1.)<=1e-12
    np.testing.assert_allclose(forecast['p'],mean[:3,0,k],atol=1e-12,rtol=0)
    np.testing.assert_allclose(forecast['v'],mean[:3,1,k],atol=1e-12,rtol=0)
    np.testing.assert_allclose(Rotation.from_quat(np.roll(forecast['q'],-1)).as_matrix(),rotation,atol=1e-12,rtol=0)
    np.testing.assert_allclose(forecast['w'],vee(w),atol=1e-12,rtol=0)
    np.testing.assert_allclose(forecast['alpha'],vee(alpha),atol=1e-12,rtol=0)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    index=json.loads((args.run/'development/index.json').read_text());assert len(index['cases'])==20
    rows=[]
    for entry in index['cases']:
        directory=args.run/'development'/entry['case'];path=directory/'result.json'
        assert hashlib.sha256(path.read_bytes()).hexdigest()==entry['result_sha256']
        record=json.loads(path.read_text());count=0
        if record['complete']:
            channels=[]
            for channel in record['channels']:
                path=directory/channel['file'];assert hashlib.sha256(path.read_bytes()).hexdigest()==channel['sha256']
                with lzma.open(path,'rt')as stream:channels.append(json.load(stream))
            assert len(channels)==5 and len(record['forecast'])==3
            for k,forecast in enumerate(record['forecast']):
                assert forecast['tau']==[.05,.25,1.][k];check(channels,forecast,k);count+=1
        else:assert record['forecast']is None
        rows.append(dict(case=entry['case'],complete=record['complete'],forecasts_verified=count))
    report=dict(pass_=True,cases=rows,forecasts=sum(row['forecasts_verified']for row in rows),GT_read=False,H_s=0)
    with args.output.open('x')as stream:json.dump(report,stream,indent=2);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    print(json.dumps({k:v for k,v in report.items()if k!='cases'}),flush=True)


if __name__=='__main__':main()

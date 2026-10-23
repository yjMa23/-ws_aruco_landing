"""Independent input/parameter/support/geometry replay; no GT or native calls."""
import argparse,csv,hashlib,json,math,os,sys
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
from independent_intervals import I,query,gap,machin_bounds
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_strip_ellipsoid_offline'))
from verify_exact import ldlt


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):return json.loads(p.read_text())
def save(p,v):
    with p.open('x')as f:json.dump(v,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def parameter_groups(path):
    cases={}
    for row in csv.DictReader(path.open()):
        key=row['episode'],int(row['tick']);axes=cases.setdefault(key,[[]for _ in range(6)]);axis=int(row['axis']);q=np.zeros((6,6))
        for i in range(6):
            for j in range(i,6):q[i,j]=q[j,i]=float(row[f'Q{i}{j}'])
        leaf={k:float(row[k])for k in ['origin','first_time','reference','offset','amplitude','drift','frequency','radius','lo','hi','empty_y','empty_epsilon','empty_beta','empty_klo','empty_khi']}
        leaf.update(active=int(row['active']),index=int(row['leaf']),samples=int(row['samples']),harmonic=axis in [2,4,5],center=np.array([float(row['c'+str(i)])for i in range(6)]),shape=q,scale=np.array([float(row['scale'+str(i)])for i in range(6)]),first_body=np.array([float(row['p0'+a])for a in 'xyz']),first_velocity=np.array([float(row['v0'+a])for a in 'xyz']),empty_a=np.array([float(row['empty_a'+str(i)])for i in range(6)]))
        assert np.isfinite(q).all()and np.isfinite(leaf['center']).all();axes[axis].append(leaf)
    return cases
def predictions(path):
    episode=None;rows=[]
    with path.open()as stream:
        header=next(stream).strip().split(',');assert len(header)==80
        for line in stream:
            parts=line.strip().split(',');assert len(parts)==80
            if episode is not None and parts[0]!=episode:yield episode,np.stack(rows);rows=[]
            episode=parts[0];rows.append(np.fromstring(','.join(parts[1:]),sep=','))
    if rows:yield episode,np.stack(rows)
def empty_certificate(leaf):
    q=[[F(x)for x in row]for row in leaf['shape']];c=list(map(F,leaf['center']));a=list(map(F,leaf['empty_a']));beta=F(leaf['empty_beta']);y=F(leaf['empty_y']);epsilon=F(leaf['empty_epsilon'])
    s=sum((a[i]*q[i][j]*a[j]for i in range(6)for j in range(6)),F(0));d=y-sum((a[i]*c[i]for i in range(6)),F(0));k=1+beta*epsilon**2-beta*d*d/(1+beta*s)
    assert beta>0 and F(leaf['empty_klo'])<=k<=F(leaf['empty_khi'])<0
def mean_rows(s,w,harmonic):
    s=np.asarray(s);out=np.zeros((len(s),3,6));out[:,0,0]=1.;out[:,0,1]=s;out[:,1,1]=1.
    if harmonic:
        sn=np.sin(w*s);cs=np.cos(w*s);out[:,0,2:]=np.array([sn,cs-1,s*cs,-s*sn]).T
        out[:,1,2:]=np.array([w*cs,-w*sn,cs-w*s*sn,-sn-w*s*cs]).T
        out[:,2,2:]=np.array([-w*w*sn,-w*w*cs,-2*w*sn-w*w*s*cs,-2*w*cs+w*w*s*sn]).T
    return out
def geometry(mean,record,raw,first_body,first_velocity,first_time):
    origin=record[:,1];tau=record[:,2];t=(origin+tau)-first_time;n=len(record);body=np.array([[float(raw[int(tick)]['uav_p'+a])for a in 'xyz']for tick in record[:,0]]);velocity=np.array([[float(raw[int(tick)]['uav_v'+a])for a in 'xyz']for tick in record[:,0]])
    expected_p=mean[:,:3,0]+first_body+t[:,None]*first_velocity-body-tau[:,None]*velocity;expected_v=mean[:,:3,1]+first_velocity-velocity
    psi,r,p=mean[:,3:,0].T;yd,rd,pd=mean[:,3:,1].T;ydd,rdd,pdd=mean[:,3:,2].T
    sy,cy,sr,cr,sp,cp=np.sin(psi),np.cos(psi),np.sin(r),np.cos(r),np.sin(p),np.cos(p)
    rz=np.zeros((n,3,3));rz[:,0,0]=rz[:,1,1]=cy;rz[:,0,1]=-sy;rz[:,1,0]=sy;rz[:,2,2]=1
    rx=np.zeros_like(rz);rx[:,0,0]=1;rx[:,1,1]=rx[:,2,2]=cr;rx[:,1,2]=-sr;rx[:,2,1]=sr
    ry=np.zeros_like(rz);ry[:,0,0]=ry[:,2,2]=cp;ry[:,0,2]=sp;ry[:,2,0]=-sp;ry[:,1,1]=1
    rotation=np.diag([1.,-1.,-1.])@rz@rx@ry;actual=Rotation.from_quat(np.roll(record[:,4+63:4+67],-1,axis=1)).as_matrix()
    v1=np.column_stack((cy,sy,np.zeros(n)));v2=np.column_stack((-sy*cr,cy*cr,sr));dv1=np.column_stack((-sy*yd,cy*yd,np.zeros(n)));dv2=np.column_stack((-cy*yd*cr+sy*sr*rd,-sy*yd*cr-cy*sr*rd,cr*rd))
    omega=v1*rd[:,None]+v2*pd[:,None];omega[:,2]+=yd;omega*=np.array([1.,-1.,-1.])
    alpha=v1*rdd[:,None]+dv1*rd[:,None]+v2*pdd[:,None]+dv2*pd[:,None];alpha[:,2]+=ydd;alpha*=np.array([1.,-1.,-1.])
    diffs=[np.max(abs(expected_p-record[:,4+54:4+57])),np.max(abs(expected_v-record[:,4+57:4+60])),np.max(abs(mean[:,:3,2]-record[:,4+60:4+63])),np.max(abs(rotation-actual)),np.max(abs(omega-record[:,4+67:4+70])),np.max(abs(alpha-record[:,4+70:4+73]))]
    motion=(np.linalg.norm(mean[:,:3,1]+first_velocity,axis=1)<=2)&(np.linalg.norm(mean[:,:3,2],axis=1)<=5)&(np.linalg.norm(omega,axis=1)<=3)&(np.linalg.norm(alpha,axis=1)<=1)&(abs(r)<=.35)&(abs(p)<=.35)
    assert np.array_equal(motion,record[:,3].astype(bool));return max(map(float,diffs))
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();run=args.run.resolve();root=run.parents[1]
    protocol=load(run/'independent_protocol_before_execution.json')
    for name,value in protocol['sha256'].items():assert sha(root/name)==value
    for name,value in load(run/'original_output_freeze.json')['sha256'].items():assert sha(run/name)==value
    pi_lo,pi_hi=machin_bounds();lo=F(float.fromhex('0x1.921fb54442d18p+0'));hi=F(math.nextafter(float(lo),math.inf));assert lo<pi_lo/2<pi_hi/2<hi
    parameters=parameter_groups(run/'development_prefixes/parameters.csv');assert len(parameters)==20
    observations={};input_counts={};generation_counts={};frames=0
    for row in csv.DictReader((run/'inputs/observations.csv').open()):observations.setdefault(row['episode'],{})[int(row['tick'])]=row
    for mode in ['development_prefixes','development_stream']:
        histories={};generations={};last={}
        for row in csv.DictReader((run/mode/'journal.csv').open()):
            ep=row['episode'];raw=observations[ep][int(row['tick'])];history=histories.setdefault(ep,[0]*6);gen=generations.setdefault(ep,0);available=int(raw['available']);assert int(row['available'])==available
            if available:
                now=float(raw['time_s']);reset=ep in last and 4*(now-last[ep])+.020>=math.pi
                if reset:history[3]=0;gen+=1
                for j in range(6):history[j]+=1
                assert int(row['status'])==(1 if reset else 0);last[ep]=now;generations[ep]=gen
            else:assert row['status']=='-1'
            assert [int(row['samples'+str(j)])for j in range(6)]==history and int(row['generation'])==gen
            valid=min(history)>=20 and ep in last and float(row['origin'])-last[ep]<=1
            assert int(row['snapshot_valid'])==valid
            if mode=='development_stream':frames+=1;input_counts[(ep,int(row['tick']))]=history.copy();generation_counts[(ep,int(row['tick']))]=gen
    assert frames==3005
    max_bounds=max_mean=max_geometry=max_gap=0.;point_count=leaf_count=pruned=0;prefix_rows={}
    for episode,records in predictions(run/'development_prefixes/predictions.csv'):
        for tick in np.unique(records[:,0]).astype(int):
            record=records[records[:,0]==tick];axes=parameters[episode,tick];tau=record[:,2];native=record[:,4:4+18].reshape(-1,6,3);stored=record[:,4+18:4+54].reshape(-1,6,3,2)
            assert len(record)==201 and np.array_equal(tau,np.arange(201)/200.)
            for axis,leaves in enumerate(axes):
                assert len(leaves)==(128 if axis in [2,4,5]else 1)and [x['index']for x in leaves]==list(range(len(leaves)))
                assert leaves[0]['samples']==input_counts[episode,tick][axis]
                if len(leaves)==128:
                    assert leaves[0]['lo']==.1 and leaves[-1]['hi']==3.
                    for a,b in zip(leaves,leaves[1:]):assert a['hi']==b['lo']
                for leaf in leaves:
                    ldlt([[F(x)for x in row]for row in leaf['shape']],True);leaf_count+=1
                    if leaf['harmonic']:assert F(leaf['radius'])>=max(F(leaf['frequency'])-F(leaf['lo']),F(leaf['hi'])-F(leaf['frequency']))
                    if not leaf['active']:empty_certificate(leaf);pruned+=1
                calculated,_,active=query(leaves,float(record[0,1]),tau);difference=float(np.max(abs(calculated-stored[:,axis])));max_bounds=max(max_bounds,difference);assert difference<=2e-8
                at_first,leaf_first,_=query(leaves,float(record[0,1]),[.05]);target=float((at_first[0,0,0]/2+at_first[0,0,1]/2));widths=(leaf_first[0].hi-leaf_first[0].lo).ravel();errors=[]
                for leaf in active:
                    coefficient=leaf['scale']*leaf['center'];coefficient=coefficient.copy()
                    if leaf['harmonic']:coefficient[4:6]*=leaf['radius']
                    g=mean_rows((record[:,1]+tau)-leaf['reference'],leaf['frequency'],leaf['harmonic']);value=g@coefficient;value[:,0]+=leaf['offset']
                    first=mean_rows(np.array([(record[0,1]+.05)-leaf['reference']]),leaf['frequency'],leaf['harmonic'])[0,0]@coefficient+leaf['offset'];value[:,0]+=target-first
                    errors.append(float(np.max(abs(value-native[:,axis]))))
                best=int(np.argmin(errors));max_mean=max(max_mean,errors[best]);assert errors[best]<=2e-9 and widths[best]<=widths.min()+2e-8
            calculated_gap=gap(native,stored);difference=float(np.max(abs(calculated_gap-record[:,4+73])));max_gap=max(max_gap,difference);assert difference<=2e-8
            assert np.array_equal(record[:,4+74].astype(bool),record[:,4+73]<.005)
            diff=geometry(native,record,observations[episode],axes[0][0]['first_body'],axes[0][0]['first_velocity'],axes[0][0]['first_time']);max_geometry=max(max_geometry,diff);assert diff<=2e-9
            for row in record:prefix_rows[episode,tick,float(row[2])]=row
            point_count+=len(record);print(json.dumps({'checked_case':episode+'_'+str(tick),'points':point_count,'max_bound_difference':max_bounds}),flush=True)
    stream_count=0;overlaps=0
    for episode,record in predictions(run/'development_stream/predictions.csv'):
        native=record[:,4:4+18].reshape(-1,6,3);stored=record[:,4+18:4+54].reshape(-1,6,3,2);first=parameters[episode,100][0][0]
        diff=geometry(native,record,observations[episode],first['first_body'],first['first_velocity'],first['first_time']);max_geometry=max(max_geometry,diff);assert diff<=2e-9
        calculated=gap(native,stored);difference=float(np.max(abs(calculated-record[:,4+73])));max_gap=max(max_gap,difference);assert difference<=2e-8
        assert np.array_equal(record[:,4+74].astype(bool),record[:,4+73]<.005)
        for row in record:
            key=episode,int(row[0]),float(row[2])
            if key in prefix_rows:assert np.array_equal(row,prefix_rows[key]);overlaps+=1
        stream_count+=len(record);print(json.dumps({'stream_episode':episode,'stream_points':stream_count}),flush=True)
    assert point_count==4020 and stream_count==50946 and overlaps==420
    result=dict(pass_=True,GT_read=False,input_frames=frames,full_parameter_cases=20,parameter_leaves=leaf_count,exact_empty_certificates=pruned,prefix_points=point_count,stream_points=stream_count,overlap_numeric_rows_identical=overlaps,maximum_bounds_difference=max_bounds,maximum_mean_difference=max_mean,maximum_relative_geometry_difference=max_geometry,maximum_gap_difference=max_gap,all_internal_update_matrices_replayed=False,scope='ALL_INPUT_TIMING_COUNTS_20_SNAPSHOT_SUPPORTS_ALL_EXPORTED_MEAN_GEOMETRY_NOT_FULL_FLOAT_PROGRAM_FORMAL',H_s=0,landing_success=None)
    save(args.output,result);print(json.dumps(result),flush=True)


if __name__=='__main__':main()

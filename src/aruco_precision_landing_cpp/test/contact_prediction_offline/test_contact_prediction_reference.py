"""Independent prediction mapping/time contract; explicit synthetic fixtures, read-only history."""
import argparse
import copy
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import time
import numpy as np

OLD_REFERENCE = Path(__file__).resolve().parents[1]/'contact_uncertainty_offline/test_contact_uncertainty_reference.py'
spec = importlib.util.spec_from_file_location('independent_point_formula', OLD_REFERENCE)
point = importlib.util.module_from_spec(spec)
spec.loader.exec_module(point)
MAX_MAPPING = 0.0


def case(row, nodes=None, index=1, origin=1000.0, frame=1, bounds=None, tau=None):
    if nodes is None:nodes = [row[18:37].copy() for _ in range(3)]
    if tau is None:tau = [0., .5, 1.] if len(nodes) == 3 else [.05*k for k in range(len(nodes))]
    b = np.zeros(4) if bounds is None else np.array(bounds, dtype=float)
    points = []
    for t, d in zip(tau, nodes):
        # packet angular velocity is NED; existing independent node is deck coordinates.
        wn = point.rotate(d[6:10])@d[10:13]
        points.append(np.r_[t, d[:6], np.zeros(3), d[6:10], wn, np.zeros(3), b, 15])
    return {'purpose':0, 'frame':frame, 'channels':[(1,1.)]*4, 'epoch':7,'sequence':1,
            'ingest_now':origin,'times':[origin]*4,'ages':[.25,.25],
            'frozen':np.array([.7,-.4,.2,.001]),'motion':[5,2,3,1],
            'valid':1,'tail':0,'artifact':'KNOWN_SYNTHETIC_DEVELOPMENT', 'sha':'a'*64,
            'points':points,'use':[index,origin,origin+tau[index],origin+tau[index],origin+tau[index],0.,0.],
            'row':np.array(row,dtype=float)}


def stream(c):
    tokens = [c['purpose'],c['frame']]
    for scope,h in c['channels']:tokens += [scope,h]
    tokens += [c['epoch'],c['sequence'],c['ingest_now'],*c['times'],*c['ages'],
               *c['frozen'],*c['motion'],c['valid'],c['tail'],c['artifact'],c['sha'],len(c['points'])]
    for p in c['points']:tokens += list(p)
    tokens += [*c['use'],*c['row']]
    return ' '.join(str(v) if isinstance(v,(str,int,np.integer)) else format(float(v),'.17g') for v in tokens)


def expected(c):
    row = c['row'].copy(); d = c['points'][int(c['use'][0])]; b = d[20:24].copy()
    row[18:21] = d[1:4]+(c['frozen'][:3] if c['frame']==2 else 0)
    if c['frame']==2:b[0] += c['frozen'][3]
    row[21:24] = d[4:7]; row[24:28] = d[10:14]
    row[28:31] = point.rotate(d[10:14]).T@d[14:17]; row[31:37] = 0
    b[3] += 2*math.sin(b[2]/2)*np.linalg.norm(d[14:17]); row[74:78] = b
    anchor = c['times'][1]+d[0]; _,_,execution,begin,end,clock,contact = c['use']
    row[81] = max(abs(begin-anchor),abs(end-anchor))+clock+contact+abs(execution-anchor)
    row[86:90] = c['motion']
    return row


def run(executable, cases):
    payload = '\n'.join(stream(c) for c in cases)+'\n'; t = time.monotonic()
    proc = subprocess.run([str(executable)],input=payload,text=True,capture_output=True,check=True)
    elapsed = time.monotonic()-t
    lines = proc.stdout.splitlines(); assert len(lines)==len(cases), (len(lines),len(cases))
    records = []
    for index,(c,line) in enumerate(zip(cases,lines)):
        values = np.fromstring(line,sep=' '); assert len(values) in [3,191],(index,line[:200])
        assert values[2]==0, 'runtime must never qualify'
        records.append(values)
    return records,elapsed,hashlib.sha256(payload.encode()).hexdigest()


def compare(c, values, tag):
    global MAX_MAPPING
    assert np.array_equal(values[:3],[0,0,0]), (tag,values[:3])
    assert len(values)==191
    mapped, margins = values[3:93],values[93:]
    ref = expected(c); error = np.abs(mapped-ref)
    MAX_MAPPING = max(MAX_MAPPING,float(error.max()))
    assert np.all(error <= 1e-9+2e-12*np.abs(ref)),(tag,'mapping',float(error.max()))
    point.compare(margins,point.reference(ref),tag)
    return mapped,margins


def development(executable):
    rng = np.random.default_rng(2026101102); cases = []
    p = np.r_[1.5,9.81,.025,.03,.045,0,0,0,.02,-.01,.03,0,0,.227,0,0,0,
              -.125,-.132,.227,.125,-.132,.227,-.125,.132,.227,.125,.132,.227,1.2,1.2,.15,.0001]
    for k in range(240):
        x = np.r_[rng.uniform(-.3,.3,3),rng.uniform(-.4,.4,3),point.axis_quaternion(point.ball(rng,.5))]
        u = np.r_[rng.uniform(1,29),rng.uniform(-.5,.5,3)]; a = u+np.r_[rng.uniform(-2,2),rng.uniform(-.1,.1,3)]
        d = np.r_[rng.uniform(-.2,.2,3),rng.uniform(-.3,.3,3),
                  point.multiply(np.array([0.,1.,0.,0.]),point.axis_quaternion(point.ball(rng,.4))),
                  rng.uniform(-.4,.4,3),np.zeros(6)]
        b = rng.uniform(0,.01,4); b[2] = math.pi*(k+1)/240 if k%4==0 else b[2]
        row = np.r_[x,u,a,d,p,rng.uniform(0,.01,8),.05,.03,.004,0,5,20,3,4,5,2,3,1]
        c = case(row,frame=1+k%2,bounds=b); anchor=c['use'][2]
        c['use'][3:]=[anchor-.01,anchor+.02,.002,.003]; cases.append(c)
    values,elapsed,sha = run(executable,cases); dominance=0
    for k,(c,v) in enumerate(zip(cases,values)):
        mapped,m = compare(c,v,('development',k))
        for _ in range(30):
            # Joint sample from raw orientation/NED omega/frozen-origin balls before converting.
            source = c['points'][1]; error=source[20:24]
            q = point.multiply(source[10:14],point.axis_quaternion(point.ball(rng,error[2])))
            omega_n = source[14:17]+point.ball(rng,error[3]); actual=point.rotate(q).T@omega_n
            assert np.linalg.norm(actual-mapped[28:31]) <= mapped[77]+1e-10
            omega_position=source[1:4]+point.ball(rng,error[0])
            if c['frame']==2:omega_position += c['frozen'][:3]+point.ball(rng,c['frozen'][3])
            assert np.linalg.norm(omega_position-mapped[18:21]) <= mapped[74]+1e-10
            # Independent full expanded contact-set domination is pointwise, not probability.
            pp,tt,_=point.nominal(point.perturb(mapped,rng))
            assert np.all(m[1:82] <= np.r_[pp,tt]+1e-10)
            dominance += 1
    mono=[]
    for original in cases[:20]:
        for channel in range(6):
            for level in range(6):
                c=copy.deepcopy(original);c['frame']=1;c['points'][1][20:24]=0;c['row'][70:82]=0
                c['use'][3:]=[c['use'][2],c['use'][2],0,0]
                if channel<4:c['points'][1][20+channel]=level*.001
                else:c['use'][channel+1]=level*.001
                mono.append(c)
    mv,_,_=run(executable,mono)
    for k,(c,v) in enumerate(zip(mono,mv)):
        _,m=compare(c,v,('monotone',k))
        if k%6:assert np.all(m[1:82] <= mv[k-1][94:175]+1e-14)
    bad=[]; statuses=[]
    for channel in range(4):
        c=copy.deepcopy(cases[0]);c['channels'][channel]=(1,0);bad.append(c);statuses.append((7,1))
        c=copy.deepcopy(cases[0]);c['channels'][channel]=(2,1);bad.append(c);statuses.append((8,1))
        c=copy.deepcopy(cases[0]);c['channels'][channel]=(1,.5);bad.append(c);statuses.append((0,9))
    for frame in [1,2]:
        c=copy.deepcopy(cases[0]);c['frame']=frame;c['purpose']=1;bad.append(c);statuses.append((8,1))
        c=copy.deepcopy(cases[0]);c['frame']=frame;c['use'][3]=999.99;bad.append(c);statuses.append((0,2))
        c=copy.deepcopy(cases[0]);c['frame']=frame;c['tail']=1;bad.append(c);statuses.append((6,1))
    bv,_,_=run(executable,bad)
    for k,(v,expected_status) in enumerate(zip(bv,statuses)):
        assert len(v)==3 and tuple(v[:2])==expected_status,(k,v,expected_status)
    return {'pass':True,'scope':'development deterministic fixtures; no calibration/heldout/runtime probability',
            'seed':2026101102,'mapped_reference_means':len(cases),'joint_raw_and_expanded_set_samples':dominance,
            'monotonic_rows':len(mono),'independent_rejection_rows':len(bad),
            'maximum_mapping_abs_difference':MAX_MAPPING,'maximum_formula_abs_difference':point.MAX_ERROR,
            'input_stream_sha256':sha,'probe_batch_elapsed_s':elapsed}


def integration(executable,directory):
    scenes=['SYN_STATIC','SYN_TRANSLATION','SYN_HEAVE','SYN_ROLLPITCH','SYN_COMBINED','SYN_INFEASIBLE','A-FULL','A-CP','A-PRED','A-ATT']
    small=np.r_[np.full(8,.0001),.001,.001,.0001,0];cases=[];records=[];hashes={}
    def remember(f):hashes[str(f)]=hashlib.sha256(f.read_bytes()).hexdigest()
    def register(row,scene,kind,t,terminal,nodes=None,index=0,origin=None,sha=None,tau=None):
        start=len(cases)
        for error in [np.zeros(12),small,small*100]:
            full=np.r_[row,error,5,20,3,4,5,2,3,1];full[81]=0
            c=case(full,nodes=nodes if nodes is not None else [row[18:37]],index=index,
                   origin=t if origin is None else origin,bounds=error[4:8],tau=tau)
            if nodes is not None:c['use'][2:5]=[t,t,t]
            c['artifact']='KNOWN_SYNTHETIC_HISTORY';c['sha']=sha
            cases.append(c)
        records.append({'scene':scene,'kind':kind,'time':t,'terminal_required':terminal,'row_start':start})
    for scene in scenes:
        base=directory/scene;file=base/'episode.json';remember(file);episode=json.loads(file.read_text());physical=None
        resultfiles=sorted(base.glob('request_*/result.json'),key=lambda f:int(f.parent.name.split('_')[-1]))
        if not resultfiles:
            template=directory/'SYN_STATIC/request_0/request.json';remember(template)
            physical=np.array(json.loads(template.read_text())['request']['physical33'])
            records.append({'scene':scene,'kind':'infeasibility_certificate','new_commands':0})
        for resultfile in resultfiles:
            reqfile=resultfile.parent/'request.json';remember(reqfile);remember(resultfile)
            req=json.loads(reqfile.read_text())['request'];result=json.loads(resultfile.read_text());physical=np.array(req['physical33'])
            assert req['known_synthetic'];candidate=result['candidate']
            if candidate is None:
                records.append({'scene':scene,'kind':'failed_no_candidate','time':req['request_time_s'],'semantic':result['semantic']});continue
            n=req['active_steps'];assert len(candidate['z'])==n+1 and len(candidate['u'])==n
            assert candidate.get('active_steps',20)==n
            nodes=[np.array(d) for d in req['deck_nodes'][:n+1]]
            tau=np.array(req['node_times_s'])-req['node_times_s'][0]
            assert len(tau)==n+1 and tau[0]==0
            for k in range(n+1):
                z=np.array(candidate['z'][k]);u=np.array(candidate['u'][min(k,n-1)])
                register(np.r_[z[:10],u,z[10:14],nodes[k],physical],scene,'candidate_node',req['epoch_origin_s']+req['node_times_s'][k],k==n,
                         nodes,k,req['request_time_s'],hashes[str(reqfile)],tau=tau)
        for k,sample in enumerate(episode['samples']):
            state=sample['state'];x=np.r_[state['p'],state['v'],state['q_wxyz']]
            d=point.synthetic_deck(episode['synthetic_config'],sample['time']);row=np.r_[x,sample['u'],sample['a'],d,physical]
            pp,tt,_=point.nominal(row)
            assert np.max(np.abs(pp-np.array(sample['evaluation']['path39'])))<1e-9
            assert np.max(np.abs(tt-np.array(sample['evaluation']['terminal42'])))<1e-9
            register(row,scene,'actual_sample',1000+sample['time'],episode['success'] and k==len(episode['samples'])-1,sha=hashes[str(file)])
    values,elapsed,sha=run(executable,cases)
    for record in records:
        if 'row_start' not in record:continue
        start=record.pop('row_start');group=values[start:start+3]
        if any(len(v)==3 for v in group):
            assert all(len(v)==3 for v in group), 'unexpected partial set rejection'
            if record['scene']=='SYN_INFEASIBLE':
                assert all(tuple(v[:2])==(2,1) for v in group)
                for c in cases[start:start+3]:assert np.linalg.norm(c['points'][0][4:7])>c['motion'][0]
                record['rejection']='Original 25m/s deck exceeds 5m/s motion envelope'
            else:
                assert record['kind']=='candidate_node' and all(tuple(v[:2])==(0,9) for v in group), (record,group)
                residuals=[]
                for c in cases[start:start+3]:
                    lower=c['use'][3]-c['times'][1]-sum(c['use'][5:7])
                    upper=c['use'][4]-c['times'][1]+sum(c['use'][5:7])
                    h=min(c['points'][-1][0],*(h for _,h in c['channels']))
                    assert lower<0 or upper>h, 'unregistered horizon refusal'
                    residuals.append(float(upper-h))
                record['rejection']='Strict full uncertain interval outside declared coverage; no positive H tolerance'
                record['upper_minus_horizon_zero_small_large_s']=residuals
            record['pointwise_pass_zero_small_large']=[False]*3;continue
        for i,v in enumerate(group):compare(cases[start+i],v,('history',start+i))
        m=np.array([v[93:] for v in group]);assert np.all(m[1,1:82]<=m[0,1:82]+1e-14) and np.all(m[2,1:82]<=m[1,1:82]+1e-14)
        end=82 if record['terminal_required'] else 40
        decision=[bool(np.all(v[1:end]>1e-9+2e-12*np.abs(v[1:end]))) for v in m]
        assert not(decision[1] and not decision[0]) and not(decision[2] and not decision[1])
        record['pointwise_pass_zero_small_large']=decision
        record['minimum_path_zero_small_large']=[float(v[1:40].min()) for v in m]
        record['minimum_terminal_zero_small_large']=[float(v[40:82].min()) for v in m]
    summaries={}
    for scene in scenes:
        records_scene=[r for r in records if r['scene']==scene and 'pointwise_pass_zero_small_large' in r]
        summaries[scene]={'point_records':len(records_scene),
            'candidate_nodes':sum(r['kind']=='candidate_node' for r in records_scene),
            'actual_samples':sum(r['kind']=='actual_sample' for r in records_scene),
            'strict_time_or_input_rejected_points':sum('rejection' in r for r in records_scene),
            'all_actual_path_and_actual_final_terminal':[all(r['pointwise_pass_zero_small_large'][i] for r in records_scene if r['kind']=='actual_sample') for i in range(3)],
            'rejected_points_zero_small_large':[sum(not r['pointwise_pass_zero_small_large'][i] for r in records_scene) for i in range(3)]}
    return {'pass':True,'scope':'read-only whole packet source gate plus pointwise history audit; no continuous window/COMMIT',
            'source_evidence_sha256':hashes,'distinct_records':len(records),'probe_rows':len(cases),
            'maximum_mapping_abs_difference':MAX_MAPPING,'maximum_formula_abs_difference':point.MAX_ERROR,
            'input_stream_sha256':sha,'probe_batch_elapsed_s':elapsed,'scenes':summaries,'decisions':records,
            'metadata_origin':'Explicit newly constructed known-synthetic offline packet; not measured production timestamps/calibration.',
            'new_solves':0,'new_commands':0,'new_plant_advances':0}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--probe',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--evidence',type=Path)
    args=parser.parse_args();assert not args.output.exists(),'exclusive evidence output already exists'
    result=integration(args.probe,args.evidence) if args.evidence else development(args.probe)
    result['source_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    result['point_reference_sha256']=hashlib.sha256(OLD_REFERENCE.read_bytes()).hexdigest()
    with args.output.open('x') as file:json.dump(result,file,indent=2,allow_nan=False);file.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ['source_evidence_sha256','decisions']},indent=2))


if __name__=='__main__':main()

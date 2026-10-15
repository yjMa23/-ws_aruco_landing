"""Independent prospective control rollout: explicit synthetic forecasts, no actual future states."""
import argparse,copy,hashlib,importlib.util,json,math,subprocess,time
from decimal import Decimal,localcontext
from pathlib import Path
import numpy as np
BASIS_PATH=Path(__file__).resolve().parents[1]/'contact_approach_offline/test_contact_approach_reference.py'
spec=importlib.util.spec_from_file_location('continuous_independent',BASIS_PATH)
coverage=importlib.util.module_from_spec(spec);spec.loader.exec_module(coverage)
basis=coverage.basis;point=coverage.point
MAX_MEAN_ERROR=0.;MAX_RADIUS_ERROR=0.;DECIMAL_RADII=0;NUMERICAL_EXACT_CHECKS=0;MAX_EXACT_ERROR=np.zeros(3)


def serialize(r):
    p=r['packet'];seed=copy.copy(p);seed['use']=[0]*7;seed['row']=np.zeros(90)
    tokens=basis.stream(seed).split()[:-97];initial=r['initial']
    values=[*initial['use'],*initial['row'],len(r['holds'])]
    for h in r['holds']:values.extend(h)
    values.append(len(r['points']))
    for t,k in r['points']:values.extend([t,k])
    values.append(r['terminal_begin']);return ' '.join(tokens+[format(float(v),'.17g') for v in values])


def run(executable,requests):
    payload='\n'.join(serialize(r) for r in requests)+'\n';start=time.monotonic()
    proc=subprocess.run([str(executable)],input=payload,text=True,capture_output=True,check=True)
    lines=proc.stdout.splitlines();assert len(lines)==len(requests)
    rows=[np.fromstring(line,sep=' ') for line in lines]
    for k,v in enumerate(rows):
        assert len(v)>=7 and np.array_equal(v[4:6],[0,0]),(k,v[:7])
        assert len(v)==(88+61*int(v[6]) if v[1] else 7),(k,len(v),v[:7])
    return rows,time.monotonic()-start,hashlib.sha256(payload.encode()).hexdigest()


def rollout(r):
    initial=r['initial'];row=initial['row'].copy();state=row[:10].copy();error=row[70:74].copy()
    previous=row[14:18].copy();pe=row[79:81].copy();hold=0;start=initial['use'][2]
    plan={'packet':r['packet'],'now':initial['use'][1],'begin':start,'end':r['holds'][-1][0],
          'entry':previous.copy(),'entry_error':pe.copy(),'cells':[]}
    for (a,k),(b,j) in zip(r['points'],r['points'][1:]):
        h=r['holds'][hold];control=np.array(h[1:5]);thrust,rate=h[5:7];dt=b-a
        left=row.copy();left[:10]=state;left[10:14]=control;left[14:18]=previous;error[3]=rate;left[70:74]=error;left[78:81]=[thrust,*pe]
        next_state=coverage.rk4(state,control,row[37:70],dt)
        theta=min(math.pi,error[2]+rate*dt+1e-10);acc=thrust/row[37]+(abs(control[0])+thrust)/row[37]*min(2,theta)
        next_error=np.array([error[0]+error[1]*dt+acc*dt*dt/2+1e-10,error[1]+acc*dt+1e-10,theta,rate])
        right=left.copy();right[:10]=next_state;right[70:74]=next_error
        lu=coverage.use(k,plan['now'],a,left,*initial['use'][5:]);ru=coverage.use(j,plan['now'],b,right,*initial['use'][5:])
        plan['cells'].append({'hold':hold+1,'left':lu,'right':ru});state=next_state;error=next_error
        if b==h[0] and hold+1<len(r['holds']):previous=control;pe=np.array([thrust,rate]);hold+=1
    plan['terminal']=copy.deepcopy(plan['cells'][-1]['right']);plan['terminal']['use'][3]=r['terminal_begin'];return plan


def compare(r,value,tag):
    global MAX_MEAN_ERROR,MAX_RADIUS_ERROR,DECIMAL_RADII,NUMERICAL_EXACT_CHECKS,MAX_EXACT_ERROR
    assert value[0]==0 and value[1]==1,(tag,value[:7]);n=int(value[6]);assert n==len(r['points'])-1
    blocks=value[88:].reshape(n,61);flat=np.r_[value[:88],blocks[:,:47].ravel()]
    plan=rollout(r);coverage.compare(plan,flat,tag)
    means=np.array([c['right']['row'][:10] for c in plan['cells']]);radii=np.array([c['right']['row'][70:74] for c in plan['cells']])
    error=np.abs(blocks[:,47:57]-means);MAX_MEAN_ERROR=max(MAX_MEAN_ERROR,float(error.max()));assert np.all(error<=1e-10),(tag,'mean',float(error.max()))
    error=np.abs(blocks[:,57:61]-radii);MAX_RADIUS_ERROR=max(MAX_RADIUS_ERROR,float(error.max()));assert np.all(error<=1e-9+2e-12*np.abs(radii)),(tag,'radius')
    d=lambda x:Decimal.from_float(float(x))
    actual_mean=r['initial']['row'][:10].copy();old_radius=r['initial']['row'][70:74].copy();numeric_radius=np.zeros(3)
    for k,(cell,block) in enumerate(zip(plan['cells'],blocks)):
        dt=cell['right']['use'][2]-cell['left']['use'][2];u=cell['left']['row'][10:14];mass=r['initial']['row'][37]
        with localcontext() as ctx:
            ctx.prec=90;t=d(cell['right']['use'][2])-d(cell['left']['use'][2]);rt=d(cell['left']['row'][78]);rw=d(u[0]);rate=d(block[60]);theta=d(block[59])
            theta_needed=min(d(math.pi),d(old_radius[2])+rate*t+d(1e-10));assert theta>=theta_needed,(tag,k,'outward theta')
            accel=rt/d(mass)+(abs(rw)+rt)/d(mass)*min(Decimal(2),theta)
            assert d(block[57])>=d(old_radius[0])+d(old_radius[1])*t+accel*t*t/2+d(1e-10),(tag,k,'outward position')
            assert d(block[58])>=d(old_radius[1])+accel*t+d(1e-10),(tag,k,'outward velocity');DECIMAL_RADII+=1
        # Zero-error arithmetic tube: same recurrence, only per-step numerical allowance; do not retune if exceeded.
        numeric_radius[2]+=1e-10;acc=(abs(u[0])/mass)*min(2,numeric_radius[2])
        numeric_radius[0]+=numeric_radius[1]*dt+acc*dt*dt/2+1e-10;numeric_radius[1]+=acc*dt+1e-10
        actual_mean=coverage.exact(actual_mean,u,r['initial']['row'][37:70],dt)
        q=point.multiply(actual_mean[6:10]*[1,-1,-1,-1],block[53:57]);difference=np.array([np.linalg.norm(actual_mean[:3]-block[47:50]),np.linalg.norm(actual_mean[3:6]-block[50:53]),2*math.atan2(np.linalg.norm(q[1:]),abs(q[0]))])
        assert np.all(difference<=numeric_radius),(tag,k,'independent analytic mean beyond registered numerical ball',difference,numeric_radius)
        MAX_EXACT_ERROR=np.maximum(MAX_EXACT_ERROR,difference);NUMERICAL_EXACT_CHECKS+=1;old_radius=block[57:61].copy()
    return plan,blocks


def development_request(rng,full=False,phase=False):
    p=coverage.development_case(rng,False);initial=copy.deepcopy(p['cells'][0]['left']);row=initial['row'];now=initial['use'][1]
    row[70:73]=[.0001,.0001,.0001];row[79:81]=[.001,.0001]
    if not full:
        times=[c['left']['use'][2] for c in p['cells']]+[p['cells'][-1]['right']['use'][2]]
        holds=[[times[1],*row[10:14],.001,.0001],[times[-1],*(row[10:14]+[.05,.01,0,0]),.0015,.0002]]
        points=[(t,k+1) for k,t in enumerate(times)];packet=p['packet']
    else:
        row[:10]=np.r_[.02,-.01,-.202,0,0,0,1,0,0,0];row[10:14]=[14.715,0,0,0];row[14:18]=row[10:14]
        times=[now+.005*k for k in range(201)];d0=row[18:37].copy();d0[:6]=0;d0[6:10]=[0,1,0,0];d0[10:13]=0
        packet=basis.case(row,nodes=[d0.copy() for t in times],index=0,origin=now,bounds=row[74:78],tau=np.array(times)-now)
        packet['ingest_now']=now;initial['use'][0]=0;points=[(t,k) for k,t in enumerate(times)]
        holds=[[now+.05*(k+1),14.715+.02*math.sin(k),.001*math.sin(k),.001*math.cos(k),0,.001,.0001] for k in range(20)]
        row[18:37]=d0
    if phase:initial['use'][5:]=[.00001,.00002]
    return {'packet':packet,'initial':initial,'holds':holds,'points':points,'terminal_begin':times[-1]}


def joint_reference(r,plan,blocks,rng,repetitions):
    dominated=0
    for sample in range(repetitions):
        row=r['initial']['row'];state=row[:10].copy();state[:3]+=point.ball(rng,row[70]*.9);state[3:6]+=point.ball(rng,row[71]*.9)
        state[6:10]=point.multiply(state[6:10],point.axis_quaternion(point.ball(rng,row[72]*.9)))
        deck0=coverage.mapped(plan,plan['cells'][0]['left'])[18:37].copy();deck_error=row[74:78]
        dp=point.ball(rng,deck_error[0]*.25);dv=point.ball(rng,deck_error[1]*.25)
        dq=point.axis_quaternion(point.ball(rng,deck_error[2]*.25));dw=point.ball(rng,deck_error[3]*.25)
        deck_q=point.multiply(deck0[6:10],dq);omega=deck0[10:13]+dw;hold=0;current=None;previous_actual=row[14:18].copy()
        phase=rng.uniform(-sum(r['initial']['use'][5:]),sum(r['initial']['use'][5:]));start=r['points'][0][0]
        for k,(cell,block) in enumerate(zip(plan['cells'],blocks)):
            if cell['hold']!=hold:
                if current is not None:previous_actual=current.copy()
                hold=cell['hold'];h=r['holds'][hold-1];current=np.array(h[1:5]);current[0]+=rng.uniform(-h[5],h[5]);current[1:]+=point.ball(rng,h[6]*.9)
            dt=cell['right']['use'][2]-cell['left']['use'][2];state=coverage.exact(state,current,row[37:70],dt)
            mean=block[47:57];radius=block[57:61];turn=point.multiply(mean[6:10]*[1,-1,-1,-1],state[6:10])
            delta=[np.linalg.norm(state[:3]-mean[:3]),np.linalg.norm(state[3:6]-mean[3:6]),2*math.atan2(np.linalg.norm(turn[1:]),abs(turn[0]))]
            assert np.all(np.array(delta)<=radius[:3]+1e-10),(sample,k,'propagated joint UAV draw not enclosed')
            elapsed=cell['right']['use'][2]-start+phase;deck=deck0.copy();deck[:3]=deck0[:3]+deck0[3:6]*elapsed+dp+dv*elapsed;deck[3:6]+=dv
            deck[6:10]=point.multiply(deck_q,point.axis_quaternion(omega*elapsed));deck[10:13]=omega
            nominal=np.r_[state,current,previous_actual,deck,row[37:70]];path,_,_=point.nominal(nominal)
            assert np.all(block[:39]<=path+1e-10),(sample,k,'continuous cell bound not dominated at joint endpoint');dominated+=1
    return dominated


def development(executable):
    rng=np.random.default_rng(2026101104);requests=[development_request(rng,k>=80,k<80 and k%10==0) for k in range(100)]
    values,elapsed,sha=run(executable,requests);joint=0
    for k,(r,v) in enumerate(zip(requests,values)):
        p,b=compare(r,v,('development',k));joint+=joint_reference(r,p,b,rng,8 if k<80 else 2)
    mono=[]
    for original in requests[:10]:
        for channel in range(5):
            for level in range(6):
                r=copy.deepcopy(original);inc=level*.0001
                if channel<3:r['initial']['row'][70+channel]+=inc
                else:
                    for h in r['holds']:h[5+channel-3]+=inc
                mono.append(r)
    mv,_,_=run(executable,mono)
    for k,(r,v) in enumerate(zip(mono,mv)):
        compare(r,v,('monotone',k))
        if k%6:assert np.all(v[7:88]<=mv[k-1][7:88]+1e-14) and not(v[2] and not mv[k-1][2]) and not(v[3] and not mv[k-1][3])
    bad=[]
    for label in ['empty','switch','index','terminal','H0','runtime','shortH','phase']:
        r=copy.deepcopy(requests[1])
        if label=='empty':r['holds']=[]
        if label=='switch':r['points'].pop(1)
        if label=='index':r['points'][-1]=(r['points'][-1][0],255)
        if label=='terminal':r['terminal_begin']=r['points'][0][0]
        if label=='H0':r['packet']['channels'][0]=(1,0)
        if label=='runtime':r['packet']['purpose']=1
        if label=='shortH':r['packet']['channels'][0]=(1,.13)
        if label=='phase':r['initial']['use'][5]=.2
        bad.append(r)
    bv,_,_=run(executable,bad)
    for k,v in enumerate(bv):assert len(v)==7 and np.array_equal(v[1:],[0]*6),(k,v)
    return {'pass':True,'scope':'Independent known-synthetic development rollout, not calibrated probability/real interface/formal proof',
        'seed':2026101104,'reference_requests':100,'full_second_requests':20,'joint_endpoint_draw_checks':joint,'monotonic_requests':300,'independent_rejections':8,
        'decimal_strict_radius_steps':DECIMAL_RADII,'decimal_strict_curvature_cells':coverage.DECIMAL_CELLS,'analytic_mean_steps':NUMERICAL_EXACT_CHECKS,
        'maximum_analytic_mean_error_p_v_theta':MAX_EXACT_ERROR.tolist(),'maximum_mean_abs_difference':MAX_MEAN_ERROR,'maximum_radius_abs_difference':MAX_RADIUS_ERROR,
        'maximum_margin_formula_abs_difference':coverage.MAX_ERROR,'probe_batch_elapsed_s':elapsed,'input_stream_sha256':sha}


def integration(executable,directory):
    requests=[];records=[];hashes={};originals={};small=np.r_[np.full(8,.0001),.001,.001,.0001,0]
    def remember(p):hashes[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
    for scene in ['SYN_STATIC','SYN_TRANSLATION','SYN_HEAVE','SYN_ROLLPITCH','SYN_COMBINED','SYN_INFEASIBLE','A-FULL','A-CP','A-PRED','A-ATT']:
        episodefile=directory/scene/'episode.json';remember(episodefile);episode=json.loads(episodefile.read_text());config=episode['synthetic_config']
        for rf in sorted((directory/scene).glob('request_*/result.json'),key=lambda f:int(f.parent.name.split('_')[-1])):
            qf=rf.parent/'request.json';remember(qf);remember(rf);q=json.loads(qf.read_text())['request'];result=json.loads(rf.read_text());candidate=result['candidate']
            if candidate is None:
                records.append({'scene':scene,'request':rf.parent.name,'kind':'original_failure_no_candidate_no_rollout','semantic':result['semantic'],'raw':result['raw'],'commands':0});continue
            assert result['semantic']=='VALIDATED_CANDIDATE' and result['raw']==0 and result['kkt_max']<=1e-7 and result['elapsed_s']<=1
            assert result['dynamics_defect']<=1e-8 and result['active_steps']==q['active_steps']
            n=q['active_steps'];assert candidate.get('active_steps',20)==n;p=np.array(q['physical33']);origin=q['request_time_s']
            old=np.array(candidate['z']);controls=np.array(candidate['u']);assert old.shape==(n+1,14) and controls.shape==(n,4)
            assert np.isfinite(old).all() and np.isfinite(controls).all() and math.isfinite(candidate['cost'])
            initial_defect=float(np.max(np.abs(old[0]-np.r_[q['x0'],q['previous_control']])))
            dynamic_defect=max(float(np.max(np.abs(coverage.rk4(old[k,:10],controls[k],p,.05)-old[k+1,:10]))) for k in range(n))
            history_defect=max(float(np.max(np.abs(old[k+1,10:14]-controls[k]))) for k in range(n))
            assert max(initial_defect,dynamic_defect,history_defect)<=1e-8,'original independent candidate dynamics/history gate'
            originals[(scene,rf.parent.name)]=old[:,:10]

            coarse=np.array(q['node_times_s'])+q['epoch_origin_s'];assert coarse[0]==origin and coarse[-1]==q['fixed_terminal_time_s']
            times=[float(a+(b-a)*j/10) for a,b in zip(coarse,coarse[1:]) for j in range(10)]+[float(coarse[-1])]
            nodes=[point.synthetic_deck(config,t-q['epoch_origin_s']) for t in times]
            original_difference=max(float(np.max(np.abs(nodes[10*k]-np.array(q['deck_nodes'][k])))) for k in range(n+1))
            for label,e in [('zero',np.zeros(12)),('small',small),('large',small*100)]:
                e=e.copy();initialrow=np.r_[q['x0'],candidate['u'][0],q['previous_control'],nodes[0],p,e,5,20,3,4,5,2,3,1]
                packet=basis.case(initialrow,nodes=nodes,index=0,origin=origin,bounds=e[4:8],tau=np.array(times)-origin);packet['sha']=hashes[str(qf)];packet['id']='DENSE_KNOWN_SYNTHETIC_WIRE_FORECAST';packet['epoch']=q['epoch'];packet['sequence']=q['request_sequence']
                for t,node,d in zip(times,packet['points'],nodes):
                    acceleration,alpha=coverage.deck_derivatives(config,t-q['epoch_origin_s'],d);node[7:10]=acceleration;node[17:20]=alpha
                initial=coverage.use(0,origin,origin,initialrow);holds=[[float(coarse[k+1]),*candidate['u'][k],float(e[8]),float(e[3])] for k in range(n)]
                r={'packet':packet,'initial':initial,'holds':holds,'points':[(t,k) for k,t in enumerate(times)],'terminal_begin':times[-1]}
                requests.append(r);records.append({'scene':scene,'request':rf.parent.name,'kind':'new_prospective_rollout','bound':label,'index':len(requests)-1,
                    'original_active_steps':n,'original_coarse_time_sha256':hashlib.sha256(np.array(q['node_times_s']).tobytes()).hexdigest(),
                    'original_forecast_boundary_max_abs_difference':original_difference,'new_source_origin':origin,'new_channel_H':1.,'original_controls_unchanged':True,
                    'new_source_epoch':q['epoch'],'new_source_sequence':q['request_sequence'],'new_guard_generation':1,
                    'independent_original_initial_dynamics_history_max_abs_difference':[initial_defect,dynamic_defect,history_defect],
                    'metadata':'New wire-consistent dense analytic known-synthetic forecast; original source/request/candidate frozen. Not actual future state.'})
    values,elapsed,sha=run(executable,requests)
    for record in records:
        if 'index' not in record:continue
        index=record.pop('index');r=requests[index];v=values[index];plan,blocks=compare(r,v,('history',record['scene'],record['request'],record['bound']))
        record.update({'valid':bool(v[1]),'path_feasible':bool(v[2]),'terminal_feasible':bool(v[3]),'cell_count':int(v[6]),'minimum_path_lower':float(v[7:46].min()),'minimum_terminal_lower':float(v[46:88].min()),
            'final_uav_ball_p_v_theta_omega':blocks[-1,57:61].tolist(),'input_source_packet_stream_sha256':hashlib.sha256(serialize(r).encode()).hexdigest()})
        old=originals[(record['scene'],record['request'])]
        means=np.vstack([r['initial']['row'][:10],blocks[:,47:57]])[::10]
        record['new_vs_original_coarse_mean_max_abs_difference']=float(np.max(np.abs(means-old)))
    previous=Path(__file__).resolve().parents[4]/'build/contact_approach_coverage_20261011/standalone_final/historical_integration.json';remember(previous);prior=json.loads(previous.read_text())
    assert prior['refused_plans']==471 and prior['original_strict_H_rejections_retained']==66
    summary={}
    for scene in sorted(set(r['scene'] for r in records)):
        rows=[r for r in records if r['scene']==scene and r['kind']=='new_prospective_rollout']
        summary[scene]={label:{'requests':sum(r['bound']==label for r in rows),'joint_positive':sum(r['bound']==label and r['path_feasible'] and r['terminal_feasible'] for r in rows)} for label in ['zero','small','large']}
    return {'pass':True,'scope':'New prospective known-synthetic numerical control witnesses, no new solve/command/plant/COMMIT or live prediction qualification',
        'requests':len(requests),'original_null_or_certificate':2,'decimal_strict_radius_steps':DECIMAL_RADII,'decimal_strict_curvature_cells':coverage.DECIMAL_CELLS,'analytic_mean_steps':NUMERICAL_EXACT_CHECKS,
        'maximum_analytic_mean_error_p_v_theta':MAX_EXACT_ERROR.tolist(),'maximum_mean_abs_difference':MAX_MEAN_ERROR,'maximum_radius_abs_difference':MAX_RADIUS_ERROR,
        'maximum_margin_formula_abs_difference':coverage.MAX_ERROR,'probe_batch_elapsed_s':elapsed,'input_stream_sha256':sha,'source_evidence_sha256':hashes,
        'scenes':summary,'decisions':records,'original_471_cell_refusals_retained':True,'original_66_H_refusals_retained':True,'new_solves':0,'new_commands':0,'new_plant_advances':0,
        'runtime_qualified':False,'formal_roundoff_qualified':False}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--probe',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--evidence',type=Path)
    args=parser.parse_args();assert not args.output.exists(),'exclusive output already exists'
    result=integration(args.probe,args.evidence) if args.evidence else development(args.probe)
    result['source_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest();result['independent_coverage_reference_sha256']=hashlib.sha256(BASIS_PATH.read_bytes()).hexdigest()
    with args.output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ['decisions','source_evidence_sha256']},indent=2))


if __name__=='__main__':main()

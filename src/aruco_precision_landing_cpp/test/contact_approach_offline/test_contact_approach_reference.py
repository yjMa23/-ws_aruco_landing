"""Independent continuous contact envelope reference. Explicit offline synthetic inputs only."""
import argparse
import copy
from decimal import Decimal, localcontext
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import subprocess
import time
import numpy as np

BASIS_PATH = Path(__file__).resolve().parents[1]/'contact_prediction_offline/test_contact_prediction_reference.py'
spec = importlib.util.spec_from_file_location('prediction_independent', BASIS_PATH)
basis = importlib.util.module_from_spec(spec); spec.loader.exec_module(basis)
point = basis.point
MAX_ERROR = 0.0
DECIMAL_CELLS = 0


def rk4(x, u, p, dt):
    def rhs(y):
        return np.r_[y[3:6], [0.,0.,p[1]]-u[0]/p[0]*point.rotate(y[6:])[:,2],
                     .5*point.multiply(y[6:],np.r_[0.,u[1:]])]
    k1=rhs(x); k2=rhs(x+dt*k1/2); k3=rhs(x+dt*k2/2); k4=rhs(x+dt*k3)
    result=x+dt*(k1+2*k2+2*k3+k4)/6; result[6:]/=np.linalg.norm(result[6:]); return result


def exact(x,u,p,dt):
    h=np.longdouble(dt); omega=u[1:].astype(np.longdouble); magnitude=np.linalg.norm(omega)
    assert magnitude*h <= .13
    w=np.array([[0,-omega[2],omega[1]],[omega[2],0,-omega[0]],[-omega[1],omega[0],0]],dtype=np.longdouble)
    power=np.eye(3,dtype=np.longdouble); j1=power*0; j2=power*0; c1=np.longdouble(1);c2=np.longdouble(.5)
    for k in range(20):
        j1+=h*c1*power; j2+=h*h*c2*power;power=power@(h*w);c1/=k+2;c2/=k+3
    rotation=point.rotate(x[6:].astype(np.longdouble)); g=np.array([0,0,p[1]],dtype=np.longdouble)
    y=np.empty(10); y[:3]=x[:3]+h*x[3:6]+h*h*g/2-(np.longdouble(u[0])/p[0])*rotation@j2[:,2]
    y[3:6]=x[3:6]+h*g-(np.longdouble(u[0])/p[0])*rotation@j1[:,2]
    turn=omega*0 if magnitude==0 else np.sin(magnitude*h/2)/magnitude*omega
    y[6:]=point.multiply(x[6:].astype(np.longdouble),np.r_[np.cos(magnitude*h/2),turn]);y[6:]/=np.linalg.norm(y[6:]);return y


def use(index, now, anchor, row, clock=0.,contact=0.):
    return {'use':[index,now,anchor,anchor,anchor,clock,contact],'row':np.array(row,dtype=float)}


def serialize(plan):
    p=plan['packet']; seed=copy.copy(p);seed['use']=[0,0,0,0,0,0,0];seed['row']=np.zeros(90)
    packet_tokens=basis.stream(seed).split()[:-97]
    tokens=packet_tokens+[format(float(x),'.17g') for x in [plan['now'],plan['begin'],plan['end'],*plan['entry'],*plan['entry_error'],len(plan['cells'])]]
    for cell in plan['cells']:
        tokens.append(str(cell['hold']))
        for name in ['left','right']:
            u=cell[name];tokens.extend(format(float(x),'.17g') for x in [*u['use'],*u['row']])
    t=plan['terminal'];tokens.extend(format(float(x),'.17g') for x in [*t['use'],*t['row']])
    return ' '.join(tokens)


def mapped(plan,u):
    c=copy.copy(plan['packet']);c.update(u);return basis.expected(c)


def run(executable, plans):
    payload='\n'.join(serialize(p) for p in plans)+'\n';start=time.monotonic()
    proc=subprocess.run([str(executable)],input=payload,text=True,capture_output=True,check=True)
    elapsed=time.monotonic()-start;lines=proc.stdout.splitlines();assert len(lines)==len(plans)
    result=[]
    for index,line in enumerate(lines):
        values=np.fromstring(line,sep=' ');assert len(values)>=7,(index,line[:80]);assert np.array_equal(values[4:6],[0,0])
        n=int(values[6]);assert len(values)==(88+47*n if values[1] else 7),(index,len(values),n,line[:150])
        result.append(values)
    return result,elapsed,hashlib.sha256(payload.encode()).hexdigest()


def resolution(values):return bool(np.all(values>1e-9+2e-12*np.abs(values)))
def numeric_budget(values):return 1e-9+2e-12*np.abs(values)


def decimal_curvature(left,right,cell):
    d=lambda x:Decimal.from_float(float(x))
    def norm(v):return sum(x*x for x in v).sqrt()
    with localcontext() as ctx:
        ctx.prec=90
        h=d(cell['right']['use'][2])-d(cell['left']['use'][2])+d(left[81])+d(right[81])
        u=list(map(d,left[82:86]));deck=list(map(d,left[86:90]));p=list(map(d,left[37:70]));values=[]
        for foot in range(4):
            arm=norm([p[17+3*foot+j]-p[8+j] for j in range(3)])
            speed=u[0]+deck[0]+u[2]*arm; radii=[]
            for v in [left,right]:
                distance=norm([d(v[j])-d(v[18+j]) for j in range(3)])
                radii.append(distance+arm+d(v[70])+u[0]*d(v[81])+d(v[74])+deck[0]*d(v[81]))
            radius=max(radii)+speed*h/2
            values.append((deck[3]+deck[2]**2)*radius+2*deck[2]*speed+u[1]+deck[1]+(u[3]+u[2]**2)*arm)
        return h,values


def reference(plan):
    cells=[]
    for cell in plan['cells']:
        left=mapped(plan,cell['left']);right=mapped(plan,cell['right']);lp=point.reference(left);rp=point.reference(right)
        h,curvature=decimal_curvature(left,right,cell);h=float(h);curvature=np.array([float(v) for v in curvature])
        path=np.minimum(lp[1:40],rp[1:40]);scales=np.array([.2,left[66],left[66],left[67],left[67]])
        path[:20]-=np.repeat(curvature*h*h/8,5)/np.tile(scales,4)
        angle=min(math.pi,max(lp[92],rp[92])+(left[84]+left[88])*h/2)
        path[36]=min(path[36],1-(angle/(2*math.pi/3))**2);path[37]=min(path[37],.75);path[38]=min(path[38],1.25)
        path-=numeric_budget(path);cells.append((path,curvature,h,left,right))
    aggregate=np.min([c[0] for c in cells],axis=0)
    terminal=point.reference(mapped(plan,plan['terminal']))[40:82];terminal-=numeric_budget(terminal)
    return aggregate,terminal,cells


def compare(plan,got,tag):
    global MAX_ERROR,DECIMAL_CELLS
    assert got[1]==1 and got[0]==0,(tag,got[:7]);assert int(got[6])==len(plan['cells'])
    path,terminal,cells=reference(plan)
    expected=np.r_[path,terminal];error=np.abs(got[7:88]-expected);MAX_ERROR=max(MAX_ERROR,float(error.max()))
    assert np.all(error<=1e-9+2e-12*np.abs(expected)),(tag,'aggregate',float(error.max()))
    assert bool(got[2])==resolution(path) and bool(got[3])==resolution(terminal),(tag,'decision')
    actual_cells=got[88:].reshape(-1,47)
    for k,(cell,value) in enumerate(zip(cells,actual_cells)):
        pp,mm,hh,left,right=cell;error=np.abs(value[:39]-pp);MAX_ERROR=max(MAX_ERROR,float(error.max()))
        assert np.all(error<=1e-9+2e-12*np.abs(pp)),(tag,k,'cell',float(error.max()))
        h_dec,m_dec=decimal_curvature(left,right,plan['cells'][k])
        assert Decimal.from_float(float(value[43]))>=h_dec,(tag,k,'outward time')
        for foot,v in enumerate(m_dec):assert Decimal.from_float(float(value[39+foot]))>=v,(tag,k,foot,'outward curvature')
        assert np.max(value[44:47])<=1e-10,(tag,k,'mean closure');DECIMAL_CELLS+=1
    return cells,actual_cells


def physical():
    return np.r_[1.5,9.81,.025,.03,.045,0,0,0,.02,-.01,.03,0,0,.227,0,0,0,
                 -.125,-.132,.227,.125,-.132,.227,-.125,.132,.227,.125,.132,.227,1.2,1.2,.15,.0001]


def development_case(rng,near=False):
    p=physical();dt=1/256;duration=3*dt;now=64.125;times=[0.,.125,.125+dt,.125+2*dt,.125+3*dt,1.]
    initial=np.r_[rng.uniform(-.1,.1,3),rng.uniform(-.1,.1,3),point.axis_quaternion(point.ball(rng,.15))]
    u=np.r_[rng.uniform(13,16),rng.uniform(-.15,.15,3)]
    if near:initial=np.r_[.02,-.01,-.202,0,0,0,1,0,0,0];u=np.r_[14.715,np.zeros(3)]
    deck0=np.r_[np.zeros(3),rng.uniform(-.05,.05,3),point.multiply(np.array([0.,1.,0.,0.]),point.axis_quaternion(point.ball(rng,.1))),rng.uniform(-.05,.05,3),np.zeros(6)]
    if near:deck0=np.r_[np.zeros(6),0,1,0,0,np.zeros(9)]
    def deck(t):
        q=point.multiply(deck0[6:10],point.axis_quaternion(deck0[10:13]*(t-.125)))
        return np.r_[deck0[:3]+deck0[3:6]*(t-.125),deck0[3:6],q,deck0[10:13],np.zeros(6)]
    nodes=[deck(t) for t in times];err=np.full(12,.0001 if near else .002);err[8:11]=[.005,.005,.001];err[11]=0
    row0=np.r_[initial,u,u,nodes[1],p,err,5,20,3,4,5,2,3,1]
    packet=basis.case(row0,nodes=nodes,index=1,origin=64,bounds=err[4:8],tau=times);packet['ingest_now']=now
    plan={'packet':packet,'now':now,'begin':now,'end':now+duration,'entry':u.copy(),'entry_error':[0,0],'cells':[]}
    state=initial.copy()
    for k in range(3):
        next_state=rk4(state,u,p,dt);leftrow=np.r_[state,u,u,nodes[k+1],p,err,5,20,3,4,5,2,3,1]
        rightrow=np.r_[next_state,u,u,nodes[k+2],p,err,5,20,3,4,5,2,3,1]
        plan['cells'].append({'hold':1,'left':use(k+1,now,now+k*dt,leftrow),'right':use(k+2,now,now+(k+1)*dt,rightrow)})
        state=next_state
    plan['terminal']=copy.deepcopy(plan['cells'][-1]['right']);return plan


def development(executable):
    rng=np.random.default_rng(2026101103);plans=[development_case(rng,k%4==0) for k in range(160)]
    output,elapsed,sha=run(executable,plans);samples=0
    for k,(plan,value) in enumerate(zip(plans,output)):
        cells,got=compare(plan,value,('development',k))
        for cell,actual in zip(plan['cells'],got):
            left=mapped(plan,cell['left']);dt=cell['right']['use'][2]-cell['left']['use'][2]
            for j in range(20):
                tau=dt*(j+1)/21;x=left[:10].copy();u=left[10:14].copy()
                x[:3]+=point.ball(rng,left[70]*.25);x[3:6]+=point.ball(rng,left[71]*.25)
                x[6:]=point.multiply(x[6:],point.axis_quaternion(point.ball(rng,left[72]*.25)))
                u[0]+=rng.uniform(-left[78],left[78]);u[1:]+=point.ball(rng,left[73]*.25)
                y=exact(x,u,left[37:70],tau);d=left[18:37].copy();d[:3]+=d[3:6]*tau+point.ball(rng,left[74]*.25)
                turn=point.axis_quaternion(point.ball(rng,left[76]*.25));d[6:10]=point.multiply(point.multiply(d[6:10],point.axis_quaternion(d[10:13]*tau)),turn)
                d[10:13]=point.rotate(turn).T@d[10:13]
                pp,_,_=point.nominal(np.r_[y,u,left[14:18],d,left[37:70]])
                assert np.all(actual[:39]<=pp+1e-10),(k,j,'continuous interior not dominated');samples+=1
    mono=[]
    for original in plans[:12]:
        for channel in range(14):
            for level in range(6):
                p=copy.deepcopy(original);v=level*.0001
                if channel<4:
                    for d in p['packet']['points']:d[20+channel]+=v
                for c in p['cells']:
                    for name in ['left','right']:
                        q=c[name]
                        if 4<=channel<8:q['row'][70+channel-4]+=v
                        if 8<=channel<12:q['row'][82+channel-8]+=v
                        if channel>=12:q['use'][5+channel-12]=v
                p['terminal']=copy.deepcopy(p['cells'][-1]['right']);mono.append(p)
    mout,_,_=run(executable,mono)
    for k,(p,v) in enumerate(zip(mono,mout)):
        compare(p,v,('monotone',k))
        if k%6:
            assert np.all(v[7:88]<=mout[k-1][7:88]+1e-14)
            assert not(v[2] and not mout[k-1][2]) and not(v[3] and not mout[k-1][3])
    bad=[];codes=[]
    for label,code in [('hole',1),('hold',4),('history',4),('state',3),('terminal',7),('shrink',7),('H0',2),('shortH',2),('runtime',2),('stale',2)]:
        p=copy.deepcopy(plans[0])
        if label=='hole':p['cells'][1]['left']['use'][2:5]=[np.nextafter(p['cells'][1]['left']['use'][2],65)]*3
        if label=='hold':p['cells'][1]['hold']=3
        if label=='history':p['entry'][0]+=.1
        if label=='state':p['cells'][0]['right']['row'][0]+=.001;p['cells'][1]['left']['row'][0]+=.001
        if label=='terminal':p['terminal']['use'][2]-=.0001
        if label=='shrink':p['terminal']['row'][70]=0
        if label=='H0':p['packet']['channels'][0]=(1,0)
        if label=='shortH':p['packet']['channels'][0]=(1,.13)
        if label=='runtime':p['packet']['purpose']=1
        if label=='stale':p['packet']['times'][0]=63.5
        bad.append(p);codes.append(code)
    values,_,_=run(executable,bad)
    for k,(v,code) in enumerate(zip(values,codes)):assert len(v)==7 and v[0]==code and np.array_equal(v[1:],[0]*6),(k,v,code)
    return {'pass':True,'scope':'known synthetic numerical envelope and development joint samples, no probability/runtime/formal whole proof',
            'seed':2026101103,'reference_plans':len(plans),'continuous_dense_joint_samples':samples,
            'monotonic_plans':len(mono),'independent_rejection_plans':len(bad),'decimal_strict_enclosed_cells':DECIMAL_CELLS,
            'maximum_formula_abs_difference':MAX_ERROR,'probe_batch_elapsed_s':elapsed,'input_stream_sha256':sha}


def deck_derivatives(config,t,d):
    mode=config['motion'];ah,wh,ph,ar,wr,pr,ap,wp,pp=config['heave_roll_pitch_amplitude_frequency_phase'];acc=np.zeros(3)
    if mode in [2,4]:acc[2]=-ah*wh*wh*math.sin(wh*t+ph)
    alpha=np.zeros(3)
    if mode in [3,4]:
        pitch=ap*math.sin(wp*t+pp);dr=ar*wr*math.cos(wr*t+pr);dp=ap*wp*math.cos(wp*t+pp)
        ddr=-ar*wr*wr*math.sin(wr*t+pr);ddp=-ap*wp*wp*math.sin(wp*t+pp)
        alpha=point.rotate(d[6:10])@np.array([ddr*math.cos(pitch)-dr*math.sin(pitch)*dp,ddp,ddr*math.sin(pitch)+dr*math.cos(pitch)*dp])
    return acc,alpha


def integration(executable,directory):
    scenes=['SYN_STATIC','SYN_TRANSLATION','SYN_HEAVE','SYN_ROLLPITCH','SYN_COMBINED','SYN_INFEASIBLE','A-FULL','A-CP','A-PRED','A-ATT']
    plans=[];records=[];hashes={};small=np.r_[np.full(8,.0001),.001,.001,.0001,0]
    def remember(f):hashes[str(f)]=hashlib.sha256(f.read_bytes()).hexdigest()
    for scene in scenes:
        base=directory/scene;file=base/'episode.json';remember(file);episode=json.loads(file.read_text());files=sorted(base.glob('request_*/result.json'),key=lambda f:int(f.parent.name.split('_')[-1]))
        template=directory/'SYN_STATIC/request_0/request.json';remember(template);physical33=np.array(json.loads(template.read_text())['request']['physical33'])
        for resultfile in files:
            reqfile=resultfile.parent/'request.json';remember(reqfile);remember(resultfile)
            req=json.loads(reqfile.read_text())['request'];result=json.loads(resultfile.read_text());physical33=np.array(req['physical33'])
            if result['candidate'] is None:records.append({'scene':scene,'kind':'original_failed_no_candidate','semantic':result['semantic'],'time':req['request_time_s']});continue
            candidate=result['candidate'];n=req['active_steps'];assert candidate.get('active_steps',20)==n
            auxiliary_error=max(float(np.max(np.abs(np.array(candidate['z'][k][10:14])-np.array(req['previous_control'] if k==0 else candidate['u'][k-1])))) for k in range(n+1))
            assert auxiliary_error<=1e-8, 'original auxiliary dynamics/history gate not preserved'
            tau=np.array(req['node_times_s'])-req['node_times_s'][0];nodes=[np.array(d) for d in req['deck_nodes'][:n+1]]
            for label,err in [('zero',np.zeros(12)),('small',small),('large',small*100)]:
                row0=np.r_[candidate['z'][0][:10],candidate['u'][0],req['previous_control'],nodes[0],physical33,err,5,20,3,4,5,2,3,1]
                packet=basis.case(row0,nodes=nodes,index=0,origin=req['request_time_s'],bounds=err[4:8],tau=tau);packet['sha']=hashes[str(reqfile)]
                plan={'packet':packet,'now':req['request_time_s'],'begin':req['request_time_s'],'end':req['fixed_terminal_time_s'],'entry':req['previous_control'],'entry_error':err[[9,10]],'cells':[]}
                for j in range(n):
                    control=np.array(candidate['u'][j]);previous=np.array(req['previous_control'] if j==0 else candidate['u'][j-1]);cell={'hold':j+1}
                    for key,k in [('left',j),('right',j+1)]:
                        row=np.r_[candidate['z'][k][:10],control,previous,nodes[k],physical33,err,5,20,3,4,5,2,3,1]
                        anchor=req['epoch_origin_s']+req['node_times_s'][k];cell[key]=use(k,plan['now'],anchor,row)
                    plan['cells'].append(cell)
                plan['terminal']=copy.deepcopy(plan['cells'][-1]['right']);plans.append(plan)
                records.append({'scene':scene,'kind':'original_candidate','bound':label,'time':req['request_time_s'],'plan_index':len(plans)-1,
                    'maximum_original_auxiliary_history_error':auxiliary_error,
                    'metadata':'Original node timestamps/means retained; physical previous command derived from planned u, optimizer auxiliary a separately frozen.'})
        if not episode['commands']:
            records.append({'scene':scene,'kind':'original_zero_command_certificate','samples':len(episode['samples'])});continue
        samples=episode['samples'];absolute=[1000+s['time'] for s in samples];unique=sorted(set(absolute));indices={t:k for k,t in enumerate(unique)}
        assert len(unique)<=256;max_roundtrip=max(abs(t-1000-s['time']) for t,s in zip(absolute,samples))
        aliases=sum(a==b for a,b in zip(absolute,absolute[1:]));config=episode['synthetic_config']
        for label,err in [('zero',np.zeros(12)),('small',small),('large',small*100)]:
            nodes=[];radii=[];state_radii={};first_samples={}
            for t in unique:
                group=[s for a,s in zip(absolute,samples) if a==t];sample=group[0];first_samples[t]=sample
                assert all(s['state']==sample['state'] for s in group)
                delta=max(abs(t-1000-s['time']) for s in group);d=point.synthetic_deck(config,sample['time']);nodes.append(d)
                radii.append(err[4:8]+np.array([5,2,3,1])*delta+1e-10)
                state_radii[t]=err[:4]+np.array([5,20,3,0])*delta+np.array([1e-10,1e-10,1e-10,0])
            s=samples[0];x=np.r_[s['state']['p'],s['state']['v'],s['state']['q_wxyz']]
            row0=np.r_[x,s['u'],s['a'],nodes[0],physical33,err,5,20,3,4,5,2,3,1]
            packet=basis.case(row0,nodes=nodes,index=0,origin=1000,bounds=np.zeros(4),tau=np.array(unique)-1000);packet['sha']=hashes[str(file)]
            for t,node,b in zip(unique,packet['points'],radii):
                node[20:24]=b;s=first_samples[t];a,alpha=deck_derivatives(config,s['time'],nodes[indices[t]])
                node[7:10]=a;node[17:20]=alpha
            plan={'packet':packet,'now':1000,'begin':1000,'end':1000+episode['executed_duration_s'],'entry':samples[0]['u'],
                  'entry_error':err[[9,10]],'cells':[]}
            for i,(left,right) in enumerate(zip(samples,samples[1:])):
                a,b=absolute[i:i+2]
                if a==b:continue
                assert left['u']==right['u'] and left['a']==right['a'] and left['cycle']==right['cycle']
                cell={'hold':left['cycle']+1}
                for key,s,t in [('left',left,a),('right',right,b)]:
                    x=np.r_[s['state']['p'],s['state']['v'],s['state']['q_wxyz']];e=err.copy();e[:4]=state_radii[t]
                    row=np.r_[x,s['u'],s['a'],nodes[indices[t]],physical33,e,5,20,3,4,5,2,3,1]
                    pp,tt,_=point.nominal(row);assert np.max(np.abs(pp-s['evaluation']['path39']))<1e-9
                    cell[key]=use(indices[t],1000,t,row)
                plan['cells'].append(cell)
            plan['terminal']=copy.deepcopy(plan['cells'][-1]['right']);plans.append(plan)
            records.append({'scene':scene,'kind':'actual_full_or_failed_prefix','bound':label,'plan_index':len(plans)-1,
                'cell_count':len(plan['cells']),'unique_source_points':len(unique),'wire_time_aliases':aliases,'maximum_wire_roundtrip_error_s':max_roundtrip,
                'actual_terminal_expected':episode['success'],'original_end_status':episode['status'],'original_duration_s':episode['executed_duration_s'],
                'metadata':'New explicit full-origin synthetic packet; original times/hash preserved, wire mapping and 1e-10 numerical input allowance only enlarge balls.'})
    values,elapsed,sha=run(executable,plans);accepted=0
    for record in records:
        if 'plan_index' not in record:continue
        i=record.pop('plan_index');p=plans[i];v=values[i]
        record.update({'status':int(v[0]),'valid':bool(v[1]),'path_feasible':bool(v[2]),'terminal_feasible':bool(v[3])})
        if v[1]:
            compare(p,v,('history',record['scene'],record['kind'],record['bound'],i));accepted+=1
            record['minimum_path_lower']=float(v[7:46].min());record['minimum_terminal_lower']=float(v[46:88].min())
        else:
            assert record['kind']=='original_candidate',('unexpected actual rejection',record)
            maximum_cell=max(c['right']['use'][2]-c['left']['use'][2] for c in p['cells'])
            assert v[0]==1 and maximum_cell>.05, ('unregistered frozen candidate refusal',record,maximum_cell)
            record['maximum_original_absolute_cell_duration_s']=maximum_cell
            record['excess_over_registered_0_05_s']=maximum_cell-.05
            record['rejection']='Strict registered maximum cell duration; original absolute-double timestamps preserved.'
    summary={}
    for scene in scenes:
        relevant=[r for r in records if r['scene']==scene];summary[scene]={
            'actual_decisions':[r for r in relevant if r['kind']=='actual_full_or_failed_prefix'],
            'candidate_status_counts':{str(code):sum(r.get('status')==code for r in relevant if r['kind']=='original_candidate') for code in range(8)},
            'preserved_null_or_zero_command':[r for r in relevant if r['kind'] in ['original_failed_no_candidate','original_zero_command_certificate']]}
    prior=Path(__file__).resolve().parents[4]/'build/contact_prediction_contract_20261011/standalone_final/historical_integration.json'
    previous=json.loads(prior.read_text());remember(prior);assert sum('upper_minus_horizon_zero_small_large_s' in r for r in previous['decisions'])==66
    return {'pass':True,'scope':'Read-only continuous numerical actual envelopes and refused original candidate witnesses, no new closed loop/COMMIT',
      'input_source_sha256':hashes,'plans':len(plans),'evaluated_plans':accepted,'refused_plans':len(plans)-accepted,
      'decimal_strict_enclosed_cells':DECIMAL_CELLS,'maximum_formula_abs_difference':MAX_ERROR,'probe_batch_elapsed_s':elapsed,
      'input_stream_sha256':sha,'scenes':summary,'decisions':records,'original_strict_H_rejections_retained':66,
      'new_solves':0,'new_commands':0,'new_plant_advances':0,'runtime_qualified':False,'formal_roundoff_qualified':False}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--probe',type=Path,required=True);parser.add_argument('--output',type=Path,required=True);parser.add_argument('--evidence',type=Path)
    args=parser.parse_args();assert not args.output.exists(),'exclusive result already exists'
    result=integration(args.probe,args.evidence) if args.evidence else development(args.probe)
    result['source_sha256']=hashlib.sha256(Path(__file__).read_bytes()).hexdigest();result['independent_prediction_reference_sha256']=hashlib.sha256(BASIS_PATH.read_bytes()).hexdigest()
    with args.output.open('x') as f:json.dump(result,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ['input_source_sha256','decisions']},indent=2))


if __name__=='__main__':main()

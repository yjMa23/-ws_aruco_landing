"""Independent exact-binary64 Decimal reach bound and same-request artifact audit; no solver."""
import argparse, decimal, hashlib, importlib.util, json, math, time
from pathlib import Path
import numpy as np
D=decimal.Decimal.from_float
def norm(v):
    return sum((x*x for x in v),decimal.Decimal(0)).sqrt()
def check_reach(path):
    cases=[json.loads(l) for l in path.read_text().splitlines()]; counts={'cases':len(cases),'excluded':0,'not_excluded':0,'analytic_capture_draws':0}
    with decimal.localcontext() as ctx:
        ctx.prec=90
        for c in cases:
            p,v,d=[list(map(D,c[k])) for k in ['p','v','d']]; rp,rv,rd,delta=map(D,c['r']); tau=D(c['tau']); par=list(map(D,c['physical']))
            capture=norm([par[29],par[30],D(.01)])+max(norm([par[17+3*k+j]-par[8+j] for j in range(3)]) for k in range(4))
            # Parameter layout is mass,g,Ixx,Iyy,Izz,Ixy,Ixz,Iyz,rBG3,rBC3,rDC3,feet12,L,W,e,epsilon.
            a=par[1]+decimal.Decimal(30)/par[0]; dt=tau+delta
            radius=rp+rv*dt+norm(v)*delta+a*dt*dt/2+capture+rd+decimal.Decimal(40)*delta
            distance=norm([d[j]-p[j]-v[j]*tau for j in range(3)])
            assert D(c['radius'])>=radius,(c['radius'],str(radius))
            assert D(c['distance'])<=distance,(c['distance'],str(distance))
            assert D(c['separation'])<=distance-radius
            assert c['not_excluded']==(c['separation']<=0)
            counts['not_excluded' if c['not_excluded'] else 'excluded']+=1
            # Independent analytic constant orientation/thrust, actual initial draws persist through full tau.
            rng=np.random.default_rng(2026101106+counts['excluded']+counts['not_excluded'])
            for _ in range(20):
                # Physical body attitude stays I, thrust is along body -z and the same p/v draw persists.
                thrust=np.longdouble(rng.uniform(0,30)); acc=np.array([0.,0.,np.longdouble(c['physical'][1])-thrust/np.longdouble(c['mass'])],dtype=np.longdouble)
                def draw(radius):
                    z=rng.normal(size=3);z/=np.linalg.norm(z);return (z*rng.uniform(0,radius)).astype(np.longdouble)
                dp,dv=draw(c['r'][0]),draw(c['r'][1]);t=np.longdouble(c['tau'])
                x=np.array(c['p'],dtype=np.longdouble)+dp+(np.array(c['v'],dtype=np.longdouble)+dv)*t+acc*t*t/2
                lever=np.array(c['physical'][17:20],dtype=np.longdouble)-np.array(c['physical'][8:11],dtype=np.longdouble)
                desired=np.array([rng.uniform(-float(par[29]),float(par[29])),rng.uniform(-float(par[30]),float(par[30])),rng.uniform(0,.01)],dtype=np.longdouble)
                deck=x+lever-np.array([1.,-1.,-1.],dtype=np.longdouble)*desired
                actual_dist=np.linalg.norm(deck-(np.array(c['p'],dtype=np.longdouble)+np.array(c['v'],dtype=np.longdouble)*t))
                assert actual_dist<=np.longdouble(c['radius']), (actual_dist,c['radius'])
                counts['analytic_capture_draws']+=1
    assert counts['excluded']>0 and counts['not_excluded']>0
    return counts

def audit_motion(b,req,result):
    config=np.array(b['config']); motion=int(config[0]); vel=config[4:7] if motion in (1,4) else np.zeros(3)
    ha,hf,hp=config[7:10] if motion in (2,4) else [0,0,0]
    ra,rf,rp=config[10:13] if motion in (3,4) else [0,0,0]
    pa,pf,pp=config[13:16] if motion in (3,4) else [0,0,0]
    # Triangle bounds of analytic translational velocity/acceleration and rotating roll/pitch axes.
    wd=abs(ra*rf)+abs(pa*pf); bd=abs(ra*rf*rf)+abs(pa*pf*pf)+abs(ra*rf*pa*pf)
    deck_max=[np.linalg.norm(vel)+abs(ha*hf),abs(ha*hf*hf),wd,bd]
    errors=np.max(np.array(b['source'])[:,15:19],axis=0)
    deck_max[0]+=errors[1];deck_max[2]+=errors[3]+min(2,errors[2])*wd
    assert np.all(np.array(deck_max)<=b['deck_motion']), (deck_max,b['deck_motion'])
    basis=Path(__file__).resolve().parents[1]/'contact_approach_offline/test_contact_approach_reference.py'
    spec=importlib.util.spec_from_file_location('independent_zoh',basis);mod=importlib.util.module_from_spec(spec);spec.loader.exec_module(mod)
    x=np.array(req['x0']); physical=np.array(req['physical33']); rtheta=b['uav_ball'][2]; rvel=b['uav_ball'][1]; rt,rw=b['held_error']
    n=req['active_steps'];max_v=np.linalg.norm(x[3:6])+rvel;max_a=0.;max_w=0.;duration=0.;analytic_max=0.
    for k,u in enumerate(result['candidate']['u']):
        u=np.array(u);left=req['epoch_origin_s']+req['node_times_s'][k];right=req['epoch_origin_s']+req['node_times_s'][k+1];dt=right-left
        # Independent exact held angular integration; bound every interior acceleration via rotation chord.
        r=mod.point.rotate(x[6:10]); a=np.array([0.,0.,physical[1]])-u[0]/physical[0]*r[:,2]
        theta=rtheta+rw*dt+math.ceil(dt/.01)*1e-10
        acc_bound=np.linalg.norm(a)+(abs(u[0])+rt)/physical[0]*min(2.,np.linalg.norm(u[1:])*dt+theta)+rt/physical[0]
        speed_bound=np.linalg.norm(x[3:6])+rvel+acc_bound*dt
        max_v=max(max_v,speed_bound);max_a=max(max_a,acc_bound);max_w=max(max_w,np.linalg.norm(u[1:])+rw)
        x=mod.exact(x,u,physical,dt);rvel+=acc_bound*dt;rtheta=theta;duration+=dt
        original=np.array(result['candidate']['z'][k+1][:10]);analytic_max=max(analytic_max,float(np.max(np.abs(x-original))))
    assert np.all(np.array([max_v,max_a,max_w])<=np.array(b['uav_motion'][:3])),([max_v,max_a,max_w],b['uav_motion'])
    assert analytic_max<=1e-8,analytic_max # unchanged original dynamics gate, not refined coverage closure
    return {'deck_upper_V_A_W_B':deck_max,'uav_upper_V_A_W':[max_v,max_a,max_w],'independent_analytic_original_z_max':analytic_max}

def audit_bound(cases):
    statuses={}; positive=0; actual_solves=0; max_elapsed=0; max_kkt=0; failed_solves=[]; names=[]; motion=[]
    for path in sorted(cases.glob('*_binding.json')):
        b=json.loads(path.read_text()); name=path.name.removesuffix('_binding.json'); names.append(name)
        req=json.loads((cases/(name+'_request.json')).read_text())['request']; statuses[name]=b['status']; max_elapsed=max(max_elapsed,b['whole_elapsed_s'])
        assert not b['runtime_qualified'] and not b['formal_roundoff_qualified'] and b['commands']==b['plant_advances']==0
        resultpath=cases/(name+'_result.json'); result=json.loads(resultpath.read_text()) if resultpath.exists() else None
        if result:
            assert result['solver_called'];actual_solves+=1
            if not b['has_witness']:
                assert result['candidate'] is None
                failed_solves.append({'name':name,'semantic':result['semantic'],'raw':result['raw']})
        if not b['has_witness']:continue
        assert result and b['status']==5 and result['semantic']=='VALIDATED_CANDIDATE' and result['raw']==0
        assert result['elapsed_s']<=1 and result['kkt_max']<=1e-7 and b['whole_elapsed_s']<=1
        max_kkt=max(max_kkt,result['kkt_max']); positive+=1; motion.append({'name':name,**audit_motion(b,req,result)})
        assert req['epoch']==b['epoch'] and req['request_sequence']==b['request_sequence'] and b['generation']==1
        assert req['fixed_terminal_time_s']==b['T']==b['plan_end'] and req['request_time_s']==b['plan_begin']
        assert b['cells']==req['active_steps']*10
        assert len(b['path'])==39 and len(b['terminal'])==42 and min(b['path'])>1e-9 and min(b['terminal'])>1e-9
        assert b['first_previous']==req['previous_control'] and b['controls']==result['candidate']['u']
        assert max(abs(a-z) for a,z in zip(result['candidate']['z'][0][:10],req['x0']))<=1e-8
        assert max(abs(a-z) for a,z in zip(result['candidate']['z'][0][10:],req['previous_control']))<=1e-8
        for k,node in enumerate(req['deck_nodes'][:req['active_steps']+1]):
            t=req['epoch_origin_s']+req['node_times_s'][k]
            src=[row for row in b['source'] if row[0]==t]; assert len(src)==1
            row=src[0];assert row[2:8]==node[:6] and (row[8:12]==node[6:10] or row[8:12]==[-v for v in node[6:10]])
            # NED angular conversion is independently reconstructed, no C++ call.
            qw,qx,qy,qz=node[6:10]; rot=np.array([[1-2*(qy*qy+qz*qz),2*(qx*qy-qw*qz),2*(qx*qz+qw*qy)],
              [2*(qx*qy+qw*qz),1-2*(qx*qx+qz*qz),2*(qy*qz-qw*qx)],
              [2*(qx*qz-qw*qy),2*(qy*qz+qw*qx),1-2*(qx*qx+qy*qy)]])
            assert np.max(np.abs(rot@node[10:13]-row[12:15]))<=1e-14
            assert node[13:19]==[0]*6
    assert positive==8 and len(names)==13 and actual_solves==11,(positive,len(names),actual_solves)
    assert json.loads((cases/'same_source_first_binding.json').read_text())['sequence']==json.loads((cases/'same_source_next_binding.json').read_text())['sequence']==1
    assert json.loads((cases/'same_source_first_binding.json').read_text())['T']!=json.loads((cases/'same_source_next_binding.json').read_text())['T']
    assert statuses['infeasible']==2 and statuses['large_ball']==4 and statuses['short_unreachable_capture']==2
    short=json.loads((cases/'short_unreachable_capture_binding.json').read_text())
    assert not (cases/'short_unreachable_capture_result.json').exists() and short['vertical_separation']>0
    vertical_path=Path(__file__).resolve().parents[1]/'contact_vertical_reachability_offline/test_vertical_reference.py'
    spec=importlib.util.spec_from_file_location('independent_vertical_bound',vertical_path);vertical=importlib.util.module_from_spec(spec);spec.loader.exec_module(vertical)
    with decimal.localcontext() as ctx:
        ctx.prec=70
        req=json.loads((cases/'short_unreachable_capture_request.json').read_text())['request']
        required,velocity,reachable,separation=vertical.reference(req,short['uav_ball'],short['source'][-1][-4:])
        assert D(short['vertical_required'])<=required and D(short['vertical_reachable'])>=reachable
        assert 0<D(short['vertical_separation'])<=separation and D(short['vertical_terminal_velocity'])>=velocity
    return {'bound_records':positive,'recorded_actual_solves':actual_solves,'statuses':statuses,'failed_solves':failed_solves,
            'independent_whole_motion':motion,'whole_evaluate_max_s':max_elapsed,'positive_kkt_max':max_kkt,'commands':0,'plant_advances':0}

def main():
    p=argparse.ArgumentParser();p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    assert not a.output.exists(),'refuse existing evidence'
    t=time.monotonic(); reach=check_reach(a.cases/'reach_cases.jsonl');bound=audit_bound(a.cases)
    source={str(path):hashlib.sha256(path.read_bytes()).hexdigest() for path in sorted(a.cases.glob('*.json*'))}
    out={'pass':True,'scope':'OFFLINE_DETERMINISTIC_NUMERICAL_ONLY','runtime_qualified':False,'formal_roundoff_qualified':False,
      'reachability':reach,'actual_binding':bound,'source_sha256':source,'elapsed_s':time.monotonic()-t}
    with a.output.open('x') as f:json.dump(out,f,indent=2);f.write('\n')
    print(json.dumps({'pass':True,'reachability':reach,'actual_binding':bound}))
if __name__=='__main__':main()

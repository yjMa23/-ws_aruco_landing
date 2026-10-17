#!/usr/bin/env python3
"""Independent force/actual-state/RK4/event/constraint replay, no tested imports."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import numpy as np
import csv
from decimal import Decimal,localcontext

def quiet_sample(e,contacted,p):
    """原全部采样条件；无效指标unknown，不能成为连续驻留违反点。"""
    values=[e[k]for k in ['fn','rho','vrel','eR','ew']]
    if not all(np.isfinite(v).all()for v in values)or np.any(e['fn']<0)or not np.isfinite(e['fn'].sum())or not np.isfinite(p[29:31]).all()or np.any(p[29:31]<=0):return None
    return bool(contacted and e['fn'].sum()>=.02 and np.linalg.norm(e['eR'])<=.10 and np.linalg.norm(e['ew'])<=.20 and np.all(np.abs(e['rho'][:,2])<=.002)and np.all(np.abs(e['vrel'][:,2])<=.01)and np.all(np.linalg.norm(e['vrel'][:,:2],axis=1)<=.02)and np.all(np.abs(e['rho'][:,0])<=p[29])and np.all(np.abs(e['rho'][:,1])<=p[30]))

def verify_dwell_points(path,points,begin,end,summary):
    """独立积分点核验CSV，Decimal精确差核上界；不输出连续正资格。"""
    with path.open()as stream:rows=list(csv.DictReader(stream))
    assert len(rows)==len(points)
    stamped=[]
    for row,(time,quiet)in zip(rows,points):
        t=float(row['time_s']);q=int(row['quiet']);assert q in [-1,0,1]and abs(t-time)<=1e-10
        assert q==(-1 if quiet is None else int(quiet));stamped.append((t,quiet))
    with localcontext()as context:
        context.prec=1100;anchor=Decimal.from_float(begin);last=None;gaps=[];violations=0
        for t,quiet in stamped:
            assert math.isfinite(t)and t>=begin and(last is None or t>last);last=t
            if quiet is False:
                value=Decimal.from_float(t);gaps.append(value-anchor);anchor=value;violations+=1
        assert last is None or end>=last
        gaps.append(Decimal.from_float(end)-anchor);exact=max(gaps)
        upper=summary['continuous_dwell_upper_s'];assert upper is not None and math.isfinite(upper)
        assert Decimal.from_float(upper)>=exact and upper<=math.nextafter(float(exact),math.inf)
        excluded=upper<.1;assert bool(summary['continuous_dwell_excluded'])==excluded
        if excluded:assert exact<Decimal('.1')
        assert not summary['continuous_dwell_qualified']
        return dict(pass_=True,points=len(points),violations=violations,exact_binary_time_upper_s=str(exact),upper_s=upper,continuous_dwell_excluded=excluded,continuous_dwell_qualified=False)


def multiply(a, b):
    return np.r_[a[0]*b[0]-a[1:]@b[1:],
                 a[0]*b[1:]+b[0]*a[1:]+np.cross(a[1:],b[1:])]


def rotation(q):
    w,x,y,z=q/np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
                     [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
                     [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]])


def inertia(p):
    return np.array([[p[2],p[5],p[6]],[p[5],p[3],p[7]],[p[6],p[7],p[4]]])


def deck(motion, t):
    mode=motion['mode'];position=np.array(motion['origin'],float);velocity=np.zeros(3)
    if mode in (1,4):
        position+=t*np.array(motion['translation']);velocity+=motion['translation']
    if mode in (2,4):
        a,f,phase=motion['heave'];position[2]+=a*math.sin(f*t+phase)
        velocity[2]+=a*f*math.cos(f*t+phase)
    roll=pitch=rd=pd=0.
    if mode in (3,4):
        a,f,phase=motion['roll'];roll=a*math.sin(f*t+phase);rd=a*f*math.cos(f*t+phase)
        a,f,phase=motion['pitch'];pitch=a*math.sin(f*t+phase);pd=a*f*math.cos(f*t+phase)
    q=multiply(multiply(np.array([0.,1.,0.,0.]),
                       np.array([math.cos(roll/2),math.sin(roll/2),0.,0.])),
               np.array([math.cos(pitch/2),0.,math.sin(pitch/2),0.]))
    return position,velocity,rotation(q),np.array([rd*math.cos(pitch),pd,rd*math.sin(pitch)])


def log_rotation(r):
    v=.5*np.array([r[2,1]-r[1,2],r[0,2]-r[2,0],r[1,0]-r[0,1]])
    sine=np.linalg.norm(v);cosine=np.clip((np.trace(r)-1)/2,-1,1)
    return v if sine<1e-10 else v*(math.atan2(sine,cosine)/sine)


def evaluate(x, u, old, p, c, motion, t, contacted, algebra=True):
    r=rotation(x[6:10]);pd,vd,d,wd=deck(motion,t);w=x[10:13];i=inertia(p)
    arms=np.reshape(p[17:29],(4,3))-p[8:11]
    rho=(x[:3]+arms@r.T-pd)@d
    projected=rho.copy();projected[:,2]=0.
    material=vd+np.cross(wd,projected)@d.T
    relative=x[3:6]+np.cross(w,arms)@r.T-material
    vrel=relative@d
    forces=np.zeros((4,3));fn=np.zeros(4);k,damper,mu,epsilon,tau=c
    active=contacted&(rho[:,2]<=0)&(np.abs(rho[:,0])<=p[29])&(np.abs(rho[:,1])<=p[30])
    fn=np.where(active,np.maximum(0.,-k*rho[:,2]-damper*vrel[:,2]),0.)
    vt=vrel.copy();vt[:,2]=0.
    tangential=-mu*fn[:,None]*vt/np.sqrt(np.sum(vt*vt,axis=1)+epsilon**2)[:,None]
    fd=tangential.copy();fd[:,2]=fn;forces=fd@d.T
    spring=.5*k*np.sum(np.where(active,rho[:,2]**2,0.))
    dissipation=-np.sum(forces*relative)-np.sum(np.where(active,k*rho[:,2]*vrel[:,2],0.))
    iw=i@w;servo=i@(u[1:]-w)/tau if contacted else np.cross(w,iw)
    torque=np.cross(arms,forces@r).sum(axis=0)
    external=p[0]*p[1]*np.array([0.,0.,1.])-u[0]*r[:,2]+forces.sum(axis=0)
    derivative=np.r_[x[3:6],external/p[0],.5*multiply(x[6:10],np.r_[0.,w]),
                     np.linalg.solve(i,servo+torque-np.cross(w,iw)) if contacted else np.zeros(3)]
    rates=np.r_[fn,external,r@(servo+torque),(-u[0]*r[:,2])@x[3:6]+servo@w,
                np.sum(forces*material),dissipation]
    energy=.5*p[0]*(x[3:6]@x[3:6])+.5*w@iw-p[0]*p[1]*x[2]+spring
    if not algebra:
        return dict(rho=rho,vrel=vrel,forces=forces,fn=fn,derivative=derivative,power=rates,energy=energy)
    arm=p[11:14]-p[8:11];pc=x[:3]+r@arm;vc=x[3:6]+r@np.cross(w,arm)
    ep=d.T@(pc-pd)-p[14:17];ev=d.T@(vc-vd)-np.cross(wd,p[14:17])
    er=log_rotation(d.T@r@np.diag([1.,-1.,-1.]));ew=d.T@r@w-wd
    center=d.T@(pc-pd);vcenter=d.T@(vc-vd)-np.cross(wd,np.r_[center[:2],0.])
    cross=np.cross(arm,r.T@d[:,2]);mass=1/(1/p[0]+cross@np.linalg.solve(i,cross))
    vn=vcenter[2];approach=.5*(math.hypot(vn,p[32])-vn)
    proxy=np.array([(1+p[31])*mass*approach,.5*mass*approach**2,
                    .5*(math.hypot(vn,p[32])+vn)+p[31]*approach])
    path=np.zeros(39);terminal=np.zeros(42)
    for j in range(4):
        xx,yy,g=rho[j];five=[g/.2,(p[29]-xx)/p[29],(p[29]+xx)/p[29],
                            (p[30]-yy)/p[30],(p[30]+yy)/p[30]]
        path[5*j:5*j+5]=five;terminal[5*j:5*j+5]=five
        terminal[20+j]=(.01-g)/.01
        terminal[24+2*j:26+2*j]=[(vrel[j,2]+.05)/.05,(.02-vrel[j,2])/.05]
        terminal[32+j]=1-(vrel[j,:2]@vrel[j,:2])/.15**2
    lo=np.array([0.,-1.5,-1.5,-1.5]);hi=np.array([30.,1.5,1.5,1.5])
    scale=np.array([30.,1.5,1.5,1.5]);slew=np.array([3.,.15,.15,.15])
    path[20:28:2]=(u-lo)/scale;path[21:28:2]=(hi-u)/scale
    path[28:36:2]=1-(u-old)/slew;path[29:36:2]=1+(u-old)/slew
    path[36:]=[1-(er@er)/(2*math.pi/3)**2,x[6:10]@x[6:10]-.25,2.25-x[6:10]@x[6:10]]
    terminal[36:]=[1-(ep[:2]@ep[:2])/.15**2,1-(er@er)/.10**2,1-(ew@ew)/.20**2,
                   1-proxy[0]/.1,1-proxy[1]/.005,1-proxy[2]/.02]
    return dict(rho=rho,vrel=vrel,forces=forces,fn=fn,derivative=derivative,power=rates,
                energy=energy,path=path,terminal=terminal,eR=er,ew=ew,proxy=proxy)


def free_step(x, u, p, dt):
    def rhs(y):
        return np.r_[y[3:6],np.array([0.,0.,p[1]])-u[0]/p[0]*rotation(y[6:10])[:,2],
                     .5*multiply(y[6:10],np.r_[0.,u[1:]]),np.zeros(3)]
    a=rhs(x);b=rhs(x+dt*a/2);c=rhs(x+dt*b/2);d=rhs(x+dt*c)
    y=x+dt*(a+2*b+2*c+d)/6;y[6:10]/=np.linalg.norm(y[6:10]);return y


def post_step(x,u,old,p,c,motion,t,dt):
    def rhs(y,time):
        normal=y.copy();normal[6:10]/=np.linalg.norm(normal[6:10])
        e=evaluate(normal,u,old,p,c,motion,time,True,False)
        v=e['derivative'].copy();v[6:10]=.5*multiply(y[6:10],np.r_[0.,y[10:]])
        return v,e['power']
    a,pa=rhs(x,t);b,pb=rhs(x+dt*a/2,t+dt/2);d,pd=rhs(x+dt*b/2,t+dt/2);e,pe=rhs(x+dt*d,t+dt)
    y=x+dt*(a+2*b+2*d+e)/6;y[6:10]/=np.linalg.norm(y[6:10])
    return y,dt*(pa+2*pb+2*pd+pe)/6


def pre_integral(x,end,u,old,p,c,motion,t,dt):
    if dt==0:return np.zeros(13)
    mid=free_step(x,u,p,dt/2)
    a=evaluate(x,u,old,p,c,motion,t,False,False)['power']
    b=evaluate(mid,u,old,p,c,motion,t+dt/2,False,False)['power']
    d=evaluate(end,u,old,p,c,motion,t+dt,False,False)['power']
    result=dt*(a+4*b+d)/6;result[4:7]=p[0]*(end[3:6]-x[3:6])
    result[7:10]=rotation(end[6:10])@inertia(p)@end[10:]-rotation(x[6:10])@inertia(p)@x[10:]
    return result


def first_event(x,u,old,p,c,motion,t,dt):
    # 独立连续原ZOH轨迹根，未使用C++的event state或candidate作为输入。
    def gap(s):
        y=free_step(x,u,p,s);pd,_,d,_=deck(motion,t+s)
        arms=np.reshape(p[17:29],(4,3))-p[8:11]
        return ((y[:3]+arms@rotation(y[6:10]).T-pd)@d)[:,2].min()
    last=0.
    for right in np.linspace(dt/32,dt,32):
        if gap(right)<=0:
            left=last
            while right-left>1e-13:
                mid=(left+right)/2
                if gap(mid)<=0:right=mid
                else:left=mid
            return right,free_step(x,u,p,right)
        last=right
    return None,None


def recorded_post(x,u,old,p,c,motion,t,segments,maxima,checkpoint=None):
    integral=np.zeros(13);elapsed=0.;scales=np.array([1e-11]*3+[1e-8]*3+[1e-10]*4+[1e-7]*3)
    assert len(segments)%2==0
    for index in range(0,len(segments),2):
        h=segments[index];assert h==segments[index+1] and h>0
        start=x.copy();a=evaluate(start,u,old,p,c,motion,t+elapsed,True,False)
        mid,left=post_step(start,u,old,p,c,motion,t+elapsed,h)
        end,right=post_step(mid,u,old,p,c,motion,t+elapsed+h,h)
        full,full_i=post_step(start,u,old,p,c,motion,t+elapsed,2*h)
        b=evaluate(mid,u,old,p,c,motion,t+elapsed+h,True,False)
        d=evaluate(end,u,old,p,c,motion,t+elapsed+2*h,True,False)
        quad=left+right;energy=abs(d['energy']-a['energy']-quad[10]-quad[11]+quad[12])
        ratio=max(np.max(np.abs(full-end)/scales),np.max(np.abs(full_i-quad))/1e-8,energy/1e-9)
        maxima['local_ratio']=max(maxima['local_ratio'],float(ratio))
        crossing=np.any((a['rho'][:,2]>0)&(b['rho'][:,2]<=0)) or np.any((a['rho'][:,2]<0)&(b['rho'][:,2]>=0)) or np.any((b['rho'][:,2]>0)&(d['rho'][:,2]<=0)) or np.any((b['rho'][:,2]<0)&(d['rho'][:,2]>=0))
        assert not crossing or 2*h<=1e-8
        if checkpoint is not None:
            checkpoint(t+elapsed+h,mid);checkpoint(t+elapsed+2*h,end)
        x=end;integral+=quad;elapsed+=2*h
    return x,integral,elapsed


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--cases',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    manifest=json.loads((args.cases.parent/'inputs_manifest.json').read_text())
    checks={};checks['frozen_sources']=all(Path(p).exists() and hashlib.sha256(Path(p).read_bytes()).hexdigest()==s
                                         for p,s in manifest['source_sha256'].items())
    maxima=dict(state=0.,force=0.,algebra=0.,integral=0.,event=0.,energy=0.,linear=0.,angular=0.,local_ratio=0.)
    histories={};cases=[];step_count=contact_count=event_count=0
    for inp in sorted(args.cases.glob('*_input.json')):
        stem=inp.name[:-11];data=json.loads(inp.read_text());p=np.array(data['physical']);c=np.array(data['contact'])
        u=np.array(data['u']);old=np.array(data['old']);motion=data['motion'];x=np.array(data['initial'])
        cumulative=np.zeros(13);initial=evaluate(x,u,old,p,c,motion,data['start'],False)
        dwell_points=[(data['start'],quiet_sample(initial,False,p))]
        def checkpoint(t,state):
            dwell_points.append((t,quiet_sample(evaluate(state,u,old,p,c,motion,t,True),True,p)))
        first=-1.;rebound=False;dwell=0.;settled=-1.;omega=0.;peak_gap=0.;steps=0
        identity=data['identity'];checks[stem+'_identity']=identity['epoch']==identity['source_epoch']>0 and identity['adoption']>0 and identity['created']<=identity['adopted']<=identity['input_time']
        original_input=next(q for q in manifest['inputs'] if q['name']==data['name'])
        checks[stem+'_input_identity']=data['initial']==original_input['x'] and data['u']==original_input['u'] and data['old']==original_input['old']
        if data['name']=='ACTUAL_TERMINAL_CACHE_CONTINUATION':
            checks[stem+'_actual_physical_identity']=data['physical']==manifest['actual_input']['physical33']
        for line in (args.cases/(stem+'_steps.jsonl')).read_text().splitlines():
            point_count=len(dwell_points)
            row=json.loads(line);a=row['a'];dt=row['b']-a;recorded=np.array(row['x'])
            assert np.max(np.abs(recorded-x))<2e-9
            if row['first']:
                tau,event=first_event(x,u,old,p,c,motion,a,dt);assert tau is not None
                maxima['event']=max(maxima['event'],abs(a+tau-row['event_time']))
                maxima['state']=max(maxima['state'],float(np.max(np.abs(event-row['event_x']))))
                before=pre_integral(x,event,u,old,p,c,motion,a,tau)
                if 'post_dt' in row:
                    y,after,elapsed=recorded_post(event,u,old,p,c,motion,a+tau,row['post_dt'],maxima,checkpoint)
                    assert abs(elapsed-(dt-tau))<1e-12
                else:y,after=post_step(event,u,old,p,c,motion,a+tau,dt-tau)
                delta=before+after
                first=a+tau;event_count+=1
                checks[stem+'_event_gap']=abs(evaluate(event,u,old,p,c,motion,first,False)['rho'][:,2].min())<1e-10
                assert np.array_equal(event[10:],u[1:])
            elif row['pre_contacted']:
                if 'post_dt' in row:
                    y,delta,elapsed=recorded_post(x,u,old,p,c,motion,a,row['post_dt'],maxima,checkpoint)
                    assert abs(elapsed-dt)<1e-12
                else:y,delta=post_step(x,u,old,p,c,motion,a,dt)
            else:
                y=free_step(x,u,p,dt);delta=pre_integral(x,y,u,old,p,c,motion,a,dt)
                # 四分点另外检查no missed contact；正式event排除使用原区间界。
                assert all(evaluate(free_step(x,u,p,dt*f),u,old,p,c,motion,a+dt*f,False,False)['rho'][:,2].min()>0
                           for f in (.25,.5,.75,1.))
            maxima['state']=max(maxima['state'],float(np.max(np.abs(y-row['next']))))
            maxima['integral']=max(maxima['integral'],float(np.max(np.abs(delta-row['delta']))))
            cumulative+=delta
            maxima['integral']=max(maxima['integral'],float(np.max(np.abs(cumulative-row['cum']))))
            e=evaluate(y,u,old,p,c,motion,row['b'],bool(row['next_contacted']))
            for key in e:
                err=float(np.max(np.abs(np.array(row['eval'][key])-e[key])))
                target='force' if key in ('forces','fn') else 'algebra'
                maxima[target]=max(maxima[target],err)
            assert e['fn'].min()>=0 and e['power'][12]>=-1e-10
            for j in range(4):
                tangential=e['forces'][j]-deck(motion,row['b'])[2][:,2]*e['fn'][j]
                assert np.linalg.norm(tangential)<=c[2]*e['fn'][j]+1e-12
                assert tangential@(deck(motion,row['b'])[2]@np.r_[e['vrel'][j,:2],0.])<=1e-12
            maxima['energy']=max(maxima['energy'],abs(e['energy']-initial['energy']-cumulative[10]-cumulative[11]+cumulative[12]))
            maxima['linear']=max(maxima['linear'],float(np.max(np.abs(p[0]*(y[3:6]-np.array(data['initial'][3:6]))-cumulative[4:7]))))
            maxima['angular']=max(maxima['angular'],float(np.max(np.abs(rotation(y[6:10])@inertia(p)@y[10:]-rotation(np.array(data['initial'][6:10]))@inertia(p)@np.array(data['initial'][10:])-cumulative[7:10]))))
            omega=max(omega,float(np.linalg.norm(y[10:])))
            touched=bool(row['next_contacted'])
            quiet=quiet_sample(e,touched,p);assert quiet is not None
            if len(dwell_points)==point_count:dwell_points.append((row['b'],quiet))
            assert 0<=row['pre_dt']<=dt
            assert not row['first'] or row['next_contacted']
            assert row['first'] or row['pre_dt']==(0. if row['next_contacted'] else dt)
            contact_seconds=dt-row['pre_dt']
            dwell=dwell+contact_seconds if quiet else 0.
            if settled<0 and dwell>=.10-1e-12:settled=row['b']
            if touched:
                contact_count+=1;peak_gap=max(peak_gap,float(e['rho'][:,2].max()))
                rebound|=e['fn'].sum()==0 and e['rho'][:,2].min()>1e-7 and e['vrel'][:,2].max()>0
            x=y;steps+=1;step_count+=1
        summary=json.loads((args.cases/(stem+'_summary.json')).read_text())
        exclusion=verify_dwell_points(args.cases/(stem+'_dwell_points.csv'),dwell_points,data['start'],summary['dwell_evidence_end_s'],summary)
        checks[stem+'_continuous_exclusion']=exclusion['pass_']
        checks[stem+'_summary']=steps==summary['actual_steps'] and abs(first-summary['first_contact'])<=1e-10 and bool(summary['rebound'])==bool(rebound) and bool(summary['settled'])==(settled>=0) and summary['landing_success'] is None and summary['real_contact'] is False
        if summary['failure']:
            fail=json.loads((args.cases/(stem+'_failed_trial.json')).read_text())
            checks[stem+'_transaction']=fail['x']==fail['next_transaction'] and fail['failure']=='OUTSIDE_DECK_FIRST_CROSSING'
            tau,event=first_event(x,u,old,p,c,motion,fail['a'],fail['b']-fail['a'])
            ev=evaluate(event,u,old,p,c,motion,fail['a']+tau,False)
            foot=int(np.argmin(ev['rho'][:,2]));checks[stem+'_outside']=abs(ev['rho'][foot,0])>p[29] or abs(ev['rho'][foot,1])>p[30]
        record=dict(name=data['name'],h=data['h'],steps=steps,first_contact=first,rebound=bool(rebound),settled=settled>=0,settled_at=settled,peak_separation=peak_gap,max_actual_omega=omega,failure=summary['failure'])
        record['continuous_dwell_exclusion']=exclusion
        cases.append(record);histories.setdefault(data['name'],[]).append((data['h'],x,cumulative))
        print(json.dumps(record),flush=True)
    for name,triples in histories.items():
        triples.sort(reverse=True,key=lambda a:a[0]);(_,a,ia),(_,b,ib),(_,d,id_)=triples
        if name=='OUTSIDE_DECK':continue
        scales=np.array([1e-5]*3+[1e-3]*3+[1e-4]*4+[.01]*3)
        checks[name+'_convergence']=bool(np.all(np.abs(a-d)<=scales) and abs(ia[:4].sum()-id_[:4].sum())<=.002 and np.linalg.norm((b-d)/scales)<=np.linalg.norm((a-d)/scales)+1e-7)
    golden=json.loads((args.cases/'golden.json').read_text());any_input=json.loads(next(args.cases.glob('*_input.json')).read_text())
    g=evaluate(np.array(golden['x']),np.zeros(4),np.zeros(4),np.array(any_input['physical']),np.array(any_input['contact']),dict(mode=0,origin=[0,0,0],translation=[0,0,0],heave=[0,0,0],roll=[0,0,0],pitch=[0,0,0]),0.,True)
    checks['golden']=bool(np.max(np.abs(g['fn']-4.7))<1e-11 and abs(g['derivative'][5]-(14.715-18.8)/1.5)<1e-10 and abs(g['derivative'][10]+.188/.025)<1e-9 and abs(g['derivative'][11]+.376/.03)<1e-9 and abs(g['power'][12]-.056)<1e-10)
    checks['numerical_budgets']=maxima['state']<=2e-9 and maxima['force']<=2e-6 and maxima['algebra']<=2e-6 and maxima['integral']<=2e-8 and maxima['event']<=1e-10 and maxima['energy']<=.001 and maxima['linear']<=2e-9 and maxima['angular']<=2e-5 and maxima['local_ratio']<=1.
    checks={k:bool(v) for k,v in checks.items()}
    result=dict(pass_=all(checks.values()),checks=checks,maxima=maxima,cases=cases,
                actual_steps=step_count,postcontact_steps=contact_count,first_contact_events=event_count,
                scope='SYNTHETIC_SURROGATE_EVALUATOR_ONLY',landing_success=None,real_contact=False,goal_achieved=False)
    result['pass']=result.pop('pass_');args.output.write_text(json.dumps(result,indent=2,sort_keys=True)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('checks','cases')},sort_keys=True))
    assert result['pass'], {k:v for k,v in checks.items() if not v}


if __name__=='__main__':main()

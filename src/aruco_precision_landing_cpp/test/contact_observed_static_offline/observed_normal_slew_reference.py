"""独立80位矩阵/原governor与有向区间重建；不调用被测C++或放宽物理门。"""
import argparse
import json
import math
import copy
from fractions import Fraction as F
from pathlib import Path
import mpmath

mp=mpmath.mp.clone();mp.dps=80
iv=type(mpmath.iv)();iv.dps=80


def scalar(value):
    return mp.mpf(value)


def close(a,b,budget=2e-10):
    if isinstance(a,(list,tuple)):
        assert len(a)==len(b)
        return max((close(x,y,budget) for x,y in zip(a,b)),default=0.)
    error=abs(scalar(a)-b)
    assert error<=scalar(budget),(float(error),budget)
    return float(error)


def mm(a,b):
    return [[sum(a[i][k]*b[k][j] for k in range(3)) for j in range(3)] for i in range(3)]


def add(*matrices):
    return [[sum(m[i][j] for m in matrices) for j in range(3)] for i in range(3)]


def scale(a,b):
    return [[v*b for v in row] for row in a]


def transpose(a):
    return list(map(list,zip(*a)))


def rotation(q,context=mp):
    w,x,y,z=map(context.mpf,q);n=w*w+x*x+y*y+z*z
    assert n>0
    return [[1-2*(y*y+z*z)/n,2*(x*y-z*w)/n,2*(x*z+y*w)/n],
            [2*(x*y+z*w)/n,1-2*(x*x+z*z)/n,2*(y*z-x*w)/n],
            [2*(x*z-y*w)/n,2*(y*z+x*w)/n,1-2*(x*x+y*y)/n]]


def motion(values,context=mp,second=False):
    y,r,p=[row[0] for row in values[3:]]
    yd,rd,pd=[row[1] for row in values[3:]]
    sy,cy,sr,cr,sp,cp=context.sin(y),context.cos(y),context.sin(r),context.cos(r),context.sin(p),context.cos(p)
    z=[[cy,-sy,0],[sy,cy,0],[0,0,1]];x=[[1,0,0],[0,cr,-sr],[0,sr,cr]];q=[[cp,0,sp],[0,1,0],[-sp,0,cp]]
    dz=[[-sy,-cy,0],[cy,-sy,0],[0,0,0]];dx=[[0,0,0],[0,-sr,-cr],[0,cr,-sr]];dq=[[-sp,0,cp],[0,0,0],[-cp,0,-sp]]
    b=[[1,0,0],[0,-1,0],[0,0,-1]]
    d=mm(mm(mm(b,z),x),q)
    first=mm(b,add(scale(mm(mm(dz,x),q),yd),scale(mm(mm(z,dx),q),rd),scale(mm(mm(z,x),dq),pd)))
    if not second:return d,first
    ydd,rdd,pdd=[row[2] for row in values[3:]]
    ddz=[[-cy,sy,0],[-sy,-cy,0],[0,0,0]];ddx=[[0,0,0],[0,-cr,sr],[0,-sr,-cr]];ddq=[[-cp,0,-sp],[0,0,0],[sp,0,-cp]]
    after=mm(b,add(mm(mm(add(scale(ddz,yd*yd),scale(dz,ydd)),x),q),
        mm(mm(z,add(scale(ddx,rd*rd),scale(dx,rdd))),q),
        mm(mm(z,x),add(scale(ddq,pd*pd),scale(dq,pdd))),
        scale(mm(mm(dz,dx),q),2*yd*rd),scale(mm(mm(dz,x),dq),2*yd*pd),scale(mm(mm(z,dx),dq),2*rd*pd)))
    omega=mm(first,transpose(d));alpha=add(mm(after,transpose(d)),mm(first,transpose(first)))
    return d,first,[omega[2][1],omega[0][2],omega[1][0]],[alpha[2][1],alpha[0][2],alpha[1][0]]


def mean_state(mean,t,second=False):
    values=[[scalar(a)+scalar(b)*t+scalar(c)*t*t/2,scalar(b)+scalar(c)*t,scalar(c)] for a,b,c in mean]
    return values,motion(values,second=second)


def projection(state,physical,mean,origin,time,holds,t,foot):
    p=list(map(scalar,physical));x=list(map(scalar,state));r=rotation(x[6:10])
    values,(d,first)=mean_state(mean,scalar(time)-scalar(origin)+t)
    arm=[p[17+3*foot+j]-p[8+j] for j in range(3)]
    y=[x[j]+x[3+j]*t+(p[1]*t*t/2 if j==2 else 0)+sum(r[j][k]*arm[k] for k in range(3))-values[j][0] for j in range(3)]
    v=[x[3+j]+(p[1]*t if j==2 else 0)-values[j][1] for j in range(3)]
    gap=sum(d[j][2]*y[j] for j in range(3))
    velocity=sum(d[j][2]*v[j]+first[j][2]*y[j] for j in range(3))
    ng=sum(d[j][2]*r[j][2]/p[0] for j in range(3));ndg=sum(first[j][2]*r[j][2]/p[0] for j in range(3))
    ga=[];va=[];start=scalar(0)
    for h in holds:
        h=scalar(h);part=max(0,min(h,t-start));weight=part*(t-start-part/2)
        ga.append(-ng*weight);va.append(-ng*part-ndg*weight);start+=h
    return gap,velocity,ga,va


def preload_at(e,elapsed):
    identity=e['source_identity'];origin=identity['packet']['origin']
    _,(d,_)=mean_state(identity['world_mean_pva'],scalar(e['time'])-scalar(origin)+scalar(elapsed))
    r=rotation(e['state'][6:10]);alignment=sum(d[j][2]*r[j][2] for j in range(3))
    assert alignment<scalar(-.5)
    thrust=(scalar(e['physical'][0])*scalar(e['physical'][1])*d[2][2]+scalar(.1))/alignment
    assert thrust>0
    return thrust


def check_schedule(e,holds,target):
    assert holds and holds[0]==e['hold'] and all(math.isfinite(h) and 0<h<=.05 for h in holds)
    close(target,scalar(e['time'])+sum(map(scalar,holds)),1e-10)


def problem(e,stored):
    holds=stored['holds'];n=len(holds);assert 1<=n<=18
    assert stored['selected_foot']==e['selected_foot']
    s=mp.matrix(n);b=mp.matrix(n,1);old=e['previous'][0]
    for j,h in enumerate(holds):
        delta=3*scalar(h)/scalar(.05);s[j,j]=1/delta
        if j:s[j,j-1]=-1/delta
        else:b[j]=scalar(old)/delta
    P=2*s.T*s;q=-2*s.T*b;A=mp.matrix(3*n+2,n);lower=[scalar(-1e30)]*(3*n+2);upper=[scalar(1e30)]*(3*n+2)
    for j in range(n):
        A[j,j]=scalar(1)/30;lower[j]=0;upper[j]=1
        center=scalar(old)/(3*scalar(holds[0])/scalar(.05)) if j==0 else 0
        lower[n+j]=center-1;upper[n+j]=center+1
        for k in range(n):A[n+j,k]=s[j,k]
    mean=e['source_identity']['world_mean_pva'];origin=e['source_identity']['packet']['origin'];t=scalar(0)
    for i,h in enumerate(holds):
        t+=scalar(h)
        feet=[projection(e['state'],e['physical'],mean,origin,e['time'],holds,t,f) for f in range(4)]
        assert all(row[2]==feet[0][2] for row in feet)
        constants=[row[0] for row in feet];close(stored['gap_constants'][i],constants)
        minimum=stored['minimum_feet'][i];assert constants[minimum]==min(constants)
        for j in range(n):A[2*n+i,j]=feet[0][2][j]/scalar(.002)
        lower[2*n+i]=-constants[minimum]/scalar(.002)
        if i==n-1:
            assert constants[stored['selected_foot']]==min(constants)
            upper[2*n+i]=lower[2*n+i]
    g,v,ga,va=projection(e['state'],e['physical'],mean,origin,e['time'],holds,t,stored['selected_foot'])
    for j in range(n):A[3*n,j]=va[j]/scalar(.010)
    lower[3*n]=upper[3*n]=(scalar(-.005)-v)/scalar(.010)
    values,(d,_) =mean_state(mean,scalar(e['time'])-scalar(origin)+t);r=rotation(e['state'][6:10])
    alignment=sum(d[j][2]*r[j][2] for j in range(3));assert alignment<scalar(-.5)
    preload=(scalar(e['physical'][0])*scalar(e['physical'][1])*d[2][2]+scalar(.1))/alignment
    A[3*n+1,n-1]=scalar(1)/30;lower[3*n+1]=upper[3*n+1]=preload/30
    close(stored['P'],P.tolist());close(stored['q'],list(q));close(stored['A'],A.tolist())
    close(stored['lower'],lower);close(stored['upper'],upper);close(stored['preload'],preload)
    return mp.matrix(stored['P']),mp.matrix(stored['q']),mp.matrix(stored['A']),list(map(scalar,stored['lower'])),list(map(scalar,stored['upper']))


def govern(previous,request,h):
    assert 0<h<=.05 and request>0 and all(math.isfinite(v) for v in previous+[request,h])
    delta=[3*(h/.05)]+[.15*(h/.05)]*3
    result=[]
    for j,value in enumerate([request,0.,0.,0.]):
        value=max(max([0.,-1.5,-1.5,-1.5][j],previous[j]-delta[j]),
                  min(value,min([30.,1.5,1.5,1.5][j],previous[j]+delta[j])))
        if abs(value-previous[j])>delta[j]:value=math.nextafter(value,previous[j])
        assert abs(value-previous[j])<=delta[j]
        result.append(value)
    return result


def bounds(value):
    return mp.mpf(value._mpi_[0]),mp.mpf(value._mpi_[1])


def interval_feet(e,a,b,controls,holds):
    I=iv.mpf;t=I([a,b]);point=I(a);delta=I([0,scalar(b)-scalar(a)]);p=list(map(I,e['physical']));x=list(map(I,e['state']))
    w,q1,q2,q3=x[6:10];norm=w*w+q1*q1+q2*q2+q3*q3
    r=[[1-2*(q2*q2+q3*q3)/norm,2*(q1*q2-q3*w)/norm,2*(q1*q3+q2*w)/norm],
       [2*(q1*q2+q3*w)/norm,1-2*(q1*q1+q3*q3)/norm,2*(q2*q3-q1*w)/norm],
       [2*(q1*q3-q2*w)/norm,2*(q2*q3+q1*w)/norm,1-2*(q1*q1+q2*q2)/norm]]
    tau=I(e['time'])-I(e['source_identity']['packet']['origin'])+t
    mean=e['source_identity']['world_mean_pva'];values=[[I(c[0])+I(c[1])*tau+I(c[2])*tau*tau/2,I(c[1])+I(c[2])*tau,I(c[2])] for c in mean]
    d,first=motion(values,context=iv);impulse=I(0);position=I(0);start=I(0);overlap=[]
    for control,h0 in zip(controls,holds):
        h=I(h0);dt=point-start;lo,hi=bounds(dt);part=I([max(0,min(scalar(h0),lo)),max(0,min(scalar(h0),hi))])
        k=part*(dt-part/2);kl,ku=bounds(k);k=I([max(0,kl),max(0,ku)])
        impulse+=part*I(control);position+=k*I(control);end=start+h
        if bounds(end)[1]>=scalar(a) and bounds(start)[0]<=scalar(b):overlap.append(control)
        start=end
    assert overlap
    force=I([min(overlap),max(overlap)]);pos=[];vel=[]
    for j in range(3):
        gravity=p[1] if j==2 else I(0);acceleration=gravity-r[j][2]*force/p[0]
        v0=x[3+j]+gravity*point-r[j][2]*impulse/p[0]
        p0=x[j]+x[3+j]*point+gravity*point*point/2-r[j][2]*position/p[0]
        pos.append(p0+v0*delta+acceleration*delta*delta/2);vel.append(v0+acceleration*delta-values[j][1])
    out=[]
    for f in range(4):
        arm=[p[17+3*f+j]-p[8+j] for j in range(3)]
        y=[pos[j]+sum(r[j][k]*arm[k] for k in range(3))-values[j][0] for j in range(3)]
        rho=[sum(d[j][k]*y[j] for j in range(3)) for k in range(3)]
        vn=sum(d[j][2]*vel[j]+first[j][2]*y[j] for j in range(3));out.append((rho,vn))
    return out


def audit_continuous(e,a,holds,requested):
    assert a['valid'] and a['reason']=='CONTINUOUS_NOMINAL_FIRST_CONTACT_ENCLOSED'
    assert len(a['governed_plan'])==len(a['holds'])==len(a['requested_plan'])
    n=len(holds)
    assert a['holds'][:n]==holds and a['requested_plan'][:n]==requested
    cursor=e['time']
    for h in holds:cursor+=h
    for request,h in zip(a['requested_plan'][n:],a['holds'][n:]):
        close(request,preload_at(e,scalar(cursor)-scalar(e['time'])))
        assert h==min(.05,e['capture']+.900-cursor)
        cursor+=h
    close(cursor,scalar(e['capture'])+scalar(.900),1e-10)
    old=e['previous'].copy()
    for request,actual,h in zip(a['requested_plan'],a['governed_plan'],a['holds']):
        old=govern(old,request,h);assert old==[actual,0.,0.,0.]
    safe=scalar(0);parent=None;found=False
    for row in a['intervals']:
        assert row['a']>=0 and row['a']<=row['b']
        if row['status']!='FIRST_CONTACT_BRACKET':assert row['a']<=float(safe)+1e-15
        computed=interval_feet(e,row['a'],row['b'],a['governed_plan'],a['holds'])
        for (rho,vn),stored in zip(computed,row['feet']):
            for value,pair in zip(rho+[vn],stored['rho']+[stored['gap_dot']]):
                lo,hi=bounds(value);assert scalar(pair[0])<=lo<=hi<=scalar(pair[1]),('interval enclosure',pair,str(lo),str(hi))
            for k,half in enumerate(e['physical'][29:31]):assert max(map(abs,stored['rho'][k]))<=half
        if row['status']=='STRICTLY_PRECONTACT':
            assert all(f['rho'][2][0]>0 for f in row['feet']);safe=scalar(row['b'])
        elif row['status']=='MONOTONE_ROOT_ISOLATION':
            assert parent is None
            assert all(f['rho'][2][0]>0 or f['gap_dot'][1]<0 for f in row['feet'])
            parent=row
        else:
            assert row['status']=='FIRST_CONTACT_BRACKET' and parent is not None
            assert parent['a']<=row['a']<=row['b']<=parent['b']
            left=interval_feet(e,row['a'],row['a'],a['governed_plan'],a['holds'])
            right=interval_feet(e,row['b'],row['b'],a['governed_plan'],a['holds'])
            assert all(bounds(rho[2])[0]>0 for rho,_ in left)
            assert any(bounds(rho[2])[1]<0 for rho,_ in right)
            speeds=[f['gap_dot'] for f in row['feet'] if f['rho'][2][0]<=0]
            assert speeds and all(-.010<=v[0]<=v[1]<=0 for v in speeds)
            assert a['velocity_lower']<=min(v[0] for v in speeds)
            assert a['velocity_upper']>=max(v[1] for v in speeds)
            assert scalar(a['first_lower'])<=scalar(e['time'])+scalar(row['a'])
            assert scalar(a['first_upper'])>=scalar(e['time'])+scalar(row['b']);found=True
    assert found and e['capture']+.020<=a['first_lower']<=a['first_upper']<=e['capture']+.900
    return len(a['intervals'])


def audit_window(e,w):
    """逐项核旧KKT与显式完整QP恢复；恢复记录必须保留同项原始拒绝。"""
    full=w.get('candidate_method')=='FULL_QP_RECOVERY'
    assert w.get('candidate_method') in [None,'FULL_QP_RECOVERY']
    n=w['N'];assert 3<=n<=18 and w['target']==e['capture']+.05*n
    assert w['holds']==[.03]+[.05]*(n-1);check_schedule(e,w['holds'],w['target'])
    matrices=intervals=0
    if full:
        old=w['initial_candidate'];assert old['N']==n and not old['valid']
        assert 'candidate_method' not in old and 'initial_candidate' not in old
        assert w.get('problem')==old.get('problem')
        matrices,intervals=audit_window(e,old)
    if 'problem' not in w:
        assert not w['valid'];return matrices,intervals
    assert w['holds']==w['problem']['holds']
    P,q,A,l,u=problem(e,w['problem']);matrices+=1
    prefix=[];old=e['previous'].copy()
    while not full and old[0]>w['problem']['preload'] and len(prefix)<n-3:
        h=w['holds'][len(prefix)];demand=max(float.fromhex('0x1.0p-1022'),old[0]-3.*h/.05)
        old=govern(old,demand,h);prefix.append(old[0])
    assert prefix==w.get('prefix',[])
    if full and 'x' not in w:
        assert not w['valid']
        if w['reason']=='FULL_QP_NOT_SOLVED':
            attempt=w['qp'];reason=attempt['reason']
            assert reason in ['QP_SETUP_FAILED','QP_NOT_SOLVED','QP_NUMERICAL_AUDIT_FAILED']
            if reason!='QP_SETUP_FAILED':
                assert attempt['iterations']>=0 and math.isfinite(attempt['solve_s']) and attempt['solve_s']>=0
                assert (attempt['status']==1)==(reason=='QP_NUMERICAL_AUDIT_FAILED')
        else:assert w['reason']=='QP_NONFINITE'
    if 'x' in w:
        x=mp.matrix(w['x']);rows=[3*n-1,3*n,3*n+1]
        B=mp.matrix([list(A[i,:]) for i in rows]);target=mp.matrix([l[i] for i in rows])
        for j,v in enumerate(w['prefix']):
            B=mp.matrix(B.tolist()+[[scalar(1)/30 if k==j else scalar(0) for k in range(n)]])
            target=mp.matrix(list(target)+[scalar(v)/30])
        if full:
            qp=w['qp'];assert qp['status']==1 and qp['x']==w['x'];y=mp.matrix(qp['y']);ax=A*x
            assert max(0,max(l[i]-ax[i] for i in range(len(l))),max(ax[i]-u[i] for i in range(len(l))))<=scalar(1e-8)
            assert max(map(abs,P*x+q+A.T*y))<=scalar(1e-8)
            for i in range(len(l)):
                if l[i]!=u[i]:assert abs(y[i]*(ax[i]-(u[i] if y[i]>=0 else l[i])))<=scalar(1e-8)
        else:
            multipliers=mp.matrix(w['multipliers'])
            assert max(map(abs,P*x+q+B.T*multipliers))<=scalar(2e-8)
            assert max(map(abs,B*x-target))<=scalar(2e-8)
        actual=[];prior=e['previous'].copy();actuator_rejected=False
        for request,h in zip(w['x'],w['holds']):
            if not math.isfinite(request) or request<=0:actuator_rejected=True;break
            prior=govern(prior,request,h);actual.append(prior[0])
        if w['reason']=='ACTUATOR_REJECTED':assert actuator_rejected
        if len(actual)==n:
            assert actual==w['governed_plan'];real=mp.matrix(actual);ax=A*real
            residual=max(map(abs,B*real-target));middle=min(ax[i]-l[i] for i in range(2*n,3*n-1))
            close(w['terminal_residual'],residual,2e-10);close(w['minimum_gap_margin'],middle,2e-10)
            if full:
                violation=max(0,max(l[i]-ax[i] for i in range(len(l))),max(ax[i]-u[i] for i in range(len(l))))
                close(w['governed_primal_violation'],violation,2e-10)
                if w['reason']=='GOVERNED_FULL_QP_REJECTED':assert not w['valid'] and violation>scalar(1e-8)
                else:assert violation<=scalar(1e-8)
            if w['reason']=='NO_SUFFICIENT_ENDPOINT_WITNESS':assert residual>scalar(1e-8) or middle<0
            elif w['reason']!='GOVERNED_FULL_QP_REJECTED':
                assert w['continuous']['valid'] is w['valid']
                if not w['valid']:assert w['continuous']['reason']==w['reason']
    if w['valid']:
        assert 'x' in w;intervals+=audit_continuous(e,w['continuous'],w['holds'],w['x'])
    return matrices,intervals


def audit_model_exit(e):
    """模型退出只授原预载请求，独立重建原packet格点必要包络。"""
    a=e['model_exit'];assert a['schema']=='observed_measured_freeflight_exit_v1' and a['accepted'] is True
    assert a['reason']=='MEASURED_MODEL_EXIT_CONTACT_NOT_EXCLUDED' and a['time']==e['time']
    assert e['previous'][1:]==[0.,0.,0.] and e['capture']+.020-1e-10<=e['time']<=e['capture']+.900
    assert len(e['state'])==len(a['expected_state'])==10 and len(e['omega'])==3
    model_error=max(max(abs(x-y) for x,y in zip(e['state'],a['expected_state'])),max(map(abs,e['omega'])))
    assert e['preload_origin_time']==e['time'] and e['model_error']==model_error and model_error>1e-9
    packet=e['source_identity']['packet'];j=a['source_point']
    assert j==round((e['time']-packet['origin'])*200) and 0<=j<=200
    point=packet['points'][j];assert point[0]==j/200.
    I=iv.mpf;dt=abs(I(e['time'])-I(packet['origin'])-I(point[0]));dl,du=bounds(dt)
    assert du<=scalar(a['source_time_difference_upper'])<=scalar(1e-10)
    body=rotation(e['state'][6:10],context=iv);deck=rotation(point[4],context=iv)
    dv=[I(v)-I(w) for v,w in zip(e['state'][3:6],a['expected_state'][3:6])]
    outward=sum(deck[k][2]*dv[k] for k in range(3));lo,hi=bounds(outward)
    assert scalar(a['outward_velocity_residual'][0])<=lo<=hi<=scalar(a['outward_velocity_residual'][1])
    omega=max(map(abs,e['omega']));assert omega==a['omega_max']
    assert omega>1e-9 or scalar(a['outward_velocity_residual'][0])>scalar(1e-9)
    radius_p=I(point[7][0])+I(packet['motion'][0])*I(a['source_time_difference_upper'])
    angle=I(point[7][2])+I(packet['motion'][2])*I(a['source_time_difference_upper'])
    theta=min(scalar(2),bounds(angle)[1]);compatible=False
    assert len(a['feet'])==4
    for foot,stored in enumerate(a['feet']):
        arm=[I(e['physical'][17+3*foot+k])-I(e['physical'][8+k]) for k in range(3)]
        lever=[I(e['state'][k])+sum(body[k][v]*arm[v] for v in range(3))-I(point[1][k]) for k in range(3)]
        length=sum(abs(v) for v in lever);gap=sum(deck[k][2]*lever[k] for k in range(3));radius=radius_p+I(theta)*length
        gl,gu=bounds(gap);rl,ru=bounds(radius)
        assert scalar(stored['gap'][0])<=gl<=gu<=scalar(stored['gap'][1])
        assert bounds(length)[1]<=scalar(stored['lever_l1_upper'])
        assert ru<=scalar(stored['radius_upper'])
        # 独立必要筛查也须未排除；不借任意扩大的记录包络制造通过。
        compatible=compatible or gl<=ru
    assert compatible


def audit_model_exit_chain(e,previous):
    """跨实际请求重建预计状态；调用方另须将两侧绑定到真实ADOPT/物理步。"""
    scopes=('MEASURED_MODEL_EXIT_PRELOAD_REQUEST_ONLY','MEASURED_MODEL_EXIT_POST_REQUEST_ONLY')
    scope=e['continuation_witness_scope']
    if scope not in scopes:
        assert 'model_exit' not in e and 'preload_origin_time' not in e
        assert previous is None or previous['continuation_witness_scope'] not in scopes
        if e['mode']=='PRELOAD' and (previous is None or previous['mode']!='PRELOAD') and e['time']<e['target']-1e-10:
            identity=e['source_identity'];origin=identity['packet']['origin'];mean=identity['world_mean_pva']
            gap=min(projection(e['state'],e['physical'],mean,origin,e['time'],e['holds'],scalar(0),f)[0] for f in range(4))
            assert gap<=scalar(2e-12)
        return
    assert previous is not None and e['mode'] in ('PRELOAD','MEASURED_NORMAL_DAMPING')
    assert previous['governed']==e['previous'] and previous['governed'][1:]==[0.,0.,0.]
    assert abs(scalar(previous['time'])+scalar(previous['hold'])-scalar(e['time']))<=scalar(1e-10)
    if 'model_exit' in e:
        assert previous['mode'] in ['SOLVE','TAIL'] and previous['continuation_witness_scope']=='NOMINAL_CONTINUOUS_SOURCE_MEAN_ONLY'
        expected=e['model_exit']['expected_state'];x=previous['state'];r=rotation(x[6:10]);h=scalar(previous['hold'])
        assert expected[6:10]==x[6:10]
        for k in range(3):
            acceleration=(scalar(previous['physical'][1]) if k==2 else 0)-scalar(previous['governed'][0])/scalar(previous['physical'][0])*r[k][2]
            close(expected[k],scalar(x[k])+scalar(x[k+3])*h+acceleration*h*h/2,2e-12)
            close(expected[k+3],scalar(x[k+3])+acceleration*h,2e-12)
    else:
        assert previous['continuation_witness_scope']==scope
        assert e['preload_origin_time']==previous['preload_origin_time']
        if scope=='MEASURED_MODEL_EXIT_POST_REQUEST_ONLY':
            assert e['damping_end_s']==previous['damping_end_s']


def nominal_foot_points(state,physical,identity,time,*,penetration_band):
    """按原请求时钟核四足的名义甲板坐标和几何门。"""
    x,p=list(map(scalar,state)),list(map(scalar,physical));body=rotation(x[6:10])
    origin=identity['packet']['origin']
    values,(deck,_)=mean_state(identity['world_mean_pva'],scalar(time)-scalar(origin))
    assert sum(deck[j][2]*body[j][2] for j in range(3))<scalar(-.5)
    points=[]
    for foot in range(4):
        arm=[p[17+3*foot+k]-p[8+k] for k in range(3)]
        lever=[x[j]+sum(body[j][k]*arm[k] for k in range(3))-values[j][0] for j in range(3)]
        point=[sum(deck[j][k]*lever[j] for j in range(3)) for k in range(3)]
        assert abs(point[0])<=p[29] and abs(point[1])<=p[30] and point[2]>=-scalar(penetration_band), 'UNSAFE_MEASURED_FOOTPRINT_OR_GAP'
        points.append(point)
    return points


def audit_normal_damping(e):
    """80位重建允许测量请求；不是接触或完整P可行证书。"""
    x,p=list(map(scalar,e['state'])),list(map(scalar,e['physical']))
    r=mp.matrix(rotation(x[6:10]));values,(d,nd)=mean_state(e['source_identity']['world_mean_pva'],
        scalar(e['time'])-scalar(e['source_identity']['packet']['origin']))
    d,nd=mp.matrix(d),mp.matrix(nd);n=d[:,2]
    arm=mp.matrix(p[11:14])-mp.matrix(p[8:11]);w=mp.matrix(e['omega'])
    cross=mp.matrix([w[1]*arm[2]-w[2]*arm[1],w[2]*arm[0]-w[0]*arm[2],w[0]*arm[1]-w[1]*arm[0]])
    lever=mp.matrix(x[:3])+r*arm-mp.matrix([values[j][0] for j in range(3)])
    velocity=mp.matrix(x[3:6])+r*cross-mp.matrix([values[j][1] for j in range(3)])
    alignment=(n.T*r[:,2])[0];assert alignment<scalar(-.5)
    gap=(n.T*lever)[0];speed=(n.T*velocity)[0]+(nd[:,2].T*lever)[0]
    upper=(p[0]*p[1]*d[2,2]+scalar(.1))/alignment
    raw=p[0]*(p[1]*d[2,2]+64*gap+16*speed+scalar(.1)/p[0])/alignment
    stored=e['normal_damping'];assert stored['frequency_radps']==8.
    for key,value in [('center_gap',gap),('center_speed',speed),('preload_upper',upper),('raw_feedback',raw)]:
        close(stored[key],value,2e-11)
    request=min(max(stored['raw_feedback'],0.),stored['preload_upper'])
    assert request>0. and e['raw_plan']==[request] and e['requested']==[request,0.,0.,0.]
    assert 'continuous' not in e and 'problem' not in e and 'tail_source_identity' not in e


def audit_evidence(e):
    assert e['runtime_qualified'] is False and e['uncertainty_set_modified'] is False
    assert e['reason']==''
    scope=e['continuation_witness_scope']
    damped=scope=='MEASURED_MODEL_EXIT_POST_REQUEST_ONLY'
    measured=damped or scope=='MEASURED_MODEL_EXIT_PRELOAD_REQUEST_ONLY'
    assert measured or scope=='NOMINAL_CONTINUOUS_SOURCE_MEAN_ONLY'
    if not measured:assert 'model_exit' not in e and 'preload_origin_time' not in e
    if measured:
        assert (e['mode']=='PRELOAD' or damped and e['mode']=='MEASURED_NORMAL_DAMPING')
        assert e['capture']+.020-1e-10<=e['preload_origin_time']<=e['capture']+.900
        assert e['preload_origin_time']<=e['time'] and e['time']+e['hold']<=e['capture']+1.+1e-10
        if damped:assert e['damping_end_s']==e['preload_origin_time']+4./8.
        if 'model_exit' in e:audit_model_exit(e)
    identity=e['source_identity'];mean=identity['world_mean_pva'];packet=identity['packet']
    reference=identity['continuous_reference']
    assert reference['world_mean_pva']==mean and reference['proof_prefix_sha256']==identity['proof_prefix_sha256']
    assert reference['epoch']==packet['epoch'] and reference['sequence']+1==packet['sequence']
    assert reference['origin_s']==packet['origin'] and reference['observation_time_s']==packet['observation']
    assert reference['artifact_sha256']==packet['artifact_sha256']
    assert len(packet['points'])==201 and identity['model']=='ORIGINAL_WORLD_QUADRATIC_B_RZ_YAW_RX_ROLL_RY_PITCH'
    for k,point in enumerate(packet['points']):
        assert point[0]==k/200. and len(point[7])==4 and all(v>=0 for v in point[7])
        values,(d,_,omega,alpha)=mean_state(mean,scalar(point[0]),second=True)
        for j in range(3):close(point[1+j],[v[j] for v in values[:3]])
        close(rotation(point[4]),d);close(point[5],omega);close(point[6],alpha)
    assert e['mode'] in ['SOLVE','TAIL','PRELOAD','MEASURED_NORMAL_DAMPING'] and 0<=e['selected_foot']<4
    if measured:nominal_foot_points(e['state'],e['physical'],identity,e['time'],penetration_band=.002)
    assert len(e['holds'])==len(e['raw_plan']) and e['holds'][0]==e['hold']
    if e['mode'] in ['SOLVE','TAIL']:check_schedule(e,e['holds'],e['target'])
    else:
        assert len(e['holds'])==1
        if e['mode']=='MEASURED_NORMAL_DAMPING':
            assert damped and e['time']<e['damping_end_s']-1e-10
            audit_normal_damping(e)
        else:
            if damped:assert e['time']>=e['damping_end_s']-1e-10
            close(e['raw_plan'][0],preload_at(e,0))
    matrices=intervals=0;valid=[]
    assert len(e['window']) in [0,16]
    if e['window']:
        gaps=[projection(e['state'],e['physical'],mean,packet['origin'],e['time'],e['holds'],scalar(0),f)[0] for f in range(4)]
        assert e['selected_foot']==min(range(4),key=gaps.__getitem__)
    recovering=any(w.get('candidate_method')=='FULL_QP_RECOVERY' for w in e['window'])
    if recovering:assert all(w.get('candidate_method')=='FULL_QP_RECOVERY' and not w['initial_candidate']['valid'] for w in e['window'])
    for i,w in enumerate(e['window'],3):
        assert w['N']==i
        count,segments=audit_window(e,w);matrices+=count;intervals+=segments
        if w['valid']:valid.append(w['target'])
    if e['window']:assert valid and e['target']==min(valid)
    if 'reused_window_qp' in e:
        assert e['reused_window_qp'] is True and recovering and e['mode']=='SOLVE'
        selected=next(w for w in e['window'] if w['valid'])
        assert all(e[k]==selected[k] for k in ['holds','problem','continuous'])
        assert all(e[k]==value for k,value in selected['qp'].items())
    if e['mode']=='SOLVE':
        assert e['holds']==e['problem']['holds']
        P,q,A,l,u=problem(e,e['problem']);matrices+=1;x=mp.matrix(e['x']);y=mp.matrix(e['y']);ax=A*x
        assert max(0,max(l[i]-ax[i] for i in range(len(l))),max(ax[i]-u[i] for i in range(len(l))))<=scalar(1e-8)
        assert max(map(abs,P*x+q+A.T*y))<=scalar(1e-8)
        for i in range(len(l)):
            if l[i]!=u[i]:assert abs(y[i]*(ax[i]-(u[i] if y[i]>=0 else l[i])))<=scalar(1e-8)
        assert e['raw_plan']==e['x']
    if e['mode'] in ['SOLVE','TAIL']:
        intervals+=audit_continuous(e,e['continuous'],e['holds'],e['raw_plan'])
    assert e['requested'][0]==e['raw_plan'][0]
    actual=govern(e['previous'],e['requested'][0],e['hold']);assert e['requested'][1:]==[0.,0.,0.] and actual==e['governed']
    return dict(pass_=True,source_nodes=201,matrices=matrices,intervals=intervals,
                continuous_nominal_witnesses=len(valid),source_mathematics_independently_verified=False,
                full_functional_pass=False,runtime_qualified=False)


def audit_final_cache_hold(a,previous):
    """80位/精确时间核有限缓存许可；真实ADOPT/owner/Source当前性与13D由外层另绑定。"""
    assert a['schema']=='observed_final_preload_cache_hold_v1' and a['valid'] is True
    assert a['new_adoption'] is False and a['source_future_claim'] is False
    assert a['scope']=='ALREADY_ADOPTED_PRELOAD_CACHE_ONLY_NOT_FUTURE_SOURCE_OR_CONTACT_CERTIFICATE'
    assert previous['mode']=='PRELOAD' and previous['reason']==''
    assert previous['continuation_witness_scope']=='MEASURED_MODEL_EXIT_POST_REQUEST_ONLY'
    audit_evidence(previous)
    time,capture,end,hold,created=(a[k] for k in ['time','capture','end','hold','cache_time'])
    assert all(type(v) in (int,float) and math.isfinite(v) for v in [time,capture,end,hold,created])
    assert hold==.05 and end==capture+1. and abs(time-(capture+.95))<=1e-10
    assert abs(end-time-.05)<=1e-10 and previous['capture']==capture
    assert created==previous['time']==a['prior_request_time'] and previous['hold']==.05
    assert abs(time-(previous['time']+previous['hold']))<=1e-10
    assert a['prior_mode']=='PRELOAD' and a['preload_origin_time']==previous['preload_origin_time']
    assert a['damping_end_s']==previous['damping_end_s'] and time>=a['damping_end_s']
    age=F(end)-F(created)
    assert 0<=age<=F(.1) and a['maximum_cache_age_s']==.1
    assert F(a['cache_age_at_end_s'])==age
    cache=a['cache'];assert cache==previous['governed'] and cache[1:]==[0.,0.,0.] and 0<cache[0]<=30.
    assert govern(cache,cache[0],hold)==cache
    identity=a['source_identity'];assert identity==previous['source_identity']
    packet=identity['packet'];origin=packet['origin']
    horizon=min(packet['points'][-1][0],*[channel[1] for channel in packet['channels']])
    assert 0<horizon<=1. and a['source_origin']==origin and a['source_horizon']==horizon
    assert a['source_end']==origin+horizon and 0<=F(time)-F(origin)<=F(horizon)
    assert 0<=F(capture+.9)-F(origin)<=F(horizon) and F(end)-F(origin)>F(horizon)
    state=a['state'];omega=a['omega'];physical=previous['physical']
    assert len(state)==10 and len(omega)==3 and len(physical)==33
    assert all(type(v) in (int,float) and math.isfinite(v) for v in state+omega+physical)
    assert abs(mp.sqrt(sum(scalar(v)**2 for v in state[6:10]))-1)<=scalar(1e-8)
    assert len(a['feet'])==4
    for stored,point in zip(a['feet'],nominal_foot_points(state,physical,identity,time,penetration_band=.001)):
        close(stored,point,2e-12)
    return dict(pass_=True,cache_hold_permission_only=True,source_future_claim=False,
        new_adoption=False,full_functional_pass=False,continuous_dwell_certificate=False)


def audit_corruptions(original):
    """损坏矩阵、来源、根与实际命令必须被独立重算拒绝；不制造新的正证书。"""
    rejected=[]
    faults=['matrix','four_foot_constants','minimum_foot','source_model','interval',
                  'missing_monotone_parent','wrong_actual_command','wrong_target','wrong_window','wrong_primal',
                  'locked_foot','problem_foot','top_holds','continuous_holds','first_hold','appended_preload']
    if original['window']:faults.append('candidate_holds')
    recovery=next((i for i,w in enumerate(original['window']) if w.get('candidate_method')=='FULL_QP_RECOVERY' and w['valid']),None)
    if recovery is not None:
        faults+=['recovery_dual','recovery_raw','recovery_governed','recovery_original_problem','recovery_original_rejection','recovery_method']
    unsolved=next((i for i,w in enumerate(original['window']) if w['reason']=='FULL_QP_NOT_SOLVED'),None)
    if unsolved is not None:faults.append('recovery_missing_solve')
    missing_root=next((i for i,w in enumerate(original['window']) if not w['valid'] and 'continuous' in w),None)
    if missing_root is not None:faults.append('candidate_missing_continuous')
    if original.get('reused_window_qp'):faults.append('recovery_solve_identity')
    for fault in faults:
        e=copy.deepcopy(original);n=len(e['problem']['holds'])
        if fault=='matrix':e['problem']['A'][2*n][0]+=.001
        elif fault=='four_foot_constants':e['problem']['gap_constants'][0][0]+=.001
        elif fault=='minimum_foot':e['problem']['minimum_feet'][0]=(e['problem']['minimum_feet'][0]+1)%4
        elif fault=='source_model':e['source_identity']['world_mean_pva'][2][1]+=.001
        elif fault=='interval':
            pair=e['continuous']['intervals'][0]['feet'][0]['rho'][0];pair[1]=pair[0]
        elif fault=='missing_monotone_parent':
            e['continuous']['intervals']=[r for r in e['continuous']['intervals'] if r['status']!='MONOTONE_ROOT_ISOLATION']
        elif fault=='wrong_actual_command':e['continuous']['governed_plan'][0]+=.001
        elif fault=='wrong_target':e['target']+=.05
        elif fault=='wrong_window':e['continuous']['first_upper']=e['capture']+.901
        elif fault=='wrong_primal':e['x'][0]+=.001
        elif fault=='locked_foot':e['selected_foot']=(e['selected_foot']+1)%4
        elif fault=='problem_foot':e['problem']['selected_foot']=(e['selected_foot']+1)%4
        elif fault=='top_holds':e['holds']=[.001]*len(e['holds'])
        elif fault=='continuous_holds':e['continuous']['holds'][0]+=.001
        elif fault=='first_hold':e['hold']+=.001
        elif fault=='candidate_holds':e['window'][0]['holds'][0]+=.001
        elif fault=='recovery_dual':e['window'][recovery]['qp']['y'][0]+=.001
        elif fault=='recovery_raw':e['window'][recovery]['qp']['x'][0]+=.001
        elif fault=='recovery_governed':e['window'][recovery]['governed_plan'][0]+=.001
        elif fault=='recovery_original_problem':e['window'][recovery]['initial_candidate']['problem']['q'][0]+=.001
        elif fault=='recovery_original_rejection':e['window'][recovery]['initial_candidate']['valid']=True
        elif fault=='recovery_method':e['window'][recovery]['candidate_method']='UNKNOWN'
        elif fault=='recovery_missing_solve':e['window'][unsolved].pop('qp')
        elif fault=='candidate_missing_continuous':e['window'][missing_root].pop('continuous')
        elif fault=='recovery_solve_identity':e['solve_s']+=.001
        else:e['continuous']['requested_plan'][-1]+=.01
        try:audit_evidence(e)
        except (AssertionError,KeyError):rejected.append(fault)
        else:raise AssertionError('failed to reject '+fault)
    return rejected


def audit_preload_corruption(original):
    assert original['mode']=='PRELOAD'
    e=copy.deepcopy(original)
    for values in [e['raw_plan'],e['requested'],e['governed']]:values[0]+=.01
    try:audit_evidence(e)
    except AssertionError:return 'wrong_preload_with_matching_command'
    raise AssertionError('failed to reject wrong preload with matching command')


if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('--evidence',type=Path,nargs='+',required=True)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    evidence=[json.loads(path.read_text()) for path in args.evidence]
    reports=[dict(path=str(path),**audit_evidence(e)) for path,e in zip(args.evidence,evidence)]
    rejected=audit_corruptions(next(e for e in evidence if e['mode']=='SOLVE'))
    preload_rejected=[audit_preload_corruption(e) for e in evidence if e['mode']=='PRELOAD']
    with args.output.open('x') as output:json.dump(dict(pass_=True,reports=reports,rejected_corruptions=rejected,
        rejected_preload_corruptions=preload_rejected),output,indent=2)
    print(json.dumps(reports))

"""独立80位矩阵/原governor与有向区间重建；不调用被测C++或放宽物理门。"""
import argparse
import json
import math
import copy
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


def rotation(q):
    w,x,y,z=map(scalar,q);n=w*w+x*x+y*y+z*z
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


def audit_evidence(e):
    assert e['runtime_qualified'] is False and e['uncertainty_set_modified'] is False
    assert e['reason']=='' and e['continuation_witness_scope']=='NOMINAL_CONTINUOUS_SOURCE_MEAN_ONLY'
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
    assert e['mode'] in ['SOLVE','TAIL','PRELOAD'] and 0<=e['selected_foot']<4
    assert len(e['holds'])==len(e['raw_plan']) and e['holds'][0]==e['hold']
    if e['mode']!='PRELOAD':check_schedule(e,e['holds'],e['target'])
    else:
        assert len(e['holds'])==1
        close(e['raw_plan'][0],preload_at(e,0))
    matrices=intervals=0;valid=[]
    assert len(e['window']) in [0,16]
    if e['window']:
        gaps=[projection(e['state'],e['physical'],mean,packet['origin'],e['time'],e['holds'],scalar(0),f)[0] for f in range(4)]
        assert e['selected_foot']==min(range(4),key=gaps.__getitem__)
    for i,w in enumerate(e['window'],3):
        assert w['N']==i and w['target']==e['capture']+.05*i
        assert w['holds']==[.03]+[.05]*(i-1)
        check_schedule(e,w['holds'],w['target'])
        if 'problem' not in w:continue
        assert w['holds']==w['problem']['holds']
        P,q,A,l,u=problem(e,w['problem']);matrices+=1;n=len(w['holds'])
        prefix=[];old=e['previous'].copy()
        while old[0]>w['problem']['preload'] and len(prefix)<n-3:
            h=w['holds'][len(prefix)];demand=max(float.fromhex('0x1.0p-1022'),old[0]-3.*h/.05)
            old=govern(old,demand,h);prefix.append(old[0])
        assert prefix==w.get('prefix',[])
        if 'x' in w:
            x=mp.matrix(w['x']);rows=[3*n-1,3*n,3*n+1]
            B=mp.matrix([list(A[i,:]) for i in rows]);target=mp.matrix([l[i] for i in rows])
            for j,v in enumerate(w['prefix']):
                B=mp.matrix(B.tolist()+[[scalar(1)/30 if k==j else scalar(0) for k in range(n)]])
                target=mp.matrix(list(target)+[scalar(v)/30])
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
                if w['reason']=='NO_SUFFICIENT_ENDPOINT_WITNESS':assert residual>scalar(1e-8) or middle<0
        if w['valid']:
            intervals+=audit_continuous(e,w['continuous'],w['holds'],w['x']);valid.append(w['target'])
    if e['window']:assert valid and e['target']==min(valid)
    if e['mode']=='SOLVE':
        assert e['holds']==e['problem']['holds']
        P,q,A,l,u=problem(e,e['problem']);matrices+=1;x=mp.matrix(e['x']);y=mp.matrix(e['y']);ax=A*x
        assert max(0,max(l[i]-ax[i] for i in range(len(l))),max(ax[i]-u[i] for i in range(len(l))))<=scalar(1e-8)
        assert max(map(abs,P*x+q+A.T*y))<=scalar(1e-8)
        for i in range(len(l)):
            if l[i]!=u[i]:assert abs(y[i]*(ax[i]-(u[i] if y[i]>=0 else l[i])))<=scalar(1e-8)
        assert e['raw_plan']==e['x']
    if e['mode']!='PRELOAD':
        intervals+=audit_continuous(e,e['continuous'],e['holds'],e['raw_plan'])
    assert e['requested'][0]==e['raw_plan'][0]
    actual=govern(e['previous'],e['requested'][0],e['hold']);assert e['requested'][1:]==[0.,0.,0.] and actual==e['governed']
    return dict(pass_=True,source_nodes=201,matrices=matrices,intervals=intervals,
                continuous_nominal_witnesses=len(valid),source_mathematics_independently_verified=False,
                full_functional_pass=False,runtime_qualified=False)


def audit_corruptions(original):
    """损坏矩阵、来源、根与实际命令必须被独立重算拒绝；不制造新的正证书。"""
    rejected=[]
    faults=['matrix','four_foot_constants','minimum_foot','source_model','interval',
                  'missing_monotone_parent','wrong_actual_command','wrong_target','wrong_window','wrong_primal',
                  'locked_foot','problem_foot','top_holds','continuous_holds','first_hold','appended_preload']
    if original['window']:faults.append('candidate_holds')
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
        else:e['continuous']['requested_plan'][-1]+=.01
        try:audit_evidence(e)
        except AssertionError:rejected.append(fault)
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

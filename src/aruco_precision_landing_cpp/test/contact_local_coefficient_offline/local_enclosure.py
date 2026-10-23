"""One certified local-coefficient pass; native joint derivatives, no control/GT."""
import math,sys
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_retained_halfspace_offline'))
from retained_halfspace import I,rows,remainder,matrix,lp,EnclosureFailure,bound,sparse,outward,gap
TAUS=(.05,.25,1.)


def rounded_face(coefficients,rhs):
    coefficients=list(map(F,coefficients));q=np.array([float(x)for x in coefficients]);padding=sum((abs(x-F(y))for x,y in zip(coefficients,q)),F(0));return q,outward(F(rhs)+padding,1)
def local_faces(ranges,gamma):
    faces=[];bounds=[];g=F(gamma)
    for j,k,(lower,upper)in zip([2,3],[4,5],ranges):
        l,u=F(lower),F(upper)
        for sign,rhs in [(1,u),(-1,-l)]:
            q=[F(0)]*7;q[j]=F(sign);a,b=rounded_face(q,rhs);faces.append(a);bounds.append(b)
        for c,e,v,rhs in [(-g,-1,g*l,-g*l),(g,-1,g*u,g*u),(g,1,-g*u,g*u),(-g,1,-g*l,-g*l)]:
            q=[F(0)]*7;q[j]=c;q[k]=F(e);q[6]=v;a,b=rounded_face(q,rhs);faces.append(a);bounds.append(b)
    return np.array(faces),np.array(bounds)
def amplitude_cap(prior,ranges):
    c,d=[max(abs(l),abs(u))for l,u in ranges];return min(prior,float((I(prior)*(I(c).square()+I(d).square()).root()).hi))
def derivative_rows(spec,origin,taus=TAUS):
    t=I(origin)+I(np.asarray(taus));s=t-I(spec['reference']);g=rows(s,spec['frequency'],spec['harmonic']);objectives=[];padding=[]
    for derivative in range(3):
        columns=[];error=I(np.zeros(len(taus)))
        for j,scale in enumerate(spec['scale']):
            item=g[derivative][j]*I(scale)if j<6 else I(np.zeros(len(taus)));middle=np.broadcast_to(item.midpoint(),s.lo.shape);columns.append(middle);error=error+I((item-I(middle)).magnitude())
        objectives.append(np.stack(columns,axis=-1));padding.append((error+I(remainder(s,spec['radius'],spec['amplitude'],derivative))+I(2e-10)).hi)
    return np.stack(objectives),np.stack(padding)
def combined_direction(spec,origin,tau,weights):
    weights=np.asarray(weights,float)
    if weights.shape!=(3,)or not np.isfinite(weights).all()or not math.isfinite(tau)or not 0<=tau<=1:raise ValueError('invalid joint native direction')
    s=I(origin)+I(tau)-I(spec['reference']);g=rows(s,spec['frequency'],spec['harmonic']);q=[];padding=I()
    for j,scale in enumerate(spec['scale']):
        item=sum((I(weights[k])*g[k][j]*I(scale)for k in range(3)),I())if j<6 else I();middle=float(item.midpoint());q.append(middle);padding=padding+I((item-I(middle)).magnitude())
    for k in range(3):padding=padding+I(abs(weights[k]))*(I(remainder(s,spec['radius'],spec['amplitude'],k))+I(2e-10))
    return np.array(q),float(padding.hi),I(weights[0])*I(spec['offset'])
def coefficient_ranges(a,b,events):
    ranges=[];certificates=[]
    for j in [2,3]:
        q=np.eye(7)[j];limits=[];proofs=[]
        for sign in [-1.,1.]:
            result=lp(-sign*q,a,b,[(-1.,1.)]*7,'coefficient_support',events);weights=sparse(result.ineqlin.marginals);limits.append(outward(bound(a,b,[1.]*7,weights,sign*q),1));proofs.append(weights)
        lower=max(-1.,-limits[0]);upper=min(1.,limits[1]);ranges.append([lower,upper]);certificates.append({'coordinate':j,'lower':lower,'upper':upper,'dual':proofs})
    return ranges,certificates
def refined_matrix(history,spec,ranges):
    if any(l>u for l,u in ranges):return *matrix(history,spec),dict(spec),True
    updated=dict(spec,amplitude=amplitude_cap(spec['amplitude'],ranges));a,b=matrix(history,updated);extra,rhs=local_faces(ranges,spec['product_factor']);return np.r_[a,extra],np.r_[b,rhs],updated,False
def nominal_reference(history,spec,origin,target,events):
    s=I(np.array(history['times']))-I(spec['reference']);g=rows(s,spec['frequency'],spec['harmonic'])[0];n=4 if spec['harmonic']else 2;columns=[];error=I(np.zeros(len(history['times'])))
    for j in range(n):
        value=g[j]*I(spec['scale'][j]);middle=np.broadcast_to(value.midpoint(),s.lo.shape);columns.append(middle);error=error+I((value-I(middle)).magnitude())
    x=np.stack(columns,axis=-1);y=I(np.array(history['values']))-I(spec['offset']);eps=I(np.array(history['errors']))+error;b=np.r_[(y+eps).hi,(-y+eps).hi];a=np.r_[x,-x]
    result=lp(np.r_[np.zeros(n),1.],np.c_[a,-np.ones(len(b))],b,[(-1.,1.)]*n+[(None,None)],'nominal_reference',events);coeff=np.zeros(4);coeff[:n]=result.x[:n]*np.array(spec['scale'][:n]);curve={'reference':spec['reference'],'offset':spec['offset'],'frequency':spec['frequency'],'harmonic':spec['harmonic'],'coefficients':coeff.tolist(),'phase_value':float(result.fun)}
    value=curve_values(curve,[origin+.05])[0,0];curve['coefficients'][0]+=target-value;return curve
def curve_values(curve,absolute_times):
    s=np.array(absolute_times)-curve['reference'];a,b,c,d=curve['coefficients'];w=curve['frequency'];out=np.zeros((len(s),3));out[:,0]=curve['offset']+a+b*s;out[:,1]=b
    if curve['harmonic']:
        out[:,0]+=c*np.sin(w*s)+d*(np.cos(w*s)-1);out[:,1]+=w*c*np.cos(w*s)-w*d*np.sin(w*s);out[:,2]=-w*w*c*np.sin(w*s)-w*w*d*np.cos(w*s)
    return out
def refine_axis(history,old,origin):
    if not old['complete']or len(old['nodes'])>8191 or old['frontier']:raise ValueError('incomplete parent partition')
    if len(history['times'])<4 or len(history['times'])!=len(history['values'])or len(history['times'])!=len(history['errors'])or not np.isfinite(np.r_[history['times'],history['values'],history['errors'],origin]).all()or min(history['errors'])<=0:raise ValueError('invalid history')
    if any(t>=u for t,u in zip(history['times'],history['times'][1:]))or history['times'][-1]>origin or origin-history['times'][0]>30.+1e-9 or old['origin']!=origin:raise ValueError('noncausal or mismatched history')
    if not old['leaves']or len(set(old['leaves']))!=len(old['leaves'])or any(i not in range(len(old['nodes']))or old['nodes'][i]['kind']!='OUTER_LEAF'for i in old['leaves']):raise ValueError('invalid parent leaves')
    nodes=[];kept=[];lower=np.full((3,3),np.inf);upper=-lower.copy();current=None
    try:
        for index in old['leaves']:
            current=index;parent=old['nodes'][index];spec=parent['spec'];a,b=matrix(history,spec);events=[];record={'parent_leaf':index,'events':events};nodes.append(record)
            if spec['harmonic']:
                ranges,coefficients=coefficient_ranges(a,b,events);a,b,used,fallback=refined_matrix(history,spec,ranges);record.update(coefficients=coefficients,ranges=ranges,cap=used['amplitude'],coefficient_contradiction_fallback=fallback)
            else:used=dict(spec);record.update(coefficients=[],ranges=[],cap=0.,coefficient_contradiction_fallback=False)
            n=len(used['scale']);phase=lp(np.r_[np.zeros(n),1.],np.c_[a,-np.ones(len(b))],b,[(-1.,1.)]*n+[(None,None)],'refined_phase1',events);weights=sparse(phase.ineqlin.marginals);certificate=bound(a,b,[1.]*n,weights);record.update(phase_value=float(phase.fun),phase_dual=weights)
            if certificate is not None and certificate>F(1e-10):record.update(kind='EXACT_DUAL_PRUNED',phase_lower=outward(certificate,-1));continue
            record.update(kind='RETAINED',support=[]);q,pad=derivative_rows(used,origin)
            for derivative in range(3):
                for k,tau in enumerate(TAUS):
                    limits=[];proofs=[]
                    for sign in [-1.,1.]:
                        objective=q[derivative,k];result=lp(-sign*objective,a,b,[(-1.,1.)]*n,'refined_future_support',events);dual=sparse(result.ineqlin.marginals);limits.append(outward(bound(a,b,[1.]*n,dual,sign*objective)+F(pad[derivative,k]),1));proofs.append(dual)
                    value=I(-limits[0],limits[1])+I(used['offset']if derivative==0 else 0.);lo,hi=float(value.lo),float(value.hi);lower[derivative,k]=min(lower[derivative,k],lo);upper[derivative,k]=max(upper[derivative,k],hi);record['support'].append({'derivative':derivative,'tau':tau,'lower':lo,'upper':hi,'dual':proofs})
            kept.append(len(nodes)-1)
        if not kept:return {'complete':False,'reason':'EMPTY_REFINED_OUTER_CLASS','nodes':nodes,'parent_leaves':old['leaves']}
        best=min(kept,key=lambda i:nodes[i]['phase_value']);node=nodes[best];spec=dict(old['nodes'][node['parent_leaf']]['spec']);curve=nominal_reference(history,spec,origin,float(lower[0,0]/2+upper[0,0]/2),node['events']);mean=curve_values(curve,[origin+t for t in TAUS]).T
    except EnclosureFailure as error:return {'complete':False,'reason':'OPERATIONAL_FAILURE','failure':error.details,'nodes':nodes,'current_parent_leaf':current,'parent_leaves':old['leaves']}
    return {'complete':True,'nodes':nodes,'kept':kept,'parent_leaves':old['leaves'],'lower':lower.tolist(),'upper':upper.tolist(),'curve':curve,'mean':mean.tolist()}
def rotation_motion(mean):
    yaw,r,p=mean[3:,0];yd,rd,pd=mean[3:,1];ydd,rdd,pdd=mean[3:,2];l=np.diag([1.,-1.,-1.]);rz=Rotation.from_euler('z',yaw).as_matrix();rx=Rotation.from_euler('x',r).as_matrix();ry=Rotation.from_euler('y',p).as_matrix();ez=np.array([0.,0.,1.]);a=rz@np.array([1.,0.,0.]);b=rz@rx@np.array([0.,1.,0.]);rotation=l@rz@rx@ry;omega=l@(yd*ez+rd*a+pd*b);alpha=l@(ydd*ez+rdd*a+pdd*b+rd*yd*np.cross(ez,a)+pd*yd*np.cross(ez,b)+pd*rd*np.cross(a,b));return rotation,omega,alpha
def forecasts(axes,origin):
    if not all(x['complete']for x in axes):return []
    mean=np.transpose(np.array([x['mean']for x in axes]),(2,0,1));bounds=np.stack((np.transpose(np.array([x['lower']for x in axes]),(2,0,1)),np.transpose(np.array([x['upper']for x in axes]),(2,0,1))),axis=-1);budgets=gap(mean,bounds);out=[]
    for k,tau in enumerate(TAUS):
        radius=(I(bounds[k,:,:,0],bounds[k,:,:,1])-I(mean[k])).magnitude();rotation,omega,alpha=rotation_motion(mean[k]);position=sum((I(x).square()for x in radius[:3,0]),I()).root();velocity=sum((I(x).square()for x in radius[:3,1]),I()).root();angle=sum((I(x)for x in radius[3:,0]),I());rate=sum((I(x)for x in radius[3:,1]),I())+(I(abs(mean[k,4,1]))+I(abs(mean[k,5,1])))*I(radius[3,0])+I(abs(mean[k,5,1]))*I(radius[4,0]);balls=[float((x+I(2e-10)).hi)for x in [position,velocity,angle,rate]];quaternion=np.roll(Rotation.from_matrix(rotation).as_quat(),1)
        out.append({'tau':tau,'native_mean_value_d1_d2':mean[k].tolist(),'native_lower_value_d1_d2':bounds[k,:,:,0].tolist(),'native_upper_value_d1_d2':bounds[k,:,:,1].tolist(),'mean_rotation_wxyz':quaternion.tolist(),'mean_omega_coasting_axes':omega.tolist(),'mean_alpha_coasting_axes':alpha.tolist(),'conservative_state_balls':balls,'ideal_gap_budget_m':float(budgets[k]),'inside_original_task':origin+tau<=1030.,'ideal_point_sufficient':bool(origin+tau<=1030. and budgets[k]<.005)})
    return out

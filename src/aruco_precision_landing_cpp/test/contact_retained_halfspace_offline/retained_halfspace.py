"""Development-only value supports retaining every observation halfspace."""
import math,sys,time
from pathlib import Path
from fractions import Fraction as F
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_bounded_harmonic_offline'))
from bounded_harmonic import bound,outward,sparse
from lifted_enclosure import lp,EnclosureFailure,geometry
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_joint_strip_offline'))
from independent_intervals import I,rows,remainder,sincos,gap

TAUS=(.05,.25,1.)
AMPLITUDE=(0.,0.,1.,0.,.35,.35)
DRIFT=(8.,8.,8.,4.,3.,3.)
PAD=2e-10


def angular_errors(yaw,roll):
    rho=I(3.).root()*.003;norm=(I(3.).root()*rho).hi
    sn,cs=sincos(I(yaw-.010,yaw+.010));support=I(sn.magnitude())+I(cs.magnitude())
    path=min(float((I(.35)+I(norm)).hi),float((I(abs(roll))+I(.010)).hi));sn,cs=sincos(I(path))
    return [float(x.hi)for x in [rho*(1+sn/cs*support)+PAD,rho*support+PAD,rho*support/cs+PAD]]


def histories(raw):
    """Retain all available channels; only ambiguous yaw starts a new phase."""
    if not raw:raise ValueError('empty input prefix')
    axes=[{'times':[],'values':[],'errors':[]}for _ in range(6)];previous=None;first=None;last_visible=None;last_yaw=None;generation=0
    for row in raw:
        t=float(row['time_s']);available=int(row['available'])
        if not math.isfinite(t)or available not in [0,1]or(previous is not None and t<=previous):raise ValueError('invalid input clock/availability')
        previous=t
        if not available:continue
        p=np.array([float(row['rel_p'+k])for k in 'xyz']);body=np.array([float(row['uav_p'+k])for k in 'xyz']);velocity=np.array([float(row['uav_v'+k])for k in 'xyz']);q=np.array([float(row[k])for k in ['qx','qy','qz','qw']])
        if not np.isfinite(np.r_[p,body,velocity,q]).all()or abs(np.linalg.norm(q)-1.)>1e-10:raise ValueError('invalid observation')
        m=np.diag([1.,-1.,-1.])@Rotation.from_quat(q).as_matrix();roll=math.asin(float(np.clip(m[2,1],-1,1)));pitch=math.atan2(-m[2,0],m[2,2]);yaw=math.atan2(-m[0,1],m[1,1])
        if abs(roll)>.36 or abs(pitch)>.36:raise ValueError('outside observation chart')
        if first is None:first=(t,body,velocity)
        if t-first[0]>30.+1e-9:raise ValueError('outside original history domain')
        values=[];errors=[]
        for j in range(3):
            value=I(p[j])+I(body[j])-I(first[1][j])-I(first[2][j])*(I(t)-I(first[0]));middle=float(value.midpoint());values.append(middle)
            errors.append(float((I(3.).root()*I(.015 if j==2 else .01)+I((value-I(middle)).magnitude())+I(PAD)).hi))
        errors+=angular_errors(yaw,roll)
        if last_visible is not None:
            if float((I(4.)*(I(t)-I(last_visible))+I(.020)).hi)>=math.pi:axes[3]={'times':[],'values':[],'errors':[]};generation+=1
            else:yaw+=2*math.pi*round((last_yaw-yaw)/(2*math.pi))
        values+=[yaw,roll,pitch]
        for axis,value,error in zip(axes,values,errors):axis['times'].append(t);axis['values'].append(value);axis['errors'].append(error)
        last_yaw=yaw;last_visible=t
    if first is None:raise ValueError('no available observations')
    return {'axes':axes,'origin':previous,'generation':generation,'first_time':first[0],'first_body':first[1].tolist(),'first_velocity':first[2].tolist(),'last_visible':last_visible,'ready':all(len(x['times'])>=20 for x in axes)and previous-last_visible<=1.}


def coupled_caps(factor=1.):
    a=[];b=[]
    for coefficient,product in [(2,4),(3,5)]:
        for sign in [-1.,1.]:
            for side in [-1.,1.]:
                # McCormick facets retain the same frequency-offset variable 6.
                row=np.zeros(7);row[product]=side;row[coefficient]=sign*factor;row[6]=-side*sign*factor;a.append(row);b.append(factor)
    for c in [-1.,1.]:
        for d in [-1.,1.]:
            row=np.zeros(7);row[2]=c;row[3]=d;a.append(row);b.append(float(I(2.).root().hi))
    return np.array(a),np.array(b)


def specification(history,axis,interval):
    times=history['times'];reference=(times[0]+times[-1])/2;amplitude=AMPLITUDE[axis];drift=DRIFT[axis]
    harmonic=amplitude>0;w,radius=geometry(interval)if harmonic else(0.,0.)
    width=float((I(history['errors'][0])+I(drift)*I((I(reference)-I(times[0])).magnitude())+I(2*amplitude)).hi)
    power=math.ldexp(1.,math.frexp(radius)[1])if harmonic else 1.
    scale=[width,drift]+([amplitude,amplitude,amplitude*power,amplitude*power,radius]if harmonic else[])
    return {'reference':reference,'offset':history['values'][0],'amplitude':amplitude,'scale':scale,'frequency':w,'radius':radius,'harmonic':harmonic,'product_factor':radius/power}


def direction(spec,times):
    s=I(np.asarray(times))-I(spec['reference']);g=rows(s,spec['frequency'],spec['harmonic'])[0];n=len(spec['scale']);columns=[];error=I(np.zeros_like(s.lo))
    for j in range(n):
        item=g[j]*I(spec['scale'][j])if j<6 else I(np.zeros_like(s.lo));middle=item.midpoint();columns.append(np.broadcast_to(middle,s.lo.shape));error=error+I((item-I(middle)).magnitude())
    return np.stack(columns,axis=-1),(I(remainder(s,spec['radius'],spec['amplitude'],0))+error).hi


def matrix(history,spec):
    objective,pad=direction(spec,history['times']);y=I(np.asarray(history['values']))-I(spec['offset']);epsilon=I(np.asarray(history['errors']))+I(pad)
    a=np.concatenate((objective,-objective));b=np.r_[(y+epsilon).hi,(-y+epsilon).hi]
    if spec['harmonic']:
        cap,rhs=coupled_caps(spec['product_factor']);a=np.concatenate((a,cap));b=np.r_[b,rhs]
    return a,b


def future_direction(spec,origin,tau):
    # Keep addition uncertainty before translating to the local reference.
    t=I(origin)+I(tau);middle=float(t.midpoint());q,pad=direction(spec,[middle])
    if float(t.hi)>float(t.lo):
        s=t-I(spec['reference']);g=rows(s,spec['frequency'],spec['harmonic'])[0];q=[];error=I()
        for j,scale in enumerate(spec['scale']):
            v=g[j]*I(scale)if j<6 else I();m=float(v.midpoint());q.append(m);error=error+I((v-I(m)).magnitude())
        return np.array(q),float((I(remainder(s,spec['radius'],spec['amplitude'],0))+error+I(PAD)).hi)
    return q[0],float((I(pad[0])+I(PAD)).hi)


def solve_axis(history,axis,origin,max_nodes=8191,max_depth=15):
    if axis not in range(6)or len(history['times'])<4 or len(history['times'])!=len(history['values'])or len(history['times'])!=len(history['errors'])or not isinstance(max_nodes,int)or not 1<=max_nodes<=8191 or not isinstance(max_depth,int)or not 0<=max_depth<=15:raise ValueError('invalid history/resource contract')
    if any(t>=u for t,u in zip(history['times'],history['times'][1:]))or history['times'][-1]>origin:raise ValueError('noncausal history')
    if not np.isfinite(np.r_[history['times'],history['values'],history['errors'],origin]).all()or min(history['errors'])<=0:raise ValueError('invalid values')
    if origin-history['times'][0]>30.+1e-9:raise ValueError('outside original history domain')
    amplitude=AMPLITUDE[axis];frontier=[((.1,3.),0)]if amplitude else[(None,0)];nodes=[];leaves=[];lower=np.full(3,np.inf);upper=-lower.copy();interval=None;depth=0
    try:
        while frontier and len(nodes)<max_nodes:
            interval,depth=frontier.pop();spec=specification(history,axis,interval);a,b=matrix(history,spec);n=len(spec['scale']);events=[]
            phase=lp(np.r_[np.zeros(n),1.],np.column_stack((a,-np.ones(len(b)))),b,[(-1.,1.)]*n+[(None,None)],'phase1',events)
            dual=sparse(phase.ineqlin.marginals);certificate=bound(a,b,[1.]*n,dual);node={'interval':interval,'depth':depth,'spec':spec,'phase_value':float(phase.fun),'events':events};nodes.append(node)
            if certificate is not None and certificate>F(1e-10):node.update(kind='EXACT_DUAL_PRUNED',dual=dual,lower=outward(certificate,-1));continue
            largest=max([abs(F(t)-F(spec['reference']))for t in history['times']]+[abs(F(origin)+F(tau)-F(spec['reference']))for tau in TAUS]);resolution=F(amplitude)*F(spec['radius'])**2*largest**2/2<=F(min(history['errors']))/64
            if amplitude and not resolution and depth<max_depth:
                node['kind']='SPLIT';w=spec['frequency'];frontier.extend([((w,interval[1]),depth+1),((interval[0],w),depth+1)]);continue
            node.update(kind='OUTER_LEAF',stop='NOISE_RESOLUTION'if resolution else'MAX_DEPTH',support=[])
            for k,tau in enumerate(TAUS):
                q,pad=future_direction(spec,origin,tau);limits=[];proofs=[]
                for sign in [-1.,1.]:
                    result=lp(-sign*q,a,b,[(-1.,1.)]*n,'support',events);weights=sparse(result.ineqlin.marginals);limits.append(outward(bound(a,b,[1.]*n,weights,sign*q)+F(pad),1));proofs.append(weights)
                value=I(-limits[0],limits[1])+I(spec['offset']);lo=float(value.lo);hi=float(value.hi);lower[k]=min(lower[k],lo);upper[k]=max(upper[k],hi)
                node['support'].append({'tau':tau,'lower':lo,'upper':hi,'dual':proofs})
            leaves.append(len(nodes)-1)
    except EnclosureFailure as error:
        return {'complete':False,'reason':'OPERATIONAL_FAILURE','failure':error.details,'nodes':nodes,'frontier':frontier,'current_interval':interval,'current_depth':depth,'axis':axis,'origin':origin}
    result={'complete':not frontier and bool(leaves),'nodes':nodes,'leaves':leaves,'frontier':frontier,'axis':axis,'origin':origin}
    if result['complete']:result.update(lower=lower.tolist(),upper=upper.tolist())
    else:result['reason']='BUDGET_EXHAUSTED'if frontier else'EMPTY_OUTER_CLASS'
    return result


def ideal_points(channels,origin):
    if len(channels)!=6 or not all(x['complete']for x in channels):return []
    lo=np.array([x['lower']for x in channels]).T;hi=np.array([x['upper']for x in channels]).T;middle=lo/2+hi/2
    means=np.zeros((3,6,3));means[:,:,0]=middle;bounds=np.zeros((3,6,3,2));bounds[:,:,0,0]=lo;bounds[:,:,0,1]=hi;budgets=gap(means,bounds)
    return [{'tau':tau,'center_value_only':middle[k].tolist(),'lower_value_only':lo[k].tolist(),'upper_value_only':hi[k].tolist(),'ideal_gap_budget_m':float(budgets[k]),'inside_original_task':origin+tau<=1030.,'ideal_point_sufficient':bool(budgets[k]<.005 and origin+tau<=1030.)}for k,tau in enumerate(TAUS)]

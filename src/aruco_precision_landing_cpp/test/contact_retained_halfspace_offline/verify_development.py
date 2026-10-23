"""Independent raw/chart, full-tree, exact-dual and 70-digit value replay; no GT."""
import argparse,csv,hashlib,json,lzma,math,os,sys,time
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_joint_strip_offline'))
from independent_intervals import I,rows,remainder
mp.mp.dps=70
TAUS=(.05,.25,1.)
AMP=(0.,0.,1.,0.,.35,.35);DRIFT=(8.,8.,8.,4.,3.,3.)


def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def verify_frozen_outputs(run):
    for name,digest in load(run/'original_output_freeze.json')['sha256'].items():
        path=Path(name);assert not path.is_absolute()and '..'not in path.parts;assert sha(run/path)==digest,name
def save(p,v):
    with p.open('x')as f:json.dump(v,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def mm(v):return mp.mpf(float(v))
def exact(a,b,pairs,q=None):
    assert len({int(i)for i,_ in pairs})==len(pairs);weights={int(i):F(v)for i,v in pairs};assert all(0<=i<len(b)and v>=0 for i,v in weights.items())
    if q is None:
        total=sum(weights.values(),F(0));assert total>0;weights={i:v/total for i,v in weights.items()}
    columns=[sum((v*F(a[i,j])for i,v in weights.items()),F(0))for j in range(a.shape[1])];rhs=sum((v*F(b[i])for i,v in weights.items()),F(0))
    if q is None:return -rhs-sum(map(abs,columns),F(0))
    return rhs+sum((abs(F(x)-v)for x,v in zip(q,columns)),F(0))


def raw_replay(job,prefix):
    selected=[x for x in prefix if x['available']=='1'];first=selected[0];first_t=float(first['time_s']);p0=[float(first['uav_p'+k])for k in 'xyz'];v0=[float(first['uav_v'+k])for k in 'xyz'];channels=[[]for _ in range(6)];last=None;last_yaw=None;generation=0
    assert job['first_time']==first_t and job['first_body']==p0 and job['first_velocity']==v0 and job['origin']==float(prefix[-1]['time_s'])
    for row in selected:
        t=float(row['time_s']);q=[mm(float(row[k]))for k in ['qw','qx','qy','qz']];norm=mp.sqrt(sum(x*x for x in q));w,x,y,z=[v/norm for v in q]
        m=mp.matrix([[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],[-2*(x*y+w*z),-1+2*(x*x+z*z),-2*(y*z-w*x)],[-2*(x*z-w*y),-2*(y*z+w*x),-1+2*(x*x+y*y)]])
        yaw=mp.atan2(-m[0,1],m[1,1]);roll=mp.asin(m[2,1]);pitch=mp.atan2(-m[2,0],m[2,2]);assert abs(roll)<=mm(.36)and abs(pitch)<=mm(.36)
        rho=mp.sqrt(3)*mm(.003);left=yaw-mm(.010);right=yaw+mm(.010);support=max(abs(mp.sin(left))+abs(mp.cos(left)),abs(mp.sin(right))+abs(mp.cos(right)))
        for k in range(-8,9):
            critical=mp.pi/4+k*mp.pi/2
            if left<=critical<=right:support=mp.sqrt(2)
        path=min(mm(.35)+mp.sqrt(3)*rho,abs(roll)+mm(.010));eps=[rho*(1+mp.tan(path)*support),rho*support,rho*support/mp.cos(path)]
        if last is not None:
            if 4*(F(t)-F(last))+F(.020)>=F(math.pi):channels[3]=[];generation+=1
            else:yaw+=2*mp.pi*round(float((last_yaw-yaw)/(2*mp.pi)))
        values=[mm(float(row['rel_p'+k]))+mm(float(row['uav_p'+k]))-mm(p0[j])-mm(v0[j])*(mm(t)-mm(first_t))for j,k in enumerate('xyz')]+[yaw,roll,pitch]
        errors=[mp.sqrt(3)*mm(s)for s in [.01,.01,.015]]+eps
        for axis,value,error in zip(channels,values,errors):axis.append((t,value,error))
        last=t;last_yaw=yaw
    assert generation==job['generation']and all(len(x)>=20 for x in channels)
    for axis,stored in zip(channels,job['axes']):
        assert stored['times']==[x[0]for x in axis]and len(axis)==len(stored['values'])==len(stored['errors'])
        for (_,value,error),v,e in zip(axis,stored['values'],stored['errors']):assert mm(e)>=error+abs(value-mm(v))


def specifications(history,axis,interval):
    ref=(history['times'][0]+history['times'][-1])/2;amplitude=AMP[axis];w=0.;radius=0.;power=1.
    if amplitude:
        w=sum(interval)/2;delta=max(F(w)-F(interval[0]),F(interval[1])-F(w));radius=float(delta)
        if F(radius)<delta:radius=float(np.nextafter(radius,np.inf))
        power=math.ldexp(1.,math.frexp(radius)[1])
    width=float((I(history['errors'][0])+I(DRIFT[axis])*I((I(ref)-I(history['times'][0])).magnitude())+I(2*amplitude)).hi)
    scale=[width,DRIFT[axis]]+([amplitude,amplitude,amplitude*power,amplitude*power,radius]if amplitude else[])
    if amplitude:assert F(scale[4])*F(radius/power)==F(amplitude)*F(radius)
    assert F(width)>=F(history['errors'][0])+F(DRIFT[axis])*abs(F(ref)-F(history['times'][0]))+2*F(amplitude)
    return {'reference':ref,'offset':history['values'][0],'amplitude':amplitude,'scale':scale,'frequency':w,'radius':radius,'harmonic':bool(amplitude),'product_factor':radius/power}


def recipe(spec,absolute):
    s=absolute-I(spec['reference']);basis=rows(s,spec['frequency'],spec['harmonic'])[0];intervals=[];mids=[];rounding=I(np.zeros_like(s.lo))
    for j,scale in enumerate(spec['scale']):
        item=basis[j]*I(scale)if j<6 else I(np.zeros_like(s.lo));middle=np.broadcast_to(item.midpoint(),s.lo.shape);mids.append(middle);intervals.append(item);rounding=rounding+I((item-I(middle)).magnitude())
    pad=(I(remainder(s,spec['radius'],spec['amplitude'],0))+rounding).hi
    return np.stack(mids,axis=-1),pad,intervals


def matrix_replay(h,spec):
    q,pad,intervals=recipe(spec,I(np.array(h['times'])));positive=I(np.array(h['values']))-I(spec['offset']);eps=I(np.array(h['errors']))+I(pad);a=np.concatenate((q,-q));b=np.r_[(positive+eps).hi,(-positive+eps).hi]
    if spec['harmonic']:
        g=spec['product_factor'];caps=[]
        for c,e in [(2,4),(3,5)]:
            for ce,ev,v in [(-g,-1.,-g),(-g,1.,g),(g,-1.,g),(g,1.,-g)]:
                row=np.zeros(7);row[c]=ce;row[e]=ev;row[6]=v;caps.append(row)
        for c,d in [(-1.,-1.),(-1.,1.),(1.,-1.),(1.,1.)]:
            row=np.zeros(7);row[2]=c;row[3]=d;caps.append(row)
        diagonal=float(I(2.).root().hi);assert F(diagonal)**2>=2;a=np.r_[a,caps];b=np.r_[b,[g]*8+[diagonal]*4]
    return a,b,intervals,pad


def high_precision_basis(spec,absolute,intervals,index,cache,pad=None):
    key=(F(absolute),spec['reference'],spec['frequency'],spec['harmonic'])
    if key not in cache:
        s=mp.mpf(key[0].numerator)/key[0].denominator-mm(spec['reference']);w=mm(spec['frequency']);sn=mp.sin(w*s);cs=mp.cos(w*s)
        cache[key]=[mp.mpf(1),s,sn,cs-1,s*cs,-s*sn,mp.mpf(0)]if spec['harmonic']else[mp.mpf(1),s]
    maximum=0.;total_error=mp.mpf(0)
    for j,(base,scale)in enumerate(zip(cache[key],spec['scale'])):
        value=base*mm(scale);lo=np.broadcast_to(intervals[j].lo,np.shape(intervals[1].lo));hi=np.broadcast_to(intervals[j].hi,np.shape(intervals[1].hi));lower=lo.item()if index is None else lo[index];upper=hi.item()if index is None else hi[index]
        assert mm(lower)<=value<=mm(upper),(key,j,lower,upper,value)
        error=abs(value-mm((lower/2+upper/2)));total_error+=error;maximum=max(maximum,float(error))
    if pad is not None:
        elapsed=F(absolute)-F(spec['reference']);rem=F(spec['amplitude'])*F(spec['radius'])**2*elapsed**2/2
        assert mm(pad)>=mp.mpf(rem.numerator)/rem.denominator+total_error
    return maximum


def verify_channel(history,result,axis,origin,cache):
    pending=[((.1,3.),0)]if AMP[axis]else[(None,0)];leaves=[];lower=np.full(3,np.inf);upper=-lower.copy();certificates=0;maximum=0.;n_history=len(history['times'])
    assert result['complete']and result['axis']==axis and result['origin']==origin and len(result['nodes'])<=8191
    for number,node in enumerate(result['nodes']):
        interval,depth=pending.pop();assert node['interval']==(list(interval)if interval else None)and node['depth']==depth;spec=specifications(history,axis,interval);assert spec==node['spec'];a,b,intervals,history_pad=matrix_replay(history,spec);used=set()
        for event in node['events']:assert event['first_status']==4 and event['replacement_method']=='highs-ipm'and event['replacement_status']==0
        if node['kind']=='EXACT_DUAL_PRUNED':
            certificate=exact(a,b,node['dual']);assert certificate>F(1e-10)and F(node['lower'])<=certificate;used.update(i%n_history for i,v in node['dual']if i<2*n_history and v>0);certificates+=1
        elif node['kind']=='SPLIT':
            assert AMP[axis]and depth<15;center=spec['frequency'];pending.extend([((center,interval[1]),depth+1),((interval[0],center),depth+1)])
        else:
            assert node['kind']=='OUTER_LEAF'and len(node['support'])==3;leaves.append(number)
            for k,p in enumerate(node['support']):
                assert p['tau']==TAUS[k];future=I(origin)+I(TAUS[k]);q,pad,qi=recipe(spec,future);pad=float((I(pad)+I(2e-10)).hi);maximum=max(maximum,high_precision_basis(spec,F(origin)+F(TAUS[k]),qi,None,cache,pad));negative=exact(a,b,p['dual'][0],-q)+F(pad);positive=exact(a,b,p['dual'][1],q)+F(pad)
                assert F(p['lower'])<=F(spec['offset'])-negative and F(p['upper'])>=F(spec['offset'])+positive
                assert F(spec['offset'])-negative-F(p['lower'])<F(1e-8)and F(p['upper'])-F(spec['offset'])-positive<F(1e-8)
                lower[k]=min(lower[k],p['lower']);upper[k]=max(upper[k],p['upper']);certificates+=2
                for weights in p['dual']:used.update(i%n_history for i,v in weights if i<2*n_history and v>0)
        maximum_s=max([abs(F(t)-F(spec['reference']))for t in history['times']]+[abs(F(origin)+F(tau)-F(spec['reference']))for tau in TAUS]);resolution=F(AMP[axis])*F(spec['radius'])**2*maximum_s**2/2<=F(min(history['errors']))/64
        if node['kind']=='SPLIT':assert not resolution
        if node['kind']=='OUTER_LEAF':assert node['stop']==('NOISE_RESOLUTION'if resolution else'MAX_DEPTH')and(resolution or depth==15)
        for i in used:maximum=max(maximum,high_precision_basis(spec,F(history['times'][i]),intervals,i,cache,history_pad[i]))
    assert not pending and result['frontier']==[]and leaves==result['leaves'];np.testing.assert_array_equal(lower,result['lower']);np.testing.assert_array_equal(upper,result['upper'])
    return {'nodes':len(result['nodes']),'leaves':len(leaves),'exact_certificates':certificates,'maximum_used_basis_midpoint_error':maximum}


def independent_gap(values,lo,hi):
    yaw,r,p=map(mm,values[3:]);sy,cy,sr,cr,sp,cp=mp.sin(yaw),mp.cos(yaw),mp.sin(r),mp.cos(r),mp.sin(p),mp.cos(p);l=mp.diag([1,-1,-1]);rz=mp.matrix([[cy,-sy,0],[sy,cy,0],[0,0,1]]);rx=mp.matrix([[1,0,0],[0,cr,-sr],[0,sr,cr]]);ry=mp.matrix([[cp,0,sp],[0,1,0],[-sp,0,cp]]);rotation=l*rz*rx*ry;normal=rotation[:,2];axes=[l*mp.matrix([0,0,1]),l*rz*mp.matrix([1,0,0]),l*rz*rx*mp.matrix([0,1,0])]
    cross=lambda a,b:mp.matrix([a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]])
    delta=[(mm(a)-mm(c),mm(b)-mm(c))for a,b,c in zip(lo,hi,values)];radii=[max(abs(a),abs(b))for a,b in delta];angle=sum(radii[3:]);position=mp.sqrt(sum(x*x for x in radii[:3]));maximum=mp.mpf(0)
    for x in [-.125,.125]:
        for y in [-.132,.132]:
            foot=mp.matrix([mm(x),mm(y),mm(.005)]);arm=rotation*foot;coefficients=list(-normal)+[(cross(axis,normal).T*arm)[0]for axis in axes];minimum=sum(min(c*a,c*b)for c,(a,b)in zip(coefficients,delta));upper=sum(max(c*a,c*b)for c,(a,b)in zip(coefficients,delta));radius=mp.sqrt(sum(v*v for v in foot));maximum=max(maximum,max(abs(minimum),abs(upper))+radius*angle*angle/2+angle*position+mm(2e-10))
    return maximum


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1];protocol=load(r/'independent_protocol_before_execution.json')
    for name,digest in protocol['sha256'].items():assert sha(root/name)==digest,name
    verify_frozen_outputs(r)
    for freeze in ['protocol_before_code.json','implementation_freeze.json']:
        for name,digest in load(r/freeze)['sha256'].items():assert sha(root/name)==digest,name
    index=load(r/'development_index.json');assert index['complete']and len(index['cases'])==20;raw=list(csv.DictReader((r/'inputs/observations.csv').open()));proofs=[];start=time.monotonic()
    progress=r/'independent_progress.jsonl'
    with progress.open('x')as log:
        for entry in index['cases']:
            d=r/'cases'/entry['case'];job=load(d/'input.json');assert sha(d/'input.json')==entry['input_sha256'];prefix=[x for x in raw if x['episode']==entry['episode']and int(x['tick'])<=entry['tick']];assert len(prefix)==entry['tick']+1;raw_replay(job,prefix);cache={};channels=[]
            for axis in range(6):
                path=d/('axis'+str(axis)+'.json.xz');assert sha(path)==entry['axis_result_sha256'][path.name];result=load(path);p=verify_channel(job['axes'][axis],result,axis,job['origin'],cache);p.update(case=entry['case'],axis=axis);proofs.append(p);channels.append(result);log.write(json.dumps(p)+'\n');log.flush();os.fsync(log.fileno());print(json.dumps(p),flush=True)
            for k,point in enumerate(entry['points']):
                lo=[x['lower'][k]for x in channels];hi=[x['upper'][k]for x in channels];center=[a/2+b/2 for a,b in zip(lo,hi)];assert point['lower_value_only']==lo and point['upper_value_only']==hi and point['center_value_only']==center
                expected=independent_gap(center,lo,hi);assert mm(point['ideal_gap_budget_m'])>=expected and mm(point['ideal_gap_budget_m'])-expected<mm(1e-8);inside=F(job['origin'])+F(TAUS[k])<=1030;assert point['inside_original_task']==inside and point['ideal_point_sufficient']==(inside and point['ideal_gap_budget_m']<.005)
    save(args.output,{'pass_':True,'GT_read':False,'cases':20,'channels':120,'nodes':sum(x['nodes']for x in proofs),'leaves':sum(x['leaves']for x in proofs),'exact_certificates':sum(x['exact_certificates']for x in proofs),'maximum_used_basis_midpoint_error':max(x['maximum_used_basis_midpoint_error']for x in proofs),'basis_scope':'70_DIGITS_ALL_NONZERO_DUAL_HISTORY_ROWS_AND_ALL_FUTURE_OBJECTIVES; unused rows do not enter certificates','all_trees_complete':True,'raw_histories_and_noise_checked':True,'point_gap_checks':60,'not_actual_continuous_windows':True,'not_full_float_program_formal':True,'H_s':0,'landing_success':None})
    print('independent finite audit PASS',time.monotonic()-start,flush=True)


if __name__=='__main__':main()

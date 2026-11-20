"""Independent physical-forecast arithmetic; no numerical candidate is a lower bound."""
from fractions import Fraction as F
import bisect
import math
import struct


class Rejected(ValueError):
    pass


def need(ok,reason):
    if not ok:raise Rejected(reason)


def number(value):
    need(type(value) in (int,float) and math.isfinite(value),'FINITE_BINARY64_REQUIRED')
    return F(value)


def neighbor(value,positive):
    need(math.isfinite(value),'NONFINITE_INTERVAL_OPERATION')
    result=math.nextafter(value,math.inf if positive else -math.inf)
    need(math.isfinite(result),'UNBOUNDED_INTERVAL_OPERATION')
    return result


class Interval:
    """Reproduce the published binary64 outward operations; proofs use exact Fractions."""
    __slots__=('lo','hi')

    def __init__(self,lo=0.,hi=None):
        number(lo);number(lo if hi is None else hi)
        self.lo=float(lo);self.hi=float(lo if hi is None else hi)
        need(self.lo<=self.hi,'INVERTED_INTERVAL')

    @staticmethod
    def value(value):
        return value if isinstance(value,Interval) else Interval(value)

    def __add__(self,other):
        other=self.value(other)
        return Interval(neighbor(self.lo+other.lo,False),neighbor(self.hi+other.hi,True))

    __radd__=__add__

    def __neg__(self):return Interval(-self.hi,-self.lo)

    def __sub__(self,other):
        other=self.value(other)
        return Interval(neighbor(self.lo-other.hi,False),neighbor(self.hi-other.lo,True))

    def __rsub__(self,other):return self.value(other)-self

    def __mul__(self,other):
        other=self.value(other)
        products=[a*b for a in (self.lo,self.hi) for b in (other.lo,other.hi)]
        return Interval(neighbor(min(products),False),neighbor(max(products),True))

    __rmul__=__mul__

    def __truediv__(self,other):
        other=self.value(other)
        need(not other.lo<=0.<=other.hi,'INTERVAL_DIVISOR_CONTAINS_ZERO')
        return self*Interval(neighbor(1./other.hi,False),neighbor(1./other.lo,True))

    def __rtruediv__(self,other):return self.value(other)/self

    def square(self):
        low=0. if self.lo<=0.<=self.hi else max(0.,neighbor(min(self.lo*self.lo,self.hi*self.hi),False))
        return Interval(low,neighbor(max(self.lo*self.lo,self.hi*self.hi),True))

    def root(self):
        need(self.hi>=0.,'NEGATIVE_SQUARE_ROOT')
        return Interval(max(0.,neighbor(math.sqrt(max(0.,self.lo)),False)),neighbor(math.sqrt(self.hi),True))

    def magnitude(self):return max(abs(self.lo),abs(self.hi))

    def midpoint(self):return min(self.hi,max(self.lo,self.lo/2.+self.hi/2.))


def sparse_upper(q,rows,weights,row_at):
    """Exact lambda*b + full-dimensional unitbox residual, retaining every original constraint."""
    need(1<=len(q)<=7 and len(rows)==len(weights),'SPARSE_CERTIFICATE_SHAPE')
    residual=list(map(number,q));bound=F(0);seen=set()
    for row,weight in zip(rows,weights):
        need(type(row) is int and row>=0 and row not in seen,'INVALID_OR_DUPLICATE_CERTIFICATE_ROW')
        seen.add(row);w=number(weight);need(w>=0,'NEGATIVE_CERTIFICATE_WEIGHT')
        if not w:continue
        try:a,b=row_at(row)
        except (IndexError,KeyError,TypeError,ValueError) as error:
            raise Rejected('CERTIFICATE_ROW_UNAVAILABLE') from error
        need(len(a)==len(q),'CERTIFICATE_ROW_DIMENSION')
        bound+=w*number(b)
        for j,coefficient in enumerate(a):residual[j]-=w*number(coefficient)
    return bound+sum(map(abs,residual),F(0))


def factorial(n):
    result=Interval(1.)
    for k in range(2,n+1):result=result*Interval(k)
    return result


_SIN=[Interval(-1. if j%2 else 1.)/factorial(2*j+1) for j in range(10)]
_COS=[Interval(-1. if j%2 else 1.)/factorial(2*j) for j in range(11)]
_SIN_REMAINDER=(Interval(1.)/factorial(21)).hi
_COS_REMAINDER=(Interval(1.)/factorial(22)).hi


def sine_cosine(x):
    """The published quadrant/Taylor enclosure; independent tests use 80-digit intervals."""
    half_pi=float.fromhex('0x1.921fb54442d18p+0')
    quotient=round(x.midpoint()/half_pi)
    if abs(quotient)>1000000:return Interval(-1.,1.),Interval(-1.,1.)
    r=x-Interval(quotient)*Interval(half_pi,neighbor(half_pi,True))
    if r.magnitude()>1.:return Interval(-1.,1.),Interval(-1.,1.)
    r2=r.square();s=_SIN[-1];c=_COS[-1]
    for j in range(8,-1,-1):s=s*r2+_SIN[j]
    for j in range(9,-1,-1):c=c*r2+_COS[j]
    s=r*s+Interval(-_SIN_REMAINDER,_SIN_REMAINDER)
    c=c+Interval(-_COS_REMAINDER,_COS_REMAINDER)
    return [(s,c),(c,-s),(-s,-c),(-c,s)][quotient%4]


class BinRows:
    """Rebuild sparse certificate rows from the complete original P and causal history."""
    normals=((1,0),(2,1),(1,1),(1,2),(0,1),(-1,2),(-1,1),(-2,1))

    def __init__(self,problem,spec,history,bin_count,index,origin):
        self.problem=problem;self.spec=spec;self.history=history;self.origin=float(number(origin))
        self.columns=problem['columns'];self.original_rows=len(problem['b'])
        need(self.columns in (2,7) and len(problem['a'])==self.columns*self.original_rows,'COMPLETE_ORIGINAL_PROBLEM_REQUIRED')
        need(len(spec['scale'])==self.columns and all(number(s)>0 for s in spec['scale']),'INVALID_PHYSICAL_SCALES')
        self.harmonic=spec['harmonic'];need(type(self.harmonic) is bool and self.harmonic==(self.columns==7),'PHYSICAL_MODEL_DIMENSION')
        need(type(bin_count) is type(index) is int,'INTEGER_BIN_IDENTITY')
        need((self.harmonic and bin_count in (32,64) and 0<=index<bin_count) or
             (not self.harmonic and bin_count==1 and index==0),'COMPLETE_CLOSED_BIN_DOMAIN')
        self.bin_count=bin_count;self.index=index
        self.count=self.original_rows+(18+2*len(history) if self.harmonic else 0)
        need(self.count<=2048,'PHYSICAL_PROBLEM_ROW_LIMIT')
        self.cache={}
        if self.harmonic:
            need(number(spec['amplitude'])>=0,'NEGATIVE_PHYSICAL_AMPLITUDE')
            self.left=-1.+2.*index/bin_count;self.right=-1.+2.*(index+1)/bin_count
            self.domain=Interval(spec['frequency'])+Interval(spec['scale'][6])*Interval(self.left,self.right)
            self.center=self.domain.midpoint()
            self.radius=max((Interval(self.center)-Interval(self.domain.lo)).hi,
                            (Interval(self.domain.hi)-Interval(self.center)).hi)
            self.W=self.domain.magnitude()

    def __len__(self):return self.count

    def _direction(self,elapsed,derivative):
        scale=self.spec['scale']
        if not self.harmonic:
            basis=[Interval(1.),elapsed] if derivative==0 else [Interval(0.),Interval(1. if derivative==1 else 0.)]
            coefficients=[a*Interval(b) for a,b in zip(basis,scale)]
        else:
            w=Interval(self.center);w2=w.square();sn,cs=sine_cosine(w*elapsed)
            coefficients=[Interval(0.) for _ in range(4)]
            if derivative==0:
                coefficients=[Interval(scale[0]),Interval(scale[1])*elapsed,Interval(scale[2])*sn,Interval(scale[3])*(cs-Interval(1.))]
            elif derivative==1:
                coefficients[1]=Interval(scale[1]);coefficients[2]=Interval(scale[2])*w*cs;coefficients[3]=-Interval(scale[3])*w*sn
            else:
                coefficients[2]=-Interval(scale[2])*w2*sn;coefficients[3]=-Interval(scale[3])*w2*cs
        q=[];rounding=Interval(0.)
        for coefficient in coefficients:
            middle=coefficient.midpoint();q.append(middle)
            rounding=rounding+Interval((coefficient-Interval(middle)).magnitude())
        if not self.harmonic:return q,rounding.hi
        factor=Interval(elapsed.magnitude())
        if derivative==1:factor=(Interval(1.)+Interval(self.W).square()*elapsed.square()).root()
        if derivative==2:factor=Interval(self.W)*(Interval(4.)+Interval(self.W).square()*elapsed.square()).root()
        pad=(rounding+Interval(self.spec['amplitude'])*Interval(self.radius)*factor).hi
        return q+[0.,0.,0.],pad

    def direction(self,tau,derivative,sign):
        need(0<=number(tau)<=1 and type(derivative) is int and 0<=derivative<=2 and
             type(sign) is int and sign in (-1,1),'INVALID_PHYSICAL_QUERY')
        q,pad=self._direction(Interval(self.origin)+Interval(tau)-Interval(self.spec['reference']),derivative)
        signed=[sign*x for x in q[:4]]+[0.,0.,0.] if self.harmonic else [sign*x for x in q]
        return signed,(Interval(pad)+Interval(2e-10)).hi

    def __getitem__(self,index):
        need(type(index) is int and 0<=index<len(self),'PHYSICAL_ROW_INDEX')
        if index<self.original_rows:
            return self.problem['a'][index*self.columns:(index+1)*self.columns],self.problem['b'][index]
        if index in self.cache:return self.cache[index]
        local=index-self.original_rows;q=[0.]*self.columns
        if local<16:
            nc,nd=self.normals[local//2];sign=-1 if local%2==0 else 1
            x=Interval(self.spec['scale'][2])*Interval(sign*nc)
            y=Interval(self.spec['scale'][3])*Interval(sign*nd)
            q[2],q[3]=x.midpoint(),y.midpoint()
            b=(Interval(self.spec['amplitude'])*Interval(nc*nc+nd*nd).root()+
               Interval((x-Interval(q[2])).magnitude())+Interval((y-Interval(q[3])).magnitude())).hi
        elif local<18:
            q[6]=-1. if local==16 else 1.;b=-self.left if local==16 else self.right
        else:
            sample=self.history[(local-18)//2]
            base,pad=self._direction(Interval(sample['time'])-Interval(self.spec['reference']),0)
            value=Interval(sample['value'])-Interval(self.spec['offset'])
            error=Interval(sample['epsilon'])+Interval(pad)
            if local%2==0:q=base;b=(value+error).hi
            else:q=[-x for x in base];b=(-value+error).hi
        self.cache[index]=(q,b)
        return q,b


BASE_QUERIES=((0.,0),(.45,0),(.5,0),(.55,0),(1.,0),(0.,1),(.5,1),(1.,1),(0.,2))
TRANSLATION_QUERIES=((.5,0),(.55,0))


def verify_bin_queries(record,problem):
    """Verify every declared direction and nonnegative sparse upper, without trusting status."""
    need(type(record['bin_count']) is type(record['index']) is int and
         record['bin_count']==problem.bin_count and record['index']==problem.index,'BIN_IDENTITY')
    need(type(record['original_rows']) is type(record['rows']) is int and
         record['original_rows']==problem.original_rows and record['rows']==len(problem),'COMPLETE_PHYSICAL_ROW_COUNTS')
    templates=TRANSLATION_QUERIES if problem.bin_count==64 else BASE_QUERIES
    expected=[(tau,d,sign) for tau,d in templates for sign in (-1,1)]
    need(type(record['queries']) is list and len(record['queries'])==len(expected),'COMPLETE_PHYSICAL_QUERY_SET')
    verified=[]
    for query,(tau,d,sign) in zip(record['queries'],expected):
        need(number(query['tau'])==F(tau) and type(query['derivative']) is type(query['sign']) is int and
             query['derivative']==d and query['sign']==sign,'PHYSICAL_QUERY_MAPPING')
        q,pad=problem.direction(tau,d,sign)
        exact=sparse_upper(q,query['rows'],query['weights'],problem.__getitem__)
        linear=number(query['linear_upper']);padding=number(query['query_pad']);upper=number(query['upper'])
        need(linear>=exact,'UNCERTIFIED_PHYSICAL_LINEAR_UPPER')
        need(padding>=F(pad),'SHRUNK_PHYSICAL_QUERY_PAD')
        offset=sign*number(problem.spec['offset']) if d==0 else F(0)
        need(upper>=linear+padding+offset,'UNCERTIFIED_PHYSICAL_ABSOLUTE_UPPER')
        verified.append(upper)
    return verified


def _pair(value):
    need(len(value)==2,'INTERVAL_SHAPE');a,b=map(number,value)
    need(a<=b,'INVERTED_CERTIFIED_INTERVAL');return a,b


def _add(a,b):return a[0]+b[0],a[1]+b[1]
def _sub(a,b):return a[0]-b[1],a[1]-b[0]
def _constant(value):return value,value


def _mul(a,b):
    values=[x*y for x in a for y in b]
    return min(values),max(values)


def _div(a,b):
    need(not b[0]<=0<=b[1],'EXACT_INTERVAL_DIVISOR_CONTAINS_ZERO')
    return _mul(a,(1/b[1],1/b[0]))


def _square(a):
    return (F(0) if a[0]<=0<=a[1] else min(a[0]**2,a[1]**2)),max(a[0]**2,a[1]**2)


def _magnitude(a):return max(map(abs,a))


def _meet(a,b):
    lower,upper=max(a[0],b[0]),min(a[1],b[1])
    need(lower<=upper,'EMPTY_PHYSICAL_CONTINUOUS_INTERSECTION')
    return lower,upper


def _quad(mean,derivative,h):
    p,v,a=map(number,mean)
    if derivative==0:return _add(_add(_constant(p),_mul(h,_constant(v))),_div(_mul(_square(h),_constant(a)),_constant(F(2))))
    if derivative==1:return _add(_constant(v),_mul(h,_constant(a)))
    return _constant(a if derivative==2 else F(0))


def _transported(bounds,initial,mean,jerk,derivative,h):
    errors=[(b[0]-number(m),b[1]-number(m)) for b,m in zip(bounds,initial)]
    value=errors[derivative]
    if derivative==0:value=_add(_add(value,_mul(h,errors[1])),_div(_mul(_square(h),errors[2]),_constant(F(2))))
    elif derivative==1:value=_add(value,_mul(h,errors[2]))
    remainder=jerk*_magnitude(h)**(3-derivative)/math.factorial(3-derivative)
    value=_add(value,(-remainder,remainder))
    return _sub(_add(value,_quad(initial,derivative,h)),_quad(mean,derivative,h))


def _elapsed(origin,left,right=None):
    interval=Interval(origin)+Interval(left,left if right is None else right)-Interval(origin)
    return F(interval.lo),F(interval.hi)


def certified_cell_errors(points,means,jerk_caps,origin):
    """Derive every whole-cell enclosure using exact rational interval arithmetic.

    Caller first verifies all scalar supports and physical caps. This construction
    reproduces the mathematical interpolation/Taylor proof without producer
    rounding, so its intervals must be contained by the published intervals.
    """
    need(len(points)==len(means)==len(jerk_caps)==6,'COMPLETE_SIX_AXIS_PHYSICAL_INPUT')
    number(origin);anchors=((0.,.45,.5,.55,1.),(0.,.5,1.));states=[];endpoints=[]
    for axis,point in enumerate(points):
        need(len(point['current'])==len(means[axis])==3,'CURRENT_PVA_AND_C2_SHAPE')
        bounds=list(map(_pair,point['current']));initial=[float(a)/2.+float(b)/2. for a,b in bounds]
        jerk=number(jerk_caps[axis]);need(jerk>=0,'NEGATIVE_PHYSICAL_JERK')
        physical=number(point['physical_acceleration_cap']);need(physical>=0,'NEGATIVE_PHYSICAL_ACCELERATION')
        states.append((bounds,initial,jerk,physical));axis_endpoints=[]
        for derivative,key in enumerate(('position','velocity')):
            rows=point[key]
            need(len(rows)==len(anchors[derivative]) and
                 all(number(row['tau'])==F(t) for row,t in zip(rows,anchors[derivative])),'COMPLETE_PHYSICAL_ANCHORS')
            axis_endpoints.append([_meet(_sub(_pair([row['lower'],row['upper']]),_quad(means[axis],derivative,_constant(F(t)))),
                                        _transported(bounds,initial,means[axis],jerk,derivative,_elapsed(origin,t)))
                                   for row,t in zip(rows,anchors[derivative])])
        endpoints.append(axis_endpoints)
    cells=[]
    for k in range(200):
        left,right=k/200.,(k+1)/200.;h=_elapsed(origin,left,right);cell=[]
        for axis,mean in enumerate(means):
            bounds,initial,jerk,physical=states[axis];errors=[]
            for derivative in range(3):
                taylor=_transported(bounds,initial,mean,jerk,derivative,h)
                if derivative==2:errors.append(taylor);continue
                times=anchors[derivative];segment=bisect.bisect_right(times,left)-1
                need(0<=segment<len(times)-1 and right<=times[segment+1],'CELL_CROSSES_PHYSICAL_ANCHOR')
                a,b=map(F,times[segment:segment+2]);clipped=max(a,h[0]),min(b,h[1])
                need(clipped[0]<=clipped[1],'CELL_OUTSIDE_PHYSICAL_ANCHORS')
                full=_elapsed(origin,float(a),float(b));denominator=_constant(b-a)
                e0,e1=endpoints[axis][derivative][segment:segment+2]
                def at(t):return _add(_mul(_div(_constant(b-t),denominator),e0),_mul(_div(_constant(t-a),denominator),e1))
                first,last=at(clipped[0]),at(clipped[1]);linear=min(first[0],last[0]),max(first[1],last[1])
                factors=[(t-a)*(b-t)/2 for t in clipped]
                if clipped[0]<=(a+b)/2<=clipped[1]:factors.append((b-a)**2/8)
                curvature=min(_magnitude(_transported(bounds,initial,mean,jerk,2,full)),physical+abs(number(mean[2]))) if derivative==0 else jerk
                remainder=curvature*max([F(0)]+factors)
                tail=max(F(0),a-h[0],h[1]-b)
                extension=tail*_magnitude(_transported(bounds,initial,mean,jerk,derivative+1,full))
                direct=_add(linear,(-remainder-extension,remainder+extension))
                clock=max(abs(h[0]-F(left)),abs(h[1]-F(right)))
                clockpad=clock*_magnitude(_quad(mean,derivative+1,full))
                errors.append(_add(_meet(direct,taylor),(-clockpad,clockpad)))
            cell.append(errors)
        cells.append(cell)
    return cells


def _integer(value):
    need(type(value) is int and value>=0,'NONNEGATIVE_INTEGER_IDENTITY_REQUIRED')
    return value


def _same_typed(left,right):
    if type(left) is not type(right):return False
    if isinstance(left,float):return math.isfinite(left) and struct.pack('>d',left)==struct.pack('>d',right)
    if isinstance(left,list):return len(left)==len(right) and all(_same_typed(a,b) for a,b in zip(left,right))
    if isinstance(left,dict):return left.keys()==right.keys() and all(_same_typed(left[k],right[k]) for k in left)
    return left==right


def physical_catalog(data,histories):
    """Enumerate complete covers; caller separately verifies the original full P."""
    need(len(data['axes'])==len(histories)==6,'COMPLETE_PHYSICAL_AXIS_IDENTITIES')
    origin=number(data['origin']);_integer(data['observation_sequence']);catalog={};ids=set()
    for axis,a in enumerate(data['axes']):
        need(type(a['axis']) is int and a['axis']==axis,'PHYSICAL_AXIS_ORDER')
        generation=_integer(a['generation']);count=len(histories[axis])
        need(type(a['expected_samples']) is int and a['expected_samples']==count>=4 and
             number(a['observed'])==origin and number(histories[axis][-1]['time'])==origin,'CURRENT_COMPLETE_PHYSICAL_HISTORY')
        times=[number(sample['time']) for sample in histories[axis]]
        need(all(left<right for left,right in zip(times,times[1:])),'ORDERED_PHYSICAL_HISTORY')
        need(type(a['models']) is list and a['models'],'NONEMPTY_PHYSICAL_MODEL_COVER')
        kind=None
        for model in a['models']:
            ident=_integer(model['id']);need(ident not in ids,'DUPLICATE_PHYSICAL_MODEL_ID');ids.add(ident)
            _integer(model['revision'])
            need(type(model['samples']) is int and model['samples']==count and number(model['observed'])==origin,
                 'PHYSICAL_MODEL_VERSION_AND_HISTORY')
            key=model['key']
            need(type(key) is list and len(key)==4 and all(type(v) is int and v>=0 for v in key) and
                 key[:3]==[0,axis,generation],'PHYSICAL_MODEL_KEY_GENERATION')
            harmonic=model['spec']['harmonic'];need(type(harmonic) is bool,'PHYSICAL_MODEL_KIND')
            need(kind is None or harmonic==kind,'MIXED_PHYSICAL_AXIS_MODELS');kind=harmonic
            covers=(32,64) if harmonic and axis<3 else (32,) if harmonic else (1,)
            for bins in covers:
                for index in range(bins):catalog[axis,ident,bins,index]=model
    return catalog


def verify_physical_header(header,data,histories):
    """Bind every model generation/revision before accepting any bin certificate."""
    physical_catalog(data,histories)
    need(header['record']=='physical_refinement_begin' and header['schema']=='physical_forecast_v1','PHYSICAL_BEGIN_SCHEMA')
    need(number(header['origin'])==number(data['origin']) and type(header['observation_sequence']) is int and
         header['observation_sequence']==data['observation_sequence'],'CURRENT_PHYSICAL_BEGIN_IDENTITY')
    need(_same_typed(header['base_queries'],[list(v) for v in BASE_QUERIES]) and
         _same_typed(header['translation_queries'],[list(v) for v in TRANSLATION_QUERIES]),'PHYSICAL_BEGIN_QUERY_TABLE')
    expected=[dict(axis=axis,generation=a['generation'],samples=len(histories[axis]),
                   models=[dict(model_id=m['id'],key=m['key'],revision=m['revision']) for m in a['models']])
              for axis,a in enumerate(data['axes'])]
    need(_same_typed(header['axes'],expected),'COMPLETE_PHYSICAL_BEGIN_MODEL_IDENTITIES')


class PhysicalPointVerifier:
    """Check complete immutable covers and derive point bounds from verified uppers."""
    def __init__(self,data,histories,header):
        verify_physical_header(header,data,histories)
        self.data=data;self.histories=histories;self.catalog=physical_catalog(data,histories)
        self.seen=set();self.uppers={};self.caps=[0.]*6;self.queries=0;self.native=0

    def add(self,record):
        need(record['record']=='physical_bin' and record['schema']=='physical_forecast_v1','PHYSICAL_BIN_SCHEMA')
        token=tuple(_integer(record[key]) for key in ('axis','model_id','bin_count','index'))
        need(token in self.catalog and token not in self.seen,'MISSING_OR_DUPLICATE_PHYSICAL_BIN_IDENTITY')
        model=self.catalog[token];axis,ident,bins,index=token
        for field in ('revision','samples'):
            need(type(record[field]) is int and record[field]==model[field],'PHYSICAL_BIN_MODEL_VERSION')
        need(_same_typed(record['key'],model['key']) and number(record['observed'])==number(model['observed']),
             'PHYSICAL_BIN_MODEL_KEY_OR_TIME')
        if 'axis_generation' in record:
            need(type(record['axis_generation']) is int and record['axis_generation']==model['key'][2],'PHYSICAL_BIN_EVENT_GENERATION')
        problem=BinRows(model['problem'],model['spec'],self.histories[axis],bins,index,self.data['origin'])
        checked=verify_bin_queries(record,problem)
        for k,upper in enumerate(checked):
            key=axis,64 if bins==64 else 32,k
            if key not in self.uppers or upper>self.uppers[key]:self.uppers[key]=upper
        if bins==32:
            self.caps[axis]=max(self.caps[axis],(Interval(model['spec']['amplitude'])*Interval(problem.W).square()).hi)
        for query in record['queries']:
            attempted=query['diagnostic']['backend_attempted']
            need(type(attempted) is bool,'PHYSICAL_NATIVE_COUNT_TYPE');self.native+=int(attempted)
        self.queries+=len(checked);self.seen.add(token)

    def finish(self):
        need(self.seen==self.catalog.keys(),'INCOMPLETE_PHYSICAL_CLOSED_COVER')
        points=[];means=[]
        for axis,a in enumerate(self.data['axes']):
            base=[];extra=[]
            for k,(tau,d) in enumerate(BASE_QUERIES):
                lo,hi=-self.uppers[axis,32,2*k],self.uppers[axis,32,2*k+1]
                need(lo<=hi,'EMPTY_GLOBAL_PHYSICAL_BOUND')
                base.append(dict(tau=tau,derivative=d,lower=float(lo),upper=float(hi)))
            refined=axis<3 and a['models'][0]['spec']['harmonic']
            if refined:
                for k,(tau,d) in enumerate(TRANSLATION_QUERIES):
                    lo,hi=-self.uppers[axis,64,2*k],self.uppers[axis,64,2*k+1]
                    need(lo<=hi,'EMPTY_EXTRA_PHYSICAL_BOUND')
                    extra.append(dict(tau=tau,derivative=d,lower=float(lo),upper=float(hi)))
            mid=[base[k]['lower']/2.+base[k]['upper']/2. for k in (0,2,4)]
            means.append([mid[0],4.*mid[1]-3.*mid[0]-mid[2],4.*(mid[2]-2.*mid[1]+mid[0])])
            position=[]
            for k,row in enumerate(base[:5]):
                lo,hi=row['lower'],row['upper']
                if refined and k in (2,3):lo,hi=max(lo,extra[k-2]['lower']),min(hi,extra[k-2]['upper'])
                need(lo<=hi,'EMPTY_BASE_EXTRA_PHYSICAL_INTERSECTION')
                position.append(dict(tau=row['tau'],lower=lo,upper=hi))
            velocity=[dict(tau=base[k]['tau'],lower=base[k]['lower'],upper=base[k]['upper']) for k in (5,6,7)]
            points.append(dict(axis=axis,base=base,extra64=extra,position=position,velocity=velocity,
                               current=[[base[k]['lower'],base[k]['upper']] for k in (0,5,8)],
                               physical_acceleration_cap=self.caps[axis]))
        summary=dict(schema='physical_forecast_v1',origin=self.data['origin'],observation_sequence=self.data['observation_sequence'],
                     numeric_complete=True,bins=len(self.seen),queries=self.queries,native_calls=self.native,source_registered=False)
        return points,means,summary


def verify_world_cells(points,means,jerk_caps,origin,world,anchor,cells,rounding):
    """Verify full-cell physical supports and exact coasting-to-NED gauge error.

    The original complete P and all sparse uppers must already have passed.
    Published intervals may widen the derived enclosure, never shrink it.
    No producer ball or numerical status is used by this construction.
    """
    expected=certified_cell_errors(points,means,jerk_caps,origin)
    need(len(world)==6 and len(cells)==200,'COMPLETE_PHYSICAL_WORLD_CELLS')
    clock=number(origin)-number(anchor['time_s'])
    need(0<=clock<=F(30.)+F(1e-9),'PHYSICAL_WORLD_ANCHOR_CLOCK')
    numeric_clock=float(origin)-float(anchor['time_s'])
    numeric=[list(row) for row in means];delta=[]
    for axis in range(3):
        body=anchor['body_position_ned'][axis];velocity=anchor['body_velocity_ned'][axis]
        number(body);number(velocity)
        numeric[axis][0]+=float(body)+float(velocity)*numeric_clock
        numeric[axis][1]+=float(velocity)
        delta.append((number(means[axis][0])+number(body)+number(velocity)*clock-number(world[axis][0]),
                      number(means[axis][1])+number(velocity)-number(world[axis][1])))
    need(_same_typed(world,numeric),'PHYSICAL_WORLD_REFERENCE_OPERATION_ORDER')
    need(rounding['kind']=='first_body_coasting_to_ned' and number(rounding['origin'])==number(origin) and
         _same_typed(rounding['anchor'],anchor) and _same_typed(rounding['strip_mean_pva'],means) and
         _same_typed(rounding['world_mean_pva'],world),'PHYSICAL_WORLD_ROUNDING_BINDING')
    need(len(rounding['delta_p'])==len(rounding['delta_v'])==len(rounding['delta_a'])==3,'PHYSICAL_WORLD_ROUNDING_SHAPE')
    for axis,(dp,dv) in enumerate(delta):
        for key,value in (('delta_p',dp),('delta_v',dv),('delta_a',F(0))):
            lo,hi=_pair(rounding[key][axis]);need(lo<=value<=hi,'UNCERTIFIED_PHYSICAL_GAUGE_ROUNDING')
    verified=[]
    for k,(cell,required) in enumerate(zip(cells,expected)):
        need(number(cell['start'])==F(k/200.) and number(cell['end'])==F((k+1)/200.),'PHYSICAL_WORLD_CELL_GRID')
        need(len(cell['axis_error'])==6 and all(len(a)==3 for a in cell['axis_error']),'PHYSICAL_WORLD_CELL_SHAPE')
        for axis,(dp,dv) in enumerate(delta):
            h=(F(k/200.),F((k+1)/200.))
            required[axis][0]=_add(required[axis][0],_add(_constant(dp),_mul(h,_constant(dv))))
            required[axis][1]=_add(required[axis][1],_constant(dv))
        row=[]
        for declared,axis in zip(cell['axis_error'],required):
            errors=[]
            for pair,(lo,hi) in zip(declared,axis):
                left,right=_pair(pair)
                need(left<=lo<=hi<=right,'SHRUNK_PHYSICAL_WORLD_CELL')
                errors.append((left,right))
            row.append(errors)
        verified.append(row)
    return verified

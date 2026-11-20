"""Independent whole-cell ZXY bound and actual consumer quaternion defects.

Caller must first certify the axis intervals and the single actual C2 reference.
This module neither generates quaternions nor grants Source/control qualification.
"""
import copy
import ctypes
from fractions import Fraction as F
import math
import sys


def _need(ok,reason):
    if not ok:raise ValueError(reason)


def _rounding():
    _need(sys.float_info.radix==2 and sys.float_info.mant_dig==53 and
          ctypes.CDLL(None).fegetround()==0,'ORIENTATION_ROUNDING_ENVIRONMENT')
    # Check both subnormal inputs and outputs: DAZ/FTZ cannot be allowed to
    # silently invalidate the existing outward binary64 interval arithmetic.
    tiny=float.fromhex('0x0.0000000000001p-1022')
    _need(tiny*1.0==tiny and float.fromhex('0x1p-1022')*.5>0.,'ORIENTATION_ROUNDING_SUBNORMAL_MODE')


_rounding()
from physical_forecast_reference import Interval as I, sine_cosine, number

PAD=2e-10
# The original Machin/hex enclosure has this binary64 lower endpoint < pi.
_PI_LO=F(float.fromhex('0x1.921fb54442d18p+1'))


def _up(value):
    value=F(value)
    try:result=float(value)
    except OverflowError:raise ValueError('ORIENTATION_UNBOUNDED') from None
    _need(math.isfinite(result),'ORIENTATION_UNBOUNDED')
    if F(result)<value:result=math.nextafter(result,math.inf)
    _need(math.isfinite(result),'ORIENTATION_UNBOUNDED');return result


def _root_up(value):
    _need(value>=0,'ORIENTATION_NEGATIVE_SQUARE_ROOT')
    result=math.sqrt(_up(value))
    while F(result)**2<value:result=math.nextafter(result,math.inf)
    _need(math.isfinite(result),'ORIENTATION_UNBOUNDED');return result


def _poly(mean,h):return I(mean[0])+h*I(mean[1])+h.square()*I(mean[2])/I(2.)


def _multiply(a,b):
    w,x,y,z=a;p,q,r,s=b
    return [w*p-x*q-y*r-z*s,w*q+x*p+y*s-z*r,w*r-x*s+y*p+z*q,w*s+x*r-y*q+z*p]


def _quaternion_outer(means,tau):
    y,r,p=[sine_cosine(_poly(mean,I(tau))/I(2.)) for mean in means[3:]]
    return _multiply(_multiply(_multiply([I(),I(1.),I(),I()],
        [y[1],I(),I(),y[0]]),[r[1],r[0],I(),I()]),[p[1],I(),p[0],I()])


def _eigen_matrix(q):
    # Eigen Quaternion::toRotationMatrix's exact unfused binary64 recipe.
    # The existing native targets use -ffp-contract=off and no fast math.
    w,x,y,z=q;tx=2.*x;ty=2.*y;tz=2.*z
    twx=tx*w;twy=ty*w;twz=tz*w
    txx=tx*x;txy=ty*x;txz=tz*x;tyy=ty*y;tyz=tz*y;tzz=tz*z
    return [[1.-(tyy+tzz),txy-twz,txz+twy],
            [txy+twz,1.-(txx+tzz),tyz-twx],
            [txz-twy,tyz+twx,1.-(txx+tyy)]]


def _node(means,node,index):
    _need(type(node) is dict and 'tau' in node and 'q_wxyz' in node,'ORIENTATION_NODE_FIELDS')
    _need(number(node['tau'])==F(index/200.),'ORIENTATION_NODE_TIME')
    q=node['q_wxyz'];_need(type(q) in (list,tuple) and len(q)==4,'ORIENTATION_NODE_QUATERNION')
    exact_q=list(map(number,q));outer=_quaternion_outer(means,node['tau']);squared=I()
    for target,actual in zip(outer,q):squared=squared+(target-I(actual)).square()
    epsilon=squared.root().hi
    _need(epsilon<=.5,'ORIENTATION_QUATERNION_TOO_FAR')
    qpad=_up(F(8)*F(epsilon));w,x,y,z=exact_q
    raw=[[1-2*(y*y+z*z),2*(x*y-w*z),2*(x*z+w*y)],
         [2*(x*y+w*z),1-2*(x*x+z*z),2*(y*z-w*x)],
         [2*(x*z-w*y),2*(y*z+w*x),1-2*(x*x+y*y)]]
    actual=_eigen_matrix(q)
    arithmetic=_root_up(sum((raw[i][j]-F(actual[i][j]))**2 for i in range(3) for j in range(3)))
    nonunit=_up(2*abs(sum(v*v for v in exact_q)-1))
    eta=_up(F(arithmetic)+F(nonunit));padding=_up(F(qpad)+2*F(eta))
    return dict(tau=node['tau'],quaternion_epsilon_upper=epsilon,quaternion_geodesic_pad_upper=qpad,
                matrix_arithmetic_defect_upper=arithmetic,nonunit_defect_upper=nonunit,
                matrix_defect_eta_upper=eta,total_node_pad_upper=padding,raw_eigen_matrix=actual)


def refine_orientation(cells,means,nodes):
    """Certify unchanged201 actual qhat and return new200-cell orientation balls.

    Inputs are finite JSON binary64 nodes on the original grid and certified
    axis errors about one6x3 C2. Only deep-copied balls[2] is replaced. Each
    continuous analytic cell uses its complete roll/path hull; both boundary
    consumer quaternion/matrix corrections dominate that cell's node padding.
    ValueError rejects bad identity/shape/FENV, epsilon>.5 or failed2pi/3 chord
    absorption. No radius is capped or normalized to hide a failed condition.
    """
    _rounding()
    _need(type(cells) is list and len(cells)==200 and type(means) in (list,tuple) and len(means)==6 and
          type(nodes) is list and len(nodes)==201,'ORIENTATION_COMPLETE_GRID')
    for mean in means:
        _need(type(mean) in (list,tuple) and len(mean)==3,'ORIENTATION_MEAN_SHAPE')
        for value in mean:number(value)
    for k,cell in enumerate(cells):
        _need(type(cell) is dict and all(key in cell for key in ('start','end','axis_error','balls')),'ORIENTATION_CELL_FIELDS')
        _need(number(cell['start'])==F(k/200.) and number(cell['end'])==F((k+1)/200.),'ORIENTATION_CELL_GRID')
        _need(type(cell['axis_error']) is list and len(cell['axis_error'])==6 and
              type(cell['balls']) is list and len(cell['balls'])==4,'ORIENTATION_CELL_SHAPE')
        for ball in cell['balls']:_need(number(ball)>=0,'ORIENTATION_NEGATIVE_BALL')
        for axis in cell['axis_error']:
            _need(type(axis) is list and len(axis)==3,'ORIENTATION_DERIVATIVES')
            for pair in axis:
                _need(type(pair) in (list,tuple) and len(pair)==2,'ORIENTATION_INTERVAL_SHAPE')
                _need(number(pair[0])<=number(pair[1]),'ORIENTATION_INVERTED_INTERVAL')
    proofs=[_node(means,node,k) for k,node in enumerate(nodes)]
    result=copy.deepcopy(cells);required=[];continuous=[]
    for k,cell in enumerate(cells):
        h=I(cell['start'],cell['end']);errors=[I(*cell['axis_error'][j][0]) for j in (3,4,5)]
        radii=[I(error.magnitude())+I(PAD) for error in errors]
        roll_error=errors[1]+I(-PAD,PAD)
        roll_path=_poly(means[4],h)+I(min(0.,roll_error.lo),max(0.,roll_error.hi))
        sigma=min(1.,sine_cosine(roll_path)[0].magnitude())
        l1=I();squared=I()
        for radius in radii:l1=l1+radius;squared=squared+radius.square()
        squared=squared+I(2.)*I(sigma)*radii[0]*radii[2]
        path=min(l1.hi,squared.root().hi)
        padding=max(proofs[k]['total_node_pad_upper'],proofs[k+1]['total_node_pad_upper'])
        effective=_up(F(path)+F(padding))
        # Chord domination of raw matrix defects is valid only in this domain.
        # Keep the failed case a rejection, never min(radius,pi) or a clamp.
        _need(F(effective)<=2*_PI_LO/3,'ORIENTATION_RAW_MATRIX_CHORD_ABSORPTION')
        required.append(effective);result[k]['balls'][2]=effective
        continuous.append(dict(path_radius_upper=path,sigma_upper=sigma,roll_path_outer=[roll_path.lo,roll_path.hi],
                               old_L1_radius_upper=l1.hi,actual_node_padding_upper=padding,required_radius=effective))
    _rounding()
    return result,required,dict(schema='physical_orientation_reference_v1',cells=continuous,nodes=proofs,
                                actual_qhat_preserved=True,source_or_control_qualification=False)

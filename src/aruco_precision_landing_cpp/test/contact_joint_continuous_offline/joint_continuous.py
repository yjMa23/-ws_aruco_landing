"""Six-axis exact Hermite cells and general-yaw ideal foot bounds; no LP/GT."""
import math,sys
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_bounded_harmonic_offline'))
from continuous_envelope import cell_grid,error_cell
from capture_center import square_root_up
from bounded_harmonic import outward
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_joint_strip_offline'))
from independent_intervals import I,sincos
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_local_coefficient_offline'))
from local_enclosure import curve_values,rotation_motion
PAD=2e-10;TAUS=(.05,.25,1.)


def validate(snapshot):
    if not snapshot.get('qualified_compact_input')or len(snapshot['axes'])!=6 or not math.isfinite(snapshot['origin']):raise ValueError('six qualified native channels required')
    for axis in snapshot['axes']:
        curve=axis['curve'];values=[curve[k]for k in ['reference','offset','frequency']]+curve['coefficients']
        lo=np.asarray(axis['lower']);hi=np.asarray(axis['upper'])
        if len(curve['coefficients'])!=4 or lo.shape!=(3,3)or hi.shape!=(3,3)or not np.isfinite(np.r_[values,lo.ravel(),hi.ravel()]).all()or np.any(lo>hi):raise ValueError('invalid native curve/support')
        leaves=axis['retained'];ids=[x['parent_leaf']for x in leaves]
        if not leaves or len(set(ids))!=len(ids):raise ValueError('missing/duplicate retained leaves')
        if curve['harmonic']:
            if not .1<=curve['frequency']<=3.:raise ValueError('invalid nominal frequency')
            for leaf in leaves:
                a,b=leaf['interval']
                if not .1<=a<=b<=3. or not math.isfinite(leaf['cap'])or not 0<=leaf['cap']<=1.:raise ValueError('invalid certified leaf')
        elif any(leaf['interval']is not None or leaf['cap']!=0. for leaf in leaves):raise ValueError('invalid affine descriptor')

def nominal_interval(curve,origin,tau):
    s=I(origin)+tau-I(curve['reference']);a,b,c,d=map(I,curve['coefficients']);zero=I(np.zeros_like(s.lo));value=I(curve['offset'])+a+b*s;rate=b+zero;acceleration=zero
    if curve['harmonic']:
        w=I(curve['frequency']);sn,cs=sincos(w*s);value=value+c*sn+d*(cs-I(1.));rate=rate+w*c*cs-w*d*sn;acceleration=-w.square()*c*sn-w.square()*d*cs
    return [value,rate,acceleration]

def caps(axis):
    curve=axis['curve'];amplitude=F(square_root_up(sum((F(v)**2 for v in curve['coefficients'][2:]),F(0))))if curve['harmonic']else F(0);result={k:F(0)for k in [4,5,6]}
    if curve['harmonic']:
        for k in result:result[k]=max(F(leaf['cap'])*max(map(abs,map(F,leaf['interval'])))**k for leaf in axis['retained'])+amplitude*abs(F(curve['frequency']))**k
    return result,amplitude

def coefficient_intervals(angles,x,y):
    yaw,roll,pitch=angles;sy,cy=sincos(yaw);sr,cr=sincos(roll);sp,cp=sincos(pitch)
    normal=[cy*sp+sy*sr*cp,-sy*sp+cy*sr*cp,-cr*cp]
    # Rᵀ旋转轴叉ez后与foot内积：脚高项精确消去，保留一般yaw。
    angular=[I(x)*sr+I(y)*sp*cr,-I(y)*cp,I(x)]
    return normal,angular

def gap_over_cells(nominal,error):
    angles=[nominal[i][0]+I(-PAD,PAD)for i in [3,4,5]];delta=[I(error[:,i,0,0],error[:,i,0,1])+I(-PAD,PAD)for i in range(6)];eta=[I(x.magnitude())for x in delta];angle=sum(eta[3:],I());position=sum((x.square()for x in eta[:3]),I()).root();maximum=np.zeros(error.shape[0])
    for x in [-.125,.125]:
        for y in [-.132,.132]:
            normal,angular=coefficient_intervals(angles,x,y);linear=-sum((n*e for n,e in zip(normal,delta[:3])),I())+sum((a*e for a,e in zip(angular,delta[3:])),I());arm=(I(x).square()+I(y).square()+I(.005).square()).root();budget=I(linear.magnitude())+arm*angle.square()/I(2.)+angle*position+I(PAD);maximum=np.maximum(maximum,budget.hi)
    return maximum

def predict(snapshot):
    validate(snapshot);origin=snapshot['origin'];axes=snapshot['axes'];grid=cell_grid();anchors=[];derivative_caps=[];amplitudes=[]
    for axis in axes:
        cap,amplitude=caps(axis);derivative_caps.append(cap);amplitudes.append(amplitude);mu=nominal_interval(axis['curve'],origin,I(np.array(TAUS)))
        anchors.append([[(F(axis['lower'][j][k])-F(mu[j].hi[k])-F(PAD),F(axis['upper'][j][k])-F(mu[j].lo[k])+F(PAD))for k in range(3)]for j in range(3)])
    cells=[];float_error=[]
    rate_max=[abs(F(a['curve']['coefficients'][1]))+amp*abs(F(a['curve']['frequency']))for a,amp in zip(axes,amplitudes)]
    for index,interval in enumerate(grid):
        error=[[error_cell(anchor,j,interval,cap)for j in range(3)]for anchor,cap in zip(anchors,derivative_caps)];radius=[[max(abs(lo),abs(hi))+F(PAD)for lo,hi in axis]for axis in error];balls=[square_root_up(sum((radius[i][j]**2 for i in range(3)),F(0)))for j in [0,1]];balls+=[outward(sum((radius[i][0]for i in range(3,6)),F(0)),1),outward(sum((radius[i][1]for i in range(3,6)),F(0))+(rate_max[4]+rate_max[5])*radius[3][0]+rate_max[5]*radius[4][0]+F(PAD),1)]
        cells.append({'index':index,'start':float(interval[0]),'end':float(interval[1]),'axis_error':[[[str(lo),str(hi)]for lo,hi in axis]for axis in error],'bounds':balls,'inside_original_task':F(origin)+interval[1]<=1030})
        float_error.append([[[outward(lo,-1),outward(hi,1)]for lo,hi in axis]for axis in error])
    cell_times=I(np.array([float(a)for a,b in grid]),np.array([float(b)for a,b in grid]));nominal=[nominal_interval(a['curve'],origin,cell_times)for a in axes];budgets=gap_over_cells(nominal,np.array(float_error))
    for cell,budget in zip(cells,budgets):cell.update(ideal_gap_budget_m=float(budget),ideal_cell_sufficient=bool(cell['inside_original_task']and budget<.005))
    tau=np.array([float(i/200)for i in range(201)]);mean=np.array([curve_values(a['curve'],origin+tau)for a in axes]).transpose(1,0,2);points=[]
    for k,t in enumerate(tau):
        rotation,omega,alpha=rotation_motion(mean[k]);cell=cells[min(k,199)];points.append({'tau':float(t),'native_mean_value_d1_d2':mean[k].tolist(),'mean_rotation_wxyz':np.roll(Rotation.from_matrix(rotation).as_quat(),1).tolist(),'mean_omega_coasting_axes':omega.tolist(),'mean_alpha_coasting_axes':alpha.tolist(),'bounds':cell['bounds'],'cell':cell['index']})
    return {'complete':True,'curves':[a['curve']for a in axes],'anchor_error':[[[[str(lo),str(hi)]for lo,hi in derivative]for derivative in axis]for axis in anchors],'derivative_caps':[{str(k):str(v)for k,v in cap.items()}for cap in derivative_caps],'nominal_amplitudes':list(map(str,amplitudes)),'cells':cells,'forecast':points,'no_new_LP_solves':True,'H_s':0,'landing_success':None,'not_actual_body_execution_or_reachable_window':True}

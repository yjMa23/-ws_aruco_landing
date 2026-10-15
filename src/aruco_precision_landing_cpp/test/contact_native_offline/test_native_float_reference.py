"""Independent float32 scalar-order PX4 kernel reference; ideal-double gate stays separate."""
import argparse
import csv
import json
from pathlib import Path
import numpy as np

F = np.float32
EPS = np.finfo(np.float32).eps

def dot(a, b):
    total = F(0)
    for x, y in zip(a, b):
        total = F(total + F(x * y))
    return total

def norm(a):
    return F(np.sqrt(dot(a, a)))

def unit(a):
    # Native Matrix scalar division is reciprocal-then-multiply, not element division.
    return a * F(F(1) / norm(a))

def cross(a, b):
    return np.array([F(a[1]*b[2]-a[2]*b[1]), F(a[2]*b[0]-a[0]*b[2]), F(a[0]*b[1]-a[1]*b[0])], dtype=F)

def qmul(q, p):
    w,x,y,z=q; a,b,c,d=p
    return np.array([w*a-x*b-y*c-z*d, x*a+w*b-z*c+y*d,
        y*a+z*b+w*c-x*d, z*a-y*b+x*c+w*d], dtype=F)

def qinverse(q):
    squared = dot(q, q)
    return q * np.array([1,-1,-1,-1], dtype=F) / squared

def canonical(q):
    for x in q:
        if abs(x) > EPS:
            return q * F(1 if x > 0 else -1)
    return q

def dcm_z(q):
    w,x,y,z=q
    return np.array([F(2)*F(w*y+x*z),F(2)*F(y*z-w*x),w*w-x*x-y*y+z*z],dtype=F)

def qfrom_R(r):
    t=F(F(r[0,0]+r[1,1])+r[2,2])
    q=np.zeros(4,dtype=F)
    if t > 0:
        t=F(np.sqrt(F(F(1)+t))); q[0]=F(.5)*t; t=F(F(.5)/t)
        q[1]=F(r[2,1]-r[1,2])*t; q[2]=F(r[0,2]-r[2,0])*t; q[3]=F(r[1,0]-r[0,1])*t
    else:
        i=int(np.argmax(np.diag(r)));j=(i+1)%3;k=(j+1)%3
        t=F(np.sqrt(F(F(F(1)+r[i,i])-r[j,j])+F(-r[k,k])))
        q[i+1]=F(.5)*t; t=F(F(.5)/t)
        q[0]=F(r[k,j]-r[j,k])*t; q[j+1]=F(r[j,i]+r[i,j])*t; q[k+1]=F(r[k,i]+r[i,k])*t
    return q

def add_nan(x,y):
    return np.where(np.isnan(x),y,np.where(np.isnan(y),x,F(x+y))).astype(F)

def constrain_xy(v0,v1,maximum):
    if norm(v0+v1)<=maximum:return v0+v1
    if norm(v0)>=maximum:return unit(v0)*maximum
    if norm(v1-v0)<F(.001):return unit(v0)*maximum
    if norm(v0)<F(.001):return unit(v1)*maximum
    u=unit(v1);m=dot(u,v0);c=F(dot(v0,v0)-F(maximum*maximum));s=F(-m+F(np.sqrt(F(m*m-c))))
    return v0+u*s

def between(src,dst):
    c=cross(src,dst);d=dot(src,dst)
    if norm(c)<F(1e-5) and d<0:
        axis=np.zeros(3,dtype=F);axis[int(np.argmin(np.abs(src)))]=F(1);c=cross(src,axis);w=F(0)
    else:w=F(d+F(np.sqrt(F(dot(src,src)*dot(dst,dst)))))
    return unit(np.r_[w,c].astype(F))

def vec(d,names):
    return np.array([float(d[n]) for n in names.split()], dtype=F)

def controller(d,I,params):
    par=lambda name:F(params[name]['default'])
    g=F(9.80665);hover=par('MPC_THR_HOVER')
    kp=np.array([par('MPC_XY_P')]*2+[par('MPC_Z_P')],dtype=F)
    kv=np.array([par('MPC_XY_VEL_P_ACC')]*2+[par('MPC_Z_VEL_P_ACC')],dtype=F)
    ki=np.array([par('MPC_XY_VEL_I_ACC')]*2+[par('MPC_Z_VEL_I_ACC')],dtype=F)
    kd=np.array([par('MPC_XY_VEL_D_ACC')]*2+[par('MPC_Z_VEL_D_ACC')],dtype=F)
    position=vec(d,'px py pz');velocity=vec(d,'vx vy vz');measured_acc=vec(d,'ax ay az')
    q=unit(vec(d,'qw qx qy qz'));pos_sp=vec(d,'spx spy spz');v_sp=vec(d,'svx svy svz');acc_sp=vec(d,'sax say saz')
    vpos=(pos_sp-position)*kp;v_sp=add_nan(v_sp,vpos);vpos=np.nan_to_num(vpos)
    v_sp[:2]=constrain_xy(vpos[:2],(v_sp-vpos)[:2],par('MPC_XY_VEL_MAX'))
    v_sp[2]=np.clip(v_sp[2],-par('MPC_Z_VEL_MAX_UP'),par('MPC_Z_VEL_MAX_DN'))
    I[2]=np.clip(I[2],-g,g);error=v_sp-velocity
    acc_sp=add_nan(acc_sp,error*kv+I-measured_acc*kd)
    body_z=unit(np.array([-acc_sp[0],-acc_sp[1],g],dtype=F))
    angle=np.minimum(F(np.arccos(body_z[2])),F(par('MPC_TILTMAX_AIR')*F(.017453292519943295)))
    rejection=body_z-np.array([0,0,body_z[2]],dtype=F)
    if dot(rejection,rejection)<EPS:rejection[0]=F(1)
    body_z=F(np.cos(angle))*np.array([0,0,1],dtype=F)+F(np.sin(angle))*unit(rejection)
    tz=F(acc_sp[2]*F(hover/g)-hover);collective=np.minimum(F(tz/body_z[2]),-par('MPC_THR_MIN'))
    thrust=body_z*collective
    if (thrust[2]>=-par('MPC_THR_MIN') and error[2]>=0) or (thrust[2]<=-par('MPC_THR_MAX') and error[2]<=0):error[2]=F(0)
    horizontal=thrust[:2].copy();length=norm(horizontal);allocated=np.minimum(length,par('MPC_THR_XY_MARG'))
    maximum_squared=F(par('MPC_THR_MAX')**F(2));available_z=F(maximum_squared-F(allocated*allocated))
    thrust[2]=np.maximum(thrust[2],-F(np.sqrt(available_z)))
    available_xy=F(maximum_squared-F(thrust[2]*thrust[2]));max_xy=F(np.sqrt(available_xy)) if available_xy>0 else F(0)
    if length>max_xy:thrust[:2]=horizontal*F(F(1)/length)*max_xy
    produced=thrust[:2]*F(g/hover)
    if dot(acc_sp[:2],acc_sp[:2])>dot(produced,produced):error[:2]=error[:2]-F(F(2)/kv[0])*(acc_sp[:2]-produced)
    I+=np.nan_to_num(error)*ki*F(d['dt'])
    yaw=F(d['yaw']);ys=F(d['yawspeed']);w,x,y,z=q
    if np.isnan(yaw):yaw=F(np.arctan2(F(F(2)*F(x*y+w*z)),F(w*w+x*x-y*y-z*z)))
    if np.isnan(ys):ys=F(0)
    bz=-thrust
    if dot(bz,bz)<EPS:bz[2]=F(1)
    bz=unit(bz);yc=np.array([-F(np.sin(yaw)),F(np.cos(yaw)),0],dtype=F);bx=cross(yc,bz)
    if bz[2]<0:bx=-bx
    if abs(bz[2])<F(1e-6):bx=np.array([0,0,1],dtype=F)
    bx=unit(bx);by=cross(bz,bx);qd=qfrom_R(np.column_stack([bx,by,bz]).astype(F))
    reduced=between(dcm_z(q),dcm_z(qd))
    if abs(reduced[1])>F(1-1e-5) or abs(reduced[2])>F(1-1e-5):reduced=qd
    else:reduced=qmul(reduced,q)
    mix=canonical(qmul(qinverse(reduced),qd));mix[0]=np.clip(mix[0],F(-1),F(1));mix[3]=np.clip(mix[3],F(-1),F(1))
    weight=par('MC_YAW_WEIGHT');desired=qmul(reduced,np.array([F(np.cos(F(weight*F(np.arccos(mix[0]))))),0,0,F(np.sin(F(weight*F(np.arcsin(mix[3])))))],dtype=F))
    eq=F(2)*canonical(qmul(qinverse(q),desired))[1:]
    gain=np.array([par('MC_ROLL_P'),par('MC_PITCH_P'),F(par('MC_YAW_P')/weight)],dtype=F)
    rate=eq*gain+dcm_z(qinverse(q))*ys
    rad=F(.017453292519943295);limit=np.array([par('MC_ROLLRATE_MAX')*rad,par('MC_PITCHRATE_MAX')*rad,par('MC_YAWRATE_MAX')*rad],dtype=F)
    rate=np.clip(rate,-limit,limit)
    body_tz=-norm(thrust);T=-float(body_tz)*float(d['scale'])
    return [v_sp,acc_sp,thrust,qd,rate,T,body_tz]

def main():
    p=argparse.ArgumentParser();p.add_argument('--cases',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    assert not a.output.exists()
    params=json.loads((a.cases.parent/'native_headers/native_default_parameters.json').read_text())['parameters']
    # Independent primitive checks distinguish native float order from ideal double order.
    assert dot(np.array([1e8,1,-1e8],dtype=F),np.ones(3,dtype=F))==0
    assert np.dot(np.array([1e8,1,-1e8],dtype=float),np.ones(3))==1
    v=np.array([1,2,3],dtype=F);assert np.array_equal(unit(v),v*F(F(1)/F(np.sqrt(F(14)))))
    errors=[];count=0;maximum=0.;files=[]
    for path in sorted(a.cases.glob('*.csv')):
        if path.name in ['plant.csv','episodes_metrics.csv']:continue
        histories={};n=0;mx=0.
        for d in csv.DictReader(path.open()):
            I=histories.setdefault(d['group'],np.zeros(3,dtype=F));expected=controller(d,I,params)
            actual=[vec(d,'ovx ovy ovz'),vec(d,'oax oay oaz'),vec(d,'tx ty tz'),vec(d,'dqw dqx dqy dqz'),vec(d,'wx wy wz'),float(d['T']),F(d['body_tz'])]
            if dot(expected[3],actual[3])<0:actual[3]=-actual[3]
            for j,(x,y) in enumerate(zip(expected,actual)):
                x=np.asarray(x,dtype=float);y=np.asarray(y,dtype=float)
                if not np.array_equal(np.isnan(x),np.isnan(y)):errors.append([path.name,d['group'],d['step'],j,'mask']);continue
                finite=np.isfinite(x);error=float(np.max(np.abs(x[finite]-y[finite]))) if np.any(finite) else 0.
                mx=max(mx,error)
                if error>5e-5:errors.append([path.name,d['group'],d['step'],j,error])
            n+=1
        count+=n;maximum=max(maximum,mx);files.append({'file':path.name,'rows':n,'max_error':mx})
    assert count==334
    result={'pass':not errors,'records':count,'native_float_budget':5e-5,'max_error':maximum,'files':files,'errors':errors,'native_library_called':False,'actual_internal_values_used_as_expected':False,'original_double_gate_preserved':True,'runtime':False,'formal':False,'real_H_s':0}
    with a.output.open('x') as f:json.dump(result,f,indent=2);f.write('\n')
    print(json.dumps({'pass':not errors,'records':count,'max_error':maximum,'errors':errors[:8]}));raise SystemExit(bool(errors))

if __name__=='__main__':main()

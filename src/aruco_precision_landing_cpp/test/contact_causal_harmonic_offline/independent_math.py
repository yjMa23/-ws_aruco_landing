"""Independent SVD regression and rotation-matrix/complex-step joint-shape mathematics."""
import math
import numpy as np
from scipy.linalg import svd
from scipy.spatial.transform import Rotation

LEVEL=np.diag([1.,-1.,-1.])


def basis(times,frequency,order=0):
    s=np.asarray(times);w=np.asarray(frequency);sn=np.sin(w*s);cs=np.cos(w*s)
    if order==0:return np.stack((np.ones_like(sn),np.broadcast_to(s,sn.shape),np.where(w==0,0,sn),np.where(w==0,0,cs)),axis=-1)
    if order==1:return np.stack((np.zeros_like(sn),np.ones_like(sn),w*cs,-w*sn),axis=-1)
    return np.stack((np.zeros_like(sn),np.zeros_like(sn),-w*w*sn,-w*w*cs),axis=-1)


def solve(s,y,w):
    n=2 if w==0 else 4;x=basis(s,w)[:,:n];u,singular,vt=svd(x,full_matrices=False,check_finite=False,lapack_driver='gesvd')
    if singular[-1]<=singular[0]*np.finfo(float).eps*n:return None
    coefficient=vt.T@((u.T@y)/singular[:,None]);covariance=(vt.T/singular**2)@vt
    rss=np.sum((x@coefficient-y)**2,axis=0);result=[]
    for k in range(y.shape[1]):
        beta=np.zeros(4);beta[:n]=coefficient[:,k];cov=np.zeros((4,4));cov[:n,:n]=covariance
        result.append(dict(w=w,beta=beta,cov=cov,rss=float(rss[k])))
    return result


def fit(times,values,now):
    if len(times)<20 or now<times[-1]or now-times[-1]>1:return None
    reference=(times[0]+times[-1])/2;s=np.array(times)-reference;y=np.array(values);models=[[]for _ in range(6)]
    linear=solve(s,y[:,:2],0.)
    if linear is None:return None
    models[:2]=[[m]for m in linear]
    for k in range(129):
        found=solve(s,y[:,2:],.1+2.9*k/128.)
        if found is not None:
            for i,m in enumerate(found):models[i+2].append(m)
    best=[];variance=[]
    for axis,candidates in enumerate(models):
        if not candidates:return None
        if axis>=2:
            center=min(candidates,key=lambda m:m['rss'])['w'];step=2.9/128.;lo=max(.1,center-step);hi=min(3.,center+step);ratio=.6180339887498948482
            l=hi-ratio*(hi-lo);r=lo+ratio*(hi-lo)
            evaluate=lambda frequency:solve(s,y[:,axis:axis+1],frequency)[0]
            left,right=evaluate(l),evaluate(r)
            for _ in range(32):
                if left['rss']<=right['rss']:hi,r,right=r,l,left;l=hi-ratio*(hi-lo);left=evaluate(l)
                else:lo,l,left=l,r,right;r=lo+ratio*(hi-lo);right=evaluate(r)
            candidates += [left,right]
        index=min(range(len(candidates)),key=lambda i:candidates[i]['rss']);best.append(index)
        sigma=.01 if axis<2 else .015 if axis==2 else .003/math.cos(.36);rss=candidates[index]['rss']
        variance.append(max(sigma*sigma,rss/(len(times)-(2 if axis<2 else 4))))
        weights=np.array([math.exp(-(m['rss']-rss)/(2*sigma*sigma))for m in candidates]);weights/=sum(weights)
        for m,weight in zip(candidates,weights):m['weight']=weight
    return dict(models=models,best=best,variance=variance,reference=reference,origin=now,samples=len(times))


def angular_matrices(angle):
    z,x,y=angle;sz,cz=np.sin(z),np.cos(z);sx,cx=np.sin(x),np.cos(x);sy,cy=np.sin(y),np.cos(y)
    rz=np.array([[cz,-sz,0],[sz,cz,0],[0,0,1]]);rx=np.array([[1,0,0],[0,cx,-sx],[0,sx,cx]]);ry=np.array([[cy,0,sy],[0,1,0],[-sy,0,cy]])
    dz=np.array([[-sz,-cz,0],[cz,-sz,0],[0,0,0]]);dx=np.array([[0,0,0],[0,-sx,-cx],[0,cx,-sx]]);dy=np.array([[-sy,0,cy],[0,0,0],[-cy,0,-sy]])
    return LEVEL@rz@rx@ry,[LEVEL@dz@rx@ry,LEVEL@rz@dx@ry,LEVEL@rz@rx@dy]


def vee(matrix):return np.array([matrix[2,1],matrix[0,2],matrix[1,0]])


def angular_velocity(angle,rates):
    rotation,derivatives=angular_matrices(angle);first=sum((d*v for d,v in zip(derivatives,rates)))
    return vee(first@rotation.T)


def predict(model,taus,body_position,body_velocity):
    tau=np.asarray(taus);t=model['origin']+tau-model['reference'];count=len(tau)
    state=np.zeros((count,12));second=np.zeros((count,6));shape=np.zeros((count,12,12))
    for axis,candidates in enumerate(model['models']):
        best=candidates[model['best'][axis]];mean=np.stack([basis(t,best['w'],j)@best['beta']for j in [0,1]],axis=-1)
        p=axis if axis<3 else axis+3;v=axis+3 if axis<3 else axis+6;state[:,p]=mean[:,0];state[:,v]=mean[:,1]
        second[:,axis]=basis(t,best['w'],2)@best['beta']
        frequencies=np.array([m['w']for m in candidates])[:,None];betas=np.array([m['beta']for m in candidates]);covariances=np.array([m['cov']for m in candidates]);weights=np.array([m['weight']for m in candidates])
        g=np.stack([basis(t[None,:],frequencies,j)for j in [0,1]],axis=-2)
        means=np.einsum('mtij,mj->mti',g,betas);delta=means-mean[None,:,:]
        projected=np.einsum('mtij,mjk,mtlk->mtil',g,covariances,g)
        covariance=np.einsum('m,mtij->tij',weights,model['variance'][axis]*projected+delta[:,:,:,None]*delta[:,:,None,:])
        shape[:,p,p]=covariance[:,0,0];shape[:,p,v]=covariance[:,0,1];shape[:,v,p]=covariance[:,1,0];shape[:,v,v]=covariance[:,1,1]
    points=[]
    for k,(s,acc)in enumerate(zip(state,second)):
        angle,rates=s[6:9],s[9:12];rotation,derivatives=angular_matrices(angle)
        e=np.stack([vee(d@rotation.T)for d in derivatives],axis=1)
        grad=np.stack([np.imag(angular_velocity(angle.astype(complex)+np.eye(3)[j]*1e-20j,rates))/1e-20 for j in range(3)],axis=1)
        omega=angular_velocity(angle,rates);alpha=grad@rates+e@acc[3:]
        j=np.eye(12);j[6:9,6:9]=np.stack([vee(rotation.T@d)for d in derivatives],axis=1);j[9:12,6:9]=grad;j[9:12,9:12]=e
        final=j@shape[k]@j.T;final=(final+final.T)/2
        p=s[:3]-body_position-tau[k]*body_velocity;v=s[3:6]-body_velocity;q=np.roll(Rotation.from_matrix(rotation).as_quat(),1)
        domain=np.linalg.norm(s[3:6])<=2 and np.linalg.norm(acc[:3])<=5 and np.linalg.norm(omega)<=3 and np.linalg.norm(alpha)<=1 and abs(angle[1])<=.35 and abs(angle[2])<=.35
        points.append(dict(p=p,v=v,a=acc[:3],q=q,w=omega,alpha=alpha,chart=s,shape=final,domain=domain))
    return points


def ingest(history,raw):
    times,values,generation=history
    if int(raw['available'])==0:return history,-1
    time=float(raw['time_s']);q=np.array([float(raw[k])for k in ['qx','qy','qz','qw']]);m=LEVEL@Rotation.from_quat(q).as_matrix()
    r=math.asin(np.clip(m[2,1],-1,1));p=math.atan2(-m[2,0],m[2,2]);yaw=math.atan2(-m[0,1],m[1,1]);status=0
    assert abs(r)<=.36 and abs(p)<=.36 and (not times or time>times[-1])
    if times:
        if 3*(time-times[-1])/math.cos(.36)+.020>=math.pi:times=[];values=[];generation+=1;status=1
        else:yaw=values[-1][3]+math.remainder(yaw-values[-1][3],2*math.pi)
    position=[float(raw['rel_p'+a])+float(raw['uav_p'+a])for a in 'xyz'];times=times+[time];values=values+[position+[yaw,r,p]]
    while len(times)>601 or times[-1]-times[0]>30:times=times[1:];values=values[1:]
    return (times,values,generation),status

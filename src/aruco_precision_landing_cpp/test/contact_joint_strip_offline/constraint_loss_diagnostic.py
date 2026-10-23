"""Exact counterexamples to the exported ellipsoid, never to physical observability."""
import argparse,csv,hashlib,json,math,os
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from independent_intervals import I,rows,remainder
from verify_development import parameter_groups
from evaluate_development import exact_score


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,v):
    with p.open('x')as f:json.dump(v,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def current_strip(axis,leaf,raw):
    time=float(raw['time_s']);value=I(float(raw['rel_pz']))+I(float(raw['uav_pz']))-I(leaf['first_body'][2])-I(leaf['first_velocity'][2])*(I(time)-I(leaf['first_time']));middle=float(value.midpoint())
    epsilon=(I(3.).root()*I(.015)+I((value-I(middle)).magnitude())+I(2e-10)).hi
    s=I(time)-I(leaf['reference']);row=rows(s,leaf['frequency'],True)[0];row=[x*I(leaf['scale'][i])for i,x in enumerate(row)]
    for i in [4,5]:row[i]=row[i]*I(leaf['radius'])
    a=[float(x.midpoint())for x in row];pad=I()
    for x,m in zip(row,a):pad=pad+I((x-I(m)).magnitude())
    y=I(middle)-I(leaf['offset']);eps=(I(epsilon)+I(remainder(s,leaf['radius'],leaf['amplitude'],0))+pad+I((y-I(y.midpoint())).magnitude())).hi
    return list(map(F,a)),F(float(y.midpoint())),F(float(eps))
def construct(leaf,a,y,epsilon):
    c=list(map(F,leaf['center']));q=[[F(v)for v in row]for row in leaf['shape']]
    if any(abs(v)>1 for v in c):return None
    w=[sum((q[i][j]*a[j]for j in range(6)),F(0))for i in range(6)];s=sum((a[i]*w[i]for i in range(6)),F(0));assert s>0
    guess=1/math.sqrt(float(s));guess=math.nextafter(guess,0.)
    while F(guess)**2*s>1:guess=math.nextafter(guess,0.)
    for sign in [1,-1]:
        direction=[sign*v for v in w];alpha=F(guess)
        for ci,di in zip(c,direction):
            if di>0:alpha=min(alpha,(1-ci)/di)
            elif di<0:alpha=min(alpha,(-1-ci)/di)
        if alpha<=0:continue
        theta=[ci+alpha*di for ci,di in zip(c,direction)];residual=abs(sum((ai*xi for ai,xi in zip(a,theta)),F(0))-y);score=exact_score(q,[xi-ci for xi,ci in zip(theta,c)])
        assert score==alpha**2*s<=1 and all(abs(v)<=1 for v in theta)
        if residual>epsilon:
            return {'leaf':leaf['index'],'sign':sign,'alpha':str(alpha),'theta_normalized':[str(v)for v in theta],'exact_ellipsoid_score_square':str(score),'exact_strip_violation':str(residual-epsilon),'a':[str(v)for v in a],'y':str(y),'epsilon_upper':str(epsilon),'center':leaf['center'].tolist(),'shape':leaf['shape'].tolist()}
    return None
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();run=args.run.resolve();protocol=json.loads((run/'constraint_loss_protocol_before_execution.json').read_text());root=run.parents[1]
    for name,digest in protocol['sha256'].items():assert sha(root/name)==digest
    assert json.loads((run/'independent_report.json').read_text())['pass_'];parameters=parameter_groups(run/'development_prefixes/parameters.csv');observations={(r['episode'],int(r['tick'])):r for r in csv.DictReader((run/'inputs/observations.csv').open())};results=[]
    for (episode,tick),axes in parameters.items():
        raw=observations[episode,tick];assert raw['available']=='1';found=None
        for leaf in axes[2]:
            if not leaf['active']:continue
            a,y,epsilon=current_strip(axes[2],leaf,raw);found=construct(leaf,a,y,epsilon)
            if found is not None:break
        results.append({'episode':episode,'tick':tick,'status':'EXACT_REPRESENTATION_COUNTEREXAMPLE'if found else'UNRESOLVED','witness':found})
    output=run/'constraint_loss';output.mkdir();save(output/'report.json',{'pass_':True,'cases':len(results),'certified_counterexamples':sum(r['witness']is not None for r in results),'unresolved':sum(r['witness']is None for r in results),'results':results,'GT_read':False,'not_physical_world_or_observability_counterexample':True,'no_estimator_parameters_changed':True,'H_s':0,'landing_success':None});print(json.dumps({'cases':len(results),'certified':sum(r['witness']is not None for r in results)}),flush=True)


if __name__=='__main__':main()

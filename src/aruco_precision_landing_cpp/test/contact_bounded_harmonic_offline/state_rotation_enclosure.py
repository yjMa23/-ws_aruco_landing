"""State-dependent cube-noise bounds and certified right-hand-side dual updates."""
import copy,math
from fractions import Fraction as F
import mpmath as mp
import numpy as np
from bounded_harmonic import PAD,basis,bound,outward
from capture_center import forecast,square_root_up
from lifted_enclosure import matrix

RHO=square_root_up(3*F(.003)**2)
ROTATION_NORM=square_root_up(3*F(RHO)**2)


def mp_fraction(value):
    value=F(value);return mp.mpf(value.numerator)/value.denominator


def mp_up(value):
    result=float(value)
    if mp.mpf(result)<value:result=math.nextafter(result,math.inf)
    return result


def angle_noise(roll,pitch):
    if not math.isfinite(roll)or not math.isfinite(pitch):raise ValueError('finite observed angles required')
    with mp.workdps(70):
        pitch_path=mp_fraction(F(.35)+F(ROTATION_NORM));coarse=mp_fraction(F(.010))
        assert mp_fraction(ROTATION_NORM)/mp.cos(pitch_path)<coarse
        if abs(F(roll))>F(.35)+F(.010)+F(PAD)or mp_fraction(abs(F(pitch)))>pitch_path+mp_fraction(PAD):
            raise ValueError('observation outside the original canonical attitude domain')
        r=mp_fraction(abs(F(roll))+F(.010))
        if r>=mp.pi/4:raise ValueError('nonmonotone chart support')
        p=min(pitch_path,mp_fraction(abs(F(pitch))+F(.010)))
        support=mp.sin(r)+mp.cos(r);rho=mp_fraction(RHO)
        return [mp_up(rho*(1+mp.tan(p)*support)),mp_up(rho*support)]


def update_support(proof,old_b,new_b):
    limits=[]
    for old,weights in zip([-F(proof['lower']),F(proof['upper'])],proof['dual']):
        change=sum((F(weight)*(F(float(new_b[i]))-F(float(old_b[i])))for i,weight in weights),F(0))
        limits.append(outward(old+change,1))
    result=copy.deepcopy(proof);result.update(lower=-limits[0],upper=limits[1])
    return result


def combined_dual(pairs):
    total={}
    for weights in pairs:
        for index,weight in weights:total[index]=total.get(index,F(0))+F(weight)
    return [[index,str(weight)]for index,weight in sorted(total.items())if weight]


def refine_channel(job,parent,epsilons):
    channel=parent['channel']
    if channel<3:return dict(parent)
    assert channel in [3,4]and parent['complete']and parent['noise']==.010
    epsilon=[row[channel-3]for row in epsilons]
    assert len(epsilon)==len(job['times'])and all(0<value<=.010 for value in epsilon)
    refined=[];low=np.full((3,3),np.inf);high=-low.copy();retained=0
    for index in parent['leaves']:
        node=parent['nodes'][index]
        a,b,box=matrix(job['times'],job['values'][channel],.010,parent['reference'],tuple(node['interval']),channel)
        new_b=np.array([outward(F(float(value))+F(epsilon[i%len(epsilon)])-F(.010),1)for i,value in enumerate(b)])
        assert np.all(new_b<=b)
        supports=[update_support(proof,b,new_b)for proof in node['support']]
        record=dict(parent_index=index,kind='UPDATED_LEAF',support=supports)
        inconsistent=next((proof for proof in supports if proof['lower']>proof['upper']),None)
        if inconsistent is not None:
            dual=combined_dual(inconsistent['dual']);certificate=bound(a,new_b,box,dual)
            if certificate is not None and certificate>F(1e-10):
                record.update(kind='EXACT_UPDATED_DUAL_PRUNED',dual=dual,lower=outward(certificate,-1),
                              witness_derivative=inconsistent['derivative'],witness_horizon=inconsistent['horizon'])
                refined.append(record);continue
            record.update(kind='PARENT_COVER_FALLBACK',support=copy.deepcopy(node['support']),reason='new empty interval not certified above original threshold')
        for proof in record['support']:
            j=proof['derivative'];k=[.05,.25,1.].index(proof['horizon'])
            low[j,k]=min(low[j,k],proof['lower']);high[j,k]=max(high[j,k],proof['upper'])
        retained+=1;refined.append(record)
    shared=dict(channel=channel,reference=parent['reference'],noise_model='same_original_left_rotation_cube',refinements=refined,
                lower=low.tolist()if retained else None,upper=high.tolist()if retained else None,H_s=0)
    if not retained:return dict(complete=False,reason='EMPTY_STATE_NOISE_MODEL',**shared)
    return dict(complete=True,nominal=copy.deepcopy(parent['nominal']),mean=copy.deepcopy(parent['mean']),**shared)


def center_channel(channel,origin):
    result=dict(channel);nominal=copy.deepcopy(channel['nominal'])
    nominal['parent_phase_value']=nominal.pop('phase_value')
    offset=float((F(channel['lower'][0][0])+F(channel['upper'][0][0]))/2-F(channel['mean'][0][0]))
    nominal['coefficient'][0]+=offset
    result.update(nominal=nominal,offset=offset,mean=[[float(basis(origin+tau-channel['reference'],nominal['frequency'],j)@nominal['coefficient'])
                  for tau in [.05,.25,1.]]for j in range(3)])
    return result


def gap_budget(row):
    arm=square_root_up(F(.125)**2+F(.132)**2+F(.005)**2)
    with mp.workdps(70):
        radius=min(mp.pi,mp_fraction(row['bounds'][2]))
        result=mp_fraction(row['bounds'][0])+2*mp_fraction(arm)*mp.sin(radius/2)
        return mp_up(result)


def predict(job,channels):
    epsilons=[angle_noise(r,p)for r,p in zip(job['values'][3],job['values'][4])]
    refined=[refine_channel(job,parent,epsilons)for parent in channels]
    if not all(c['complete']for c in refined):return dict(complete=False,reason='EMPTY_STATE_NOISE_MODEL',channels=refined,epsilons=epsilons,forecast=None,H_s=0)
    centered=[center_channel(c,job['origin'])for c in refined]
    points=forecast(centered)
    for row in points:row['ideal_deck_only_gap_budget_m']=gap_budget(row)
    return dict(complete=True,channels=centered,epsilons=epsilons,forecast=points,H_s=0)

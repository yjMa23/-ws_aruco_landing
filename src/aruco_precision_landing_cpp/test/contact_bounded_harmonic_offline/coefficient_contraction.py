"""One certified coefficient/product contraction; original noise and partition."""
import copy
from fractions import Fraction as F
import numpy as np
from bounded_harmonic import BOUNDS,PAD,bound,outward,sparse
from capture_center import forecast,square_root_up
from lifted_enclosure import EnclosureFailure,geometry,lifted_basis,lp,matrix,remainder
from state_rotation_enclosure import center_channel,combined_dual,gap_budget


def phase_certificate(a,b,box,dual):
    value=bound(a,b,box,dual)
    return value is not None and value>F(1e-10)


def coefficient_caps(a,b,box):
    events=[]
    result=lp(np.r_[np.zeros(6),1.],np.column_stack((a,-np.ones(len(b)))),b,
              [(-v,v)for v in box]+[(None,None)],'contraction_phase1',events)
    dual=sparse(result.ineqlin.marginals);value=bound(a,b,box,dual)
    phase=dict(dual=dual,lower=outward(value,-1)if value is not None else None)
    record=dict(phase=phase,numerical_events=events,coefficient_support=[])
    if phase_certificate(a,b,box,dual):return dict(kind='EXACT_CONTRACTION_PRUNED',**record)
    caps=[]
    for index in [2,3]:
        objective=np.eye(6)[index];limits=[];proofs=[]
        for sign in [-1.,1.]:
            result=lp(-sign*objective,a,b,[(-v,v)for v in box],'coefficient_support',events)
            weights=sparse(result.ineqlin.marginals)
            limits.append(outward(bound(a,b,box,weights,sign*objective),1));proofs.append(weights)
        low,high=-limits[0],limits[1]
        record['coefficient_support'].append(dict(index=index,lower=low,upper=high,dual=proofs))
        if low>high:
            dual=combined_dual(proofs)
            if phase_certificate(a,b,box,dual):return dict(kind='EXACT_CONTRACTION_PRUNED',pruning_dual=dual,**record)
            return dict(kind='PARENT_COVER_FALLBACK',reason='uncertified coefficient interval contradiction',**record)
        caps.append(min(box[index],max(abs(low),abs(high))))
    return dict(kind='COEFFICIENT_BOUNDS',caps=caps,**record)


def tightened_matrix(b,box,times,radius,amplitude,caps):
    assert len(caps)==2 and all(0<=c<=amplitude for c in caps)
    effective=min(amplitude,square_root_up(sum((F(c)**2 for c in caps),F(0))))
    changes=[remainder(F(t),radius,F(amplitude)-F(effective),0)for t in times]
    tightened=np.array([outward(F(float(v))-changes[i%len(times)],1)for i,v in enumerate(b)])
    new_box=list(box);new_box[2:]=caps+[outward(F(radius)*F(c),1)for c in caps]
    assert np.all(tightened<=b)and np.all(np.array(new_box)<=box)
    return tightened,new_box,effective


def contract_channel(job,base,parent,epsilon):
    channel=base['channel']
    if channel<2:return copy.deepcopy(parent)
    records=[];low=np.full((3,3),np.inf);high=-low.copy();retained=0
    parent_by_index={record['parent_index']:record for record in parent.get('refinements',[])}
    for index in base['leaves']:
        node=base['nodes'][index];previous=parent_by_index.get(index)
        if previous and previous['kind']=='EXACT_UPDATED_DUAL_PRUNED':
            records.append(dict(parent_index=index,kind='PARENT_CERTIFIED_PRUNED'));continue
        supports=previous['support']if previous else node['support']
        a,b,box=matrix(job['times'],job['values'][channel],base['noise'],base['reference'],tuple(node['interval']),channel)
        if channel>=3:
            b=np.array([outward(F(float(v))+F(epsilon[i%len(epsilon)][channel-3])-F(.010),1)for i,v in enumerate(b)])
        try:
            record=coefficient_caps(a,b,box);record['parent_index']=index
            if record['kind']=='EXACT_CONTRACTION_PRUNED':records.append(record);continue
            if record['kind']=='COEFFICIENT_BOUNDS':
                center,radius=geometry(tuple(node['interval']));times=[F(t)-F(base['reference'])for t in job['times']]
                new_b,new_box,amplitude=tightened_matrix(b,box,times,radius,BOUNDS[channel][-1],record['caps'])
                updated=[]
                for proof in supports:
                    j,tau=proof['derivative'],proof['horizon'];s=F(job['origin'])+F(tau)-F(base['reference'])
                    objective=lifted_basis(float(s),center,j);pad=remainder(s,radius,amplitude,j)+F(PAD)
                    limits=[outward(bound(a,new_b,new_box,weights,sign*objective)+pad,1)for sign,weights in zip([-1.,1.],proof['dual'])]
                    candidate=dict(proof,lower=max(proof['lower'],-limits[0]),upper=min(proof['upper'],limits[1]));updated.append(candidate)
                inconsistent=next((proof for proof in updated if proof['lower']>proof['upper']),None)
                record.update(box=new_box,amplitude=amplitude)
                if inconsistent:
                    dual=combined_dual(inconsistent['dual'])
                    if phase_certificate(a,new_b,new_box,dual):
                        record.update(kind='EXACT_TIGHTENED_PRUNED',pruning_dual=dual);records.append(record);continue
                    record.update(kind='PARENT_COVER_FALLBACK',reason='uncertified tightened interval contradiction')
                else:record.update(kind='CONTRACTED_LEAF',support=updated)
            if record['kind']=='PARENT_COVER_FALLBACK':record['support']=copy.deepcopy(supports)
            for proof in record['support']:
                j=proof['derivative'];k=[.05,.25,1.].index(proof['horizon'])
                low[j,k]=min(low[j,k],proof['lower']);high[j,k]=max(high[j,k],proof['upper'])
            retained+=1;records.append(record)
        except EnclosureFailure as error:
            error.details.update(channel=channel,parent_index=index,completed_refinements=records)
            raise
    common=dict(channel=channel,reference=base['reference'],noise=base['noise'],refinements=records,H_s=0)
    if not retained:return dict(complete=False,reason='EMPTY_CONTRACTED_MODEL',lower=None,upper=None,**common)
    return dict(complete=True,nominal=copy.deepcopy(base['nominal']),mean=copy.deepcopy(base['mean']),lower=low.tolist(),upper=high.tolist(),**common)


def predict(job,bases,parents,epsilon):
    channels=[]
    try:
        for base,parent in zip(bases,parents):channels.append(contract_channel(job,base,parent,epsilon))
    except EnclosureFailure as error:
        error.details['completed_channels']=channels
        raise
    if not all(c['complete']for c in channels):return dict(complete=False,channels=channels,forecast=None,H_s=0)
    # 每次从原名义参数重新中心化，避免对已平移的曲线重复pop/累计偏移。
    for i in [0,1]:channels[i].update(nominal=copy.deepcopy(bases[i]['nominal']),mean=copy.deepcopy(bases[i]['mean']))
    channels=[center_channel(c,job['origin'])for c in channels];points=forecast(channels)
    for row in points:row['ideal_deck_only_gap_budget_m']=gap_budget(row)
    return dict(complete=True,channels=channels,forecast=points,H_s=0)

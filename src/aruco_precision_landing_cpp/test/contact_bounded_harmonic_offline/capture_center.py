"""Choose a continuous nominal translation at the fixed first-horizon box center."""
import copy,math
from fractions import Fraction as F
import numpy as np
from bounded_harmonic import basis,outward,trajectory


def square_root_up(value):
    result=math.sqrt(float(value))
    while F(result)**2<value:result=math.nextafter(result,math.inf)
    return result


def centered_channel(channel,origin):
    if not channel['complete']or channel['channel']not in range(3):raise ValueError('complete translation channel required')
    nominal=copy.deepcopy(channel['nominal'])
    nominal['parent_phase_value']=nominal.pop('phase_value')
    midpoint=(F(channel['lower'][0][0])+F(channel['upper'][0][0]))/2
    offset=float(midpoint-F(channel['mean'][0][0]))
    nominal['coefficient'][0]+=offset
    mean=[[float(basis(origin+tau-channel['reference'],nominal['frequency'],j)@nominal['coefficient'])
           for tau in [.05,.25,1.]]for j in range(3)]
    if not np.all(np.isfinite(mean)):raise ValueError('nonfinite centered nominal curve')
    return dict(channel=channel['channel'],nominal=nominal,mean=mean,offset=offset,
                target_horizon=.05,model_set_unchanged=True)


def forecast(channels):
    output=trajectory(channels)
    if output is None:raise ValueError('five complete channels required')
    for k,row in enumerate(output):
        radius=[[max(abs(F(channel['lower'][j][k])-F(channel['mean'][j][k])),
                     abs(F(channel['upper'][j][k])-F(channel['mean'][j][k])))for j in range(3)]for channel in channels]
        row['bounds']=[square_root_up(sum((radius[i][0]**2 for i in range(3)),F(0))),
                       square_root_up(sum((radius[i][1]**2 for i in range(3)),F(0))),
                       outward(radius[3][0]+radius[4][0],1),
                       outward(radius[3][1]+radius[4][1]+abs(F(channels[4]['mean'][1][k]))*radius[3][0],1)]
    return output

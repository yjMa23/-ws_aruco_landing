"""Additional proposed permission/adoption audit; original full/physical/Source readers remain mandatory."""
import csv
from fractions import Fraction
import json
import math
from pathlib import Path
import re
import numpy as np
import proposed_approach_reference as core
import source_usage_audit

need,close,Rejected=core.need,core.close,core.Rejected
P_KIND='PROPOSED_APPROACH'
ENTRY_POLICY='observed_entry_information_v1'


def audit_cache_creation_pair(event,actual_cache_time,time_origin):
    """Recompute the unchanged owner time gate from actual ADOPT and the original grid."""
    need(type(event.get('tick')) is int and event['tick']>=0 and
         type(actual_cache_time) in (int,float) and type(time_origin) in (int,float),'ENTRY_CACHE_CREATION_INPUT')
    text=(Path(__file__).resolve().parent.parent/'runtime_control_ownership_test_fixture.hpp').read_text()
    limits=re.findall(r'\.max_command_timestamp_gap_s\s*=\s*([0-9.eE+-]+)\s*;',text)
    need(len(limits)==1,'ENTRY_CACHE_ORIGINAL_OWNER_LIMIT')
    limit=float(limits[0]);following=time_origin+.05*(event['tick']+1)
    finite=lambda v:type(v) in (int,float) and math.isfinite(v)
    gap=following-actual_cache_time
    valid=bool(finite(actual_cache_time) and actual_cache_time>0 and finite(following) and
               following>actual_cache_time and math.isfinite(limit) and limit>0 and finite(gap) and gap<=limit)
    expected=dict(actual_cache_time_s=actual_cache_time,next_model_time_s=following,
                  maximum_creation_gap_s=limit,creation_gap_s=gap,valid=valid)
    pair=event.get('cache_creation_pair')
    need(isinstance(pair,dict) and set(pair)==set(expected),'ENTRY_CACHE_CREATION_PAIR')
    for key,want in expected.items():
        got=pair[key]
        if key=='valid':need(type(got) is bool and got==want,'ENTRY_CACHE_CREATION_PAIR_VALID')
        elif not finite(want):need(got is None,'ENTRY_CACHE_CREATION_PAIR: '+key)
        else:need(finite(got) and float(got).hex()==float(want).hex(),'ENTRY_CACHE_CREATION_PAIR: '+key)
    return valid


def audit_first_confirmation_clock_pairs(event,receipt,frame,time_origin,required=False):
    """Bind the optional exact two-confirmation grid to the actual case, never retime Tc."""
    grid=event.get('observed_clock_grid')
    need(not required or grid is not None,'ENTRY_FIRST_CONFIRMATION_GRID_REQUIRED')
    present='observed_clock_grid' in event
    valid=False
    if grid is not None:
        need(isinstance(grid,dict) and set(grid)=={'base_time_s','source_tick','current_tick'},
             'ENTRY_FIRST_CONFIRMATION_GRID')
        need(type(grid['base_time_s']) in (int,float) and math.isfinite(grid['base_time_s']) and
             float(grid['base_time_s']).hex()==float(time_origin).hex() and time_origin>0 and
             type(grid['source_tick']) is int and type(grid['current_tick']) is int and
             grid['source_tick']==grid['current_tick']==frame['tick']==event['tick'] and
             0<=grid['current_tick']<=600,'ENTRY_FIRST_CONFIRMATION_GRID_IDENTITY')
        now=time_origin+.05*grid['current_tick']
        need(float(frame['origin']).hex()==float(now).hex() and
             float(event['now']).hex()==float(now).hex(),'ENTRY_FIRST_CONFIRMATION_GRID_TIME')
        valid=receipt is not None
        if valid:
            need(type(receipt['sequence']) is int and receipt['sequence']==grid['source_tick'] and
                 float(receipt['origin_s']).hex()==float(now).hex(),
                 'ENTRY_FIRST_CONFIRMATION_FRESH_SOURCE')
    if not present and not required:return [True]*len(event['offers20'])
    need(type(event.get('first_confirmation_clock_grid_valid')) is bool and
         event['first_confirmation_clock_grid_valid']==valid,'ENTRY_FIRST_CONFIRMATION_GRID_VALID')
    result=[]
    for row in event['offers20']:
        n=row['N'];need(type(n) is int and 1<=n<=20,'ENTRY_FIRST_CONFIRMATION_INDEX')
        following=time_origin+.05*(event['tick']+1)
        next_time=following+(n-1)/20.
        actual=grid['base_time_s']+.05*(grid['source_tick']+n) if grid is not None else None
        pair=bool(valid and n>1 and row['T']==next_time==actual)
        for key,want in [('T_next',next_time),('T_actual',actual)]:
            got=row.get(key)
            need(got is None if want is None else type(got) in (int,float) and math.isfinite(got) and
                 float(got).hex()==float(want).hex(),'ENTRY_FIRST_CONFIRMATION: '+key)
        need(type(row.get('first_confirmation_clock_pair')) is bool and
             row['first_confirmation_clock_pair']==pair,'ENTRY_FIRST_CONFIRMATION_PAIR')
        result.append(pair if grid is not None else True)
    return result


def entry_packet_row(receipt, state, previous, physical):
    row = np.zeros(90)
    row[:10] = state
    row[10:14] = row[14:18] = previous
    row[37:70] = physical
    row[70:74] = .0001
    row[79:81] = [.001, .0001]
    row[82:86] = [5., 20., 3., 4.]
    nodes = [np.r_[v['p'], v['v'], v['q_wxyz'], np.zeros(9)] for v in receipt['forecast']]
    mapping = core.roll.basis.case(row, nodes=nodes, index=0, origin=receipt['origin_s'],
                                   tau=[v['tau'] for v in receipt['forecast']])
    mapping['motion'] = [receipt['deck_motion'][k] for k in
                         ['speed_mps', 'acceleration_mps2', 'angular_speed_radps', 'angular_acceleration_radps2']]
    for target, value in zip(mapping['points'], receipt['forecast']):
        target[14:17] = value['omega_ned']
        target[20:24] = value['balls']
    now = receipt['origin_s']
    initial = core.roll.coverage.use(0, now, now, row)
    mapped = dict(mapping, **initial)
    return mapping, initial, core.roll.basis.expected(mapped)


def entry_capture_reference(row):
    result = row.copy()
    rd = core.roll.point.rotate(row[24:28])
    qb = core.roll.point.multiply(row[24:28], np.array([0., 1., 0., 0.]))
    rb = core.roll.point.rotate(qb)
    offset = rd@(row[31:34]+[0., 0., .005])-rb@(row[48:51]-row[45:48])
    result[:3] = row[18:21]+offset
    result[3:6] = row[21:24]+rd@row[34:37]+np.cross(rd@row[28:31], offset)
    result[6:10] = qb
    result[11:14] = rb.T@rd@row[28:31]
    return result


def entry_screens(a, b, steps, terminal_thrust_upper=30.):
    """Independent original public bounds; numbers are policy diagnostics, never a witness."""
    up = lambda x: float(np.nextafter(float(x), np.inf))
    down = lambda x: float(np.nextafter(float(x), -np.inf))
    add = lambda a, b: b if a == 0 else a if b == 0 else up(a+b)
    mul = lambda a, b: 0. if a == 0 or b == 0 else up(a*b)
    def norm_up(v):
        s = 0.
        for x in v: s = add(s, mul(abs(float(x)), abs(float(x))))
        return 0. if s == 0 else up(math.sqrt(s))
    p = a[37:70]
    L = np.longdouble
    norm = lambda x: np.sqrt(np.sum(np.asarray(x, dtype=L)**2))
    tau = steps*.05
    dtb = add(tau, b[81])
    acceleration = add(p[1], up(30./p[0]))
    lever = max(norm_up([up(abs(L(x)-L(y))) for x, y in zip(foot, p[8:11])])
                for foot in p[17:29].reshape(4, 3))
    capture = add(norm_up([p[29], p[30], .01]), lever)
    radius = add(a[70], mul(a[71], dtb))
    radius = add(radius, mul(norm_up(a[3:6]), b[81]))
    radius = add(radius, mul(mul(acceleration, mul(dtb, dtb)), .5))
    radius = add(add(add(radius, capture), b[74]), mul(b[86], b[81]))
    distance = down(norm(b[18:21].astype(L)-(a[:3].astype(L)+a[3:6].astype(L)*L(tau))))
    separation = down(distance-radius-add(1e-9, mul(2e-12, abs(distance))))
    result = dict(broad_valid=True, broad_not_excluded=separation <= 0,
                  broad_separation_m=separation, vertical_valid=True,
                  vertical_applicable=False, vertical_not_excluded=True,
                  vertical_separation_m=None, vertical_velocity_separation_mps=None)
    x = a[:10].astype(L); previous = a[14:18].astype(L); par = p.astype(L)
    dt = L(.05); h = steps*dt
    q = x[6:10]/norm(x[6:10])
    tilt = 2*np.arctan2(np.hypot(q[1], q[2]), np.hypot(q[0], q[3]))
    angles = []
    angle = tilt+L(a[72])
    for k in range(steps):
        rate = [min(L('1.5')+L('1.5e-8'), abs(v)+L(a[80])+(k+1)*(L('.15')+L('1.15e-8')))
                for v in previous[1:]]
        angle += norm(rate)*dt
        angles.append(angle+(k+1)*L('16e-8'))
    if b[81] != 0 or angle > 1: return result
    centroid = np.zeros(3)
    for foot in p[17:29].reshape(4, 3): centroid += foot/4.
    lever = L(norm_up(centroid-p[8:11]))
    horizontal = np.hypot(par[14], par[15])+L('.15')+L(norm_up(centroid-p[11:14]))
    dq = b[24:28]/np.linalg.norm(b[24:28])
    rd = core.roll.point.rotate(dq)
    deck_tilt = np.arctan2(np.hypot(L(rd[2, 0]), L(rd[2, 1])), abs(L(rd[2, 2])))
    sideways = np.sin(min(np.arccos(L(-1))/2, deck_tilt+L(b[76])))
    omega = L(norm_up(b[28:31]))+L(b[77])
    low = par[1]-30/par[0]; high = par[1]
    arithmetic = L('1e-9')+L('2e-12')*(1+abs(x[2])+abs(L(b[20]))+horizontal+lever)
    va = steps*L('1e-8')+max(abs(low), high)*steps*L('1e-10')+arithmetic
    pa = steps*(1+h)*L('1e-8')+(L(norm_up(a[3:6]))+max(abs(low), high)*h)*steps*L('1e-10')
    pa += L('16e-8')*(horizontal+lever)+arithmetic
    required = L(b[20])-L(b[74])-horizontal*sideways-L('.01')-lever-pa
    terminal_v = L(b[23])+L(b[75])+L('.15')*sideways+L('.05')+omega*(horizontal+lever)+L('.20')*lever+va
    v_min = x[5]-L(a[71]); v0 = min(x[5]+L(a[71]), terminal_v-low*h)
    velocity_separation = v_min+low*h-terminal_v
    reachable = x[2]+L(a[70])+h*v0+low*h*h/2
    budget = max(L(0), terminal_v-v0-low*h)
    fractions = [L(0), L('.5'), L('.5'), L(1)]
    weights = [L(1)/6, L(1)/3, L(1)/3, L(1)/6]
    for k in range(steps):
        for f, w in zip(fractions, weights):
            extra = min(budget, dt*w*(high-low))
            reachable += (h-(k+f)*dt)*extra; budget -= extra
    reachable += pa
    free = x[2]+L(a[70])+h*(x[5]+L(a[71]))
    for k in range(steps):
        thrust = max(L(0), previous[0]-L(a[79])-(k+1)*(3+L('4e-8')))
        angle_free = tilt+L(a[72])+(k+1)*(L('1.5')*np.sqrt(L(3))*dt+L('16e-8'))
        cosine = np.nextafter(np.cos(angle_free), L(-np.inf))
        free += dt*(h-(k+L('.5'))*dt)*(high-thrust*cosine/par[0])
    free += pa
    stage_lo = []; stage_hi = []
    for k in range(steps):
        change = (k+1)*(3+L('4e-8'))
        minimum = max(L(0), previous[0]-L(a[79])-change)
        maximum = min(L(30), previous[0]+L(a[79])+change,L(terminal_thrust_upper)+L('60e-8')+(steps-1-k)*(3+L('4e-8')))
        stage_lo.append(high-maximum/par[0])
        stage_hi.append(high-minimum*np.nextafter(np.cos(angles[k]), L(-np.inf))/par[0])
    velocity_base = sum(dt*v for v in stage_lo)
    position_base = sum(dt*(h-(k+L('.5'))*dt)*v for k, v in enumerate(stage_lo))
    velocity_separation = max(velocity_separation, v_min+velocity_base-terminal_v)
    stage_v0 = min(x[5]+L(a[71]), terminal_v-velocity_base)
    stage = x[2]+L(a[70])+h*stage_v0+position_base
    budget = max(L(0), terminal_v-stage_v0-velocity_base)
    for k in range(steps):
        for f, w in zip(fractions, weights):
            extra = min(budget, dt*w*(stage_hi[k]-stage_lo[k]))
            stage += (h-(k+f)*dt)*extra; budget -= extra
    stage += pa
    epsilon = L('30e-8'); slew = 3+L('4e-8')
    tl = [max(L(0), previous[0]+epsilon-L(a[79])-(k+1)*slew) for k in range(steps)]
    th = [min(30+2*epsilon, previous[0]+epsilon+L(a[79])+(k+1)*slew,L(terminal_thrust_upper)+2*epsilon+(steps-1-k)*slew) for k in range(steps)]
    if any(lo>hi for lo,hi in zip(tl,th)):
        result.update(vertical_valid=False,vertical_applicable=False,vertical_not_excluded=True)
        return result
    cosine = [np.nextafter(np.cos(v), L(-np.inf)) for v in angles]
    coupled = stage
    for grid in range(4*steps+1):
        lam = grid*dt/4; coefficient = []; offset = L(0); support = L(0); magnitude = L(0)
        for k in range(steps):
            c = L(0)
            for f, w in zip(fractions, weights):
                weight = dt*w*(h-(k+f)*dt-lam)
                constant = weight*(high+(epsilon/par[0] if weight >= 0 else 0))
                offset += constant; magnitude += abs(constant)
                c -= weight*(cosine[k] if weight >= 0 else 1)/par[0]
            coefficient.append(c)
            term = c*(th[k] if c >= 0 else tl[k]); support += term; magnitude += abs(term)
        for i in range(steps-1, -1, -1):
            for j in range(i+1, steps):
                if coefficient[i] >= 0: break
                saving = th[j]-tl[i]-(j-i)*slew
                if coefficient[j] <= 0 or saving <= 0: continue
                paired = min(-coefficient[i], coefficient[j])
                support -= paired*saving; magnitude += abs(paired*saving)
                coefficient[i] += paired; coefficient[j] -= paired
        base = x[2]+L(a[70])+lam*terminal_v+(h-lam)*(x[5]+L(a[71]))
        bound = base+offset+support+pa+L('1e-9')+L('2e-12')*(1+magnitude+abs(base))
        coupled = min(coupled, bound)
    reachable = min(reachable, free, stage, coupled)
    vs = down(velocity_separation)
    separation = down(down(required)-up(reachable)) if velocity_separation <= 0 else None
    result.update(vertical_applicable=True, vertical_separation_m=separation,
                  vertical_velocity_separation_mps=vs,
                  vertical_not_excluded=not (vs > 0 or (separation is not None and separation > 0)))
    return result


def entry_information_reference(receipt, state, previous, physical, terminal_release=False):
    mapping, initial, current = entry_packet_row(receipt, state, previous, physical)
    now = receipt['origin_s']
    current_quality = core.roll.point.reference(current)[1:40]
    next_state = np.array(state, float)
    for _ in range(10): next_state = core.roll.coverage.rk4(next_state, np.asarray(previous), np.asarray(physical), .005)
    next_row = current.copy(); next_row[:10] = next_state
    request = dict(packet=mapping, initial=initial, holds=[[now+1., *previous, .001, .0001]],
                   points=[(now+v['tau'], k) for k, v in enumerate(receipt['forecast'])], terminal_begin=now+1.)
    plan = core.roll.rollout(request)
    deferral = None
    horizon_end = Fraction(now) + Fraction(min(receipt['trusted_horizon_s'], receipt['forecast'][-1]['tau']))
    for cell in plan['cells']:
        right = cell['right']
        if Fraction(right['use'][2]) > horizon_end:
            deferral = 'INFORMATION_DEFERRED: endpoint prediction rejected: ; full uncertain interval exceeds trusted coverage'
            break
        # A single component with its velocity radius removed already exceeds the full speed envelope.
        if abs(right['row'][5]) - right['row'][71] > current[82]:
            deferral = 'INFORMATION_DEFERRED: whole-cell UAV motion envelope inconsistent with ZOH physics/balls'
            break
    terminal_thrust_upper = min(30.,physical[0]*physical[1]) if terminal_release else 30.
    offers = []
    for n in range(1, 21):
        use = plan['cells'][n*10-1]['right']
        held = core.roll.coverage.mapped(plan, use)
        reference = entry_capture_reference(held)
        quality = core.roll.point.reference(reference)[40:82]
        T = now+receipt['forecast'][n*10]['tau']
        following = entry_screens(next_row, held, n-1, terminal_thrust_upper) if n > 1 else None
        excluded = following is not None and ((following['broad_valid'] and not following['broad_not_excluded']) or
                    (following['vertical_valid'] and following['vertical_applicable'] and not following['vertical_not_excluded']))
        q = bool(np.isfinite(quality).all() and np.all(quality > 1e-9+2e-12*np.abs(quality)))
        offers.append(dict(N=n, T=T, reference_quality_values=quality.tolist(),
                           reference_state=reference[:10].tolist(), reference_control=reference[10:14].tolist(),
                           execution_radii=held[70:74].tolist(), source_radii=held[74:78].tolist(),
                           tail_budget=T+1. <= 1030., quality_pass=q, nextscreen=following,
                           policy_eligible=bool(np.all(current_quality >= 0) and T+1. <= 1030. and q and n > 1 and not excluded)))
    return dict(current_quality_values=current_quality.tolist(), current39_nonnegative=bool(np.all(current_quality >= 0)),
                held_next_state=next_state.tolist(), offers=offers, rollout_deferral=deferral)



def audit_information_math(event,receipt,frame,physical,actual_cache_time,time_origin=1000.,
                           require_clock_grid=False,terminal_release=False):
    """Rebuild information-only numbers from verified inputs; never qualify a candidate."""
    need(event.get('scope')=='INFORMATION_POLICY_ONLY_NOT_WITNESS','ENTRY_INFORMATION_SCOPE')
    if terminal_release:
        need('terminal_thrust_upper_n' in event,'MISSING_TERMINAL_THRUST_POLICY')
        if receipt is None:need(event['terminal_thrust_upper_n'] is None,'CAP_WITHOUT_CURRENT_SOURCE')
        else:close(event['terminal_thrust_upper_n'],min(30.,physical[0]*physical[1]),0.)
    else:need('terminal_thrust_upper_n' not in event,'UNDECLARED_TERMINAL_THRUST_POLICY')
    cache_ok=audit_cache_creation_pair(event,actual_cache_time,time_origin)
    clock_pairs=audit_first_confirmation_clock_pairs(event,receipt,frame,time_origin,require_clock_grid)
    initial=dict(current_thrust_error_n=0.,previous_thrust_error_n=.001,previous_rate_error_radps=.0001,
                 uav=[.0001]*4,uav_motion=[5.,20.,3.,4.],held_thrust_error_n=.001,held_rate_error_radps=.0001)
    empty=dict(initial,uav=[0.]*4,uav_motion=[0.]*4,held_thrust_error_n=0.,held_rate_error_radps=0.)
    need(event.get('initial_execution')==initial or (receipt is None and event.get('initial_execution')==empty),
         'ENTRY_INITIAL_EXECUTION')
    offers=event['offers20'];need(len(offers) in (0,20),'ENTRY_ALL_ORIGINAL_OFFERS')
    reference_fields=['reference_quality_values','execution_radii','source_radii','reference_state','reference_control']
    deferral=None
    if receipt is None:
        need(not event['source_valid'] and event['current_quality_values'] is None and
             event['held_next_state'] is None and not event['current39_nonnegative'] and
             not event['information_ready'],'ENTRY_INVALID_SOURCE_CLAIM')
        for row in offers:
            need(not row['quality_pass'] and not row['policy_eligible'] and all(row[k] is None for k in
                 ['reference_quality_values','execution_radii','source_radii','reference_state','reference_control','nextscreen']),
                 'ENTRY_INVALID_SOURCE_MATH')
        expected=None
    else:
        need(event['source_valid'] and event['now']==receipt['origin_s'],'ENTRY_SOURCE_VALIDITY')
        need(len(receipt['forecast'])==201 and all(p['tau']==k/200. for k,p in enumerate(receipt['forecast'])) and
             receipt['trusted_horizon_s']>=1.,'ENTRY_ORIGINAL_SOURCE_GRID')
        expected=entry_information_reference(receipt,frame['plant_state'],frame['actual_previous'],physical,terminal_release)
        for value,pair in zip(expected['offers'],clock_pairs):
            value['policy_eligible']=value['policy_eligible'] and cache_ok and pair
        need(len(offers)==20,'ENTRY_ALL_ORIGINAL_OFFERS')
        close(event['current_quality_values'],expected['current_quality_values'],1e-10)
        close(event['held_next_state'],expected['held_next_state'],1e-10)
        need(event['current39_nonnegative']==expected['current39_nonnegative'],'ENTRY_CURRENT39_POLICY')
        deferral=expected['rollout_deferral']
        if deferral is not None:
            need(event['reason']==deferral and event['information_ready'] is False,'ENTRY_ROLLOUT_DEFERRAL_REASON')
    for index,row in enumerate(offers):
        need(row['N']==index+1 and row['h']==(index+1)/20. and math.isfinite(row['T']),
             'ENTRY_ORIGINAL_OFFER_ORDER')
        need(row['tail_budget']==(row['T']+1.<=1030.),'ENTRY_ORIGINAL_TAIL_BUDGET')
        if index:need(row['T']>offers[index-1]['T'],'ENTRY_ORIGINAL_OFFER_ORDER')
        if expected is None:continue
        value=expected['offers'][index];need(row['T']==value['T'],'ENTRY_SOURCE_COARSE_TIME')
        if deferral is not None:
            need(row['quality_pass'] is False and row['policy_eligible'] is False and
                 all(row[key] is None for key in (*reference_fields,'nextscreen')), 'ENTRY_ROLLOUT_DEFERRAL_FIELDS')
            continue
        for key in reference_fields:
            close(row[key],value[key],1e-10)
        need(row['quality_pass']==value['quality_pass'] and row['policy_eligible']==value['policy_eligible'],
             'ENTRY_REFERENCE_POLICY')
        a,b=row['nextscreen'],value['nextscreen']
        need((a is None)==(b is None),'ENTRY_NEXTSCREEN_INTERVAL')
        if b is not None:
            need(a['remaining_steps']==index,'ENTRY_NEXTSCREEN_INTERVAL')
            for key,want in b.items():
                got=a[key]
                if isinstance(want,bool) or want is None:need(got==want,'ENTRY_NEXTSCREEN: '+key)
                else:close(got,want,1e-10)
    if expected is not None and deferral is None:
        need(event['information_ready']==any(row['policy_eligible'] for row in expected['offers']),
             'ENTRY_INFORMATION_READY')
    return expected


def audit_information_search(event,pending,phase):
    """Project the original longest-first cyclic order; true pending bypasses quality only."""
    need(event['pending_T']==pending and event['phase']==phase,'ENTRY_REAL_PENDING_OR_PHASE')
    bypass=pending is not None or phase==1
    offers=event['offers20'];all_times=[row['T'] for row in offers]
    offset=event['old_offset'];need(isinstance(offset,int) and offset>=0,'ENTRY_OLD_OFFSET')
    reverse=list(reversed(all_times))
    order=reverse[offset%len(reverse):]+reverse[:offset%len(reverse)] if reverse else []
    eligible=[]
    for row in offers:
        need(row['policy_applied']==(not bypass),'ENTRY_PENDING_QUALITY_MASK')
        selected=row['tail_budget'] and (bypass or row['policy_eligible'])
        if 'search_eligible' in row:need(row['search_eligible']==selected,'ENTRY_SEARCH_ELIGIBILITY')
        if selected:eligible.append(row['T'])
    wanted=[T for T in order if T in eligible]
    need(event['eligible_times']==eligible and event['ordered_times']==wanted,'ENTRY_ORIGINAL_POOL_PROJECTION')
    effective=list(reversed(eligible)).index(wanted[0]) if wanted else 0
    need(event['effective_offset']==effective,'ENTRY_EFFECTIVE_OFFSET')
    if pending is not None and pending in all_times and pending+1.<=1030.:
        need(pending in eligible,'ENTRY_PENDING_DROPPED_BY_QUALITY')


def entry_pending_before(events,index):
    """Read the prior original Window result; full reader still verifies each solver artifact."""
    pending=None;phase=0;aborted=False
    for i,event in enumerate(events[:index]):
        if event['kind']=='PLAN':
            if aborted:continue
            phase=event['state'];need(phase in (0,1,2,3),'ENTRY_WINDOW_PHASE')
            T=event.get('selected_time');pending=None
            if phase==0 and T is not None:
                endpoint=[e for e in events[:index] if e['kind']=='OBSERVED_ENDPOINT_RESULTS' and e['time']==event['time']]
                need(len(endpoint)==1,'ENTRY_PENDING_ENDPOINT_RECORD')
                bound=[v for v in endpoint[0]['endpoints'] if v['time']==T and v['status']==5 and
                       all(flag is True or (type(flag) is int and flag==1)
                           for flag in (v.get('eligible'),v.get('solver')))]
                need(len(bound)==1,'ENTRY_PENDING_WITHOUT_REAL_BOUND')
                pending=T
        elif event['kind']=='EARLY_HANDOVER_CANCEL':
            need(event['reason']=='SAFE_ABORT_NOT_RECOVERY' and event['task_state']==3,'ENTRY_SOFT_ABORT_STATE')
            phase=3;pending=None
            aborted=True
    return pending,phase


def audit_entry_scheduling(events, publications=None, source_usage=None, certified=False):
    """Bind filtered offsets to actual original-pool attempts; an effective offset is not a cursor."""
    info=unique([e for e in events if e['kind']=='ENTRY_INFORMATION'],lambda e:e['time'],'DUPLICATE_ENTRY_INFORMATION')
    plans=unique([e for e in events if e['kind']=='PLAN'],lambda e:e['time'],'DUPLICATE_ENTRY_PLAN')
    accounts=unique([e for e in events if e['kind']=='SEARCH_ACCOUNTING'],lambda e:e['time'],'DUPLICATE_ENTRY_SEARCH')
    observed=unique([e for e in events if e['kind']=='OBSERVED_ENDPOINT_RESULTS'],lambda e:e['time'],'DUPLICATE_ENTRY_ENDPOINTS')
    need(set(plans)==set(accounts),'ENTRY_SEARCH_ACCOUNTING_BIJECTION')
    cursor=0
    for index,event in enumerate(events):
        if event['kind']=='ENTRY_INFORMATION':need(event['old_offset']==cursor,'ENTRY_FULL_CURSOR')
        if event['kind']!='SEARCH_ACCOUNTING':continue
        now=event['time'];need(now in info and now in observed,'ENTRY_SEARCH_WITHOUT_CURRENT_INFORMATION')
        decision=info[now];plan=plans[now];offers=decision['offers20'];times=[r['T'] for r in offers]
        pending,phase=entry_pending_before(events,events.index(decision))
        offset=decision['effective_offset'];offered=decision['eligible_times'];ordered=decision['ordered_times'].copy()
        if phase==1 and certified:
            try:use=source_usage_audit.used_source_for_cycle(source_usage,plan['cycle'],'COMMIT')
            except source_usage_audit.Rejected as error:
                raise Rejected('ENTRY_UNAUDITED_COMMIT: '+str(error)) from error
            receipt=(publications or {}).get(use['packet_sequence'])
            need(receipt is not None and use['time']==now and use['origin_time']==receipt['origin_s'] and
                 use['packet_sequence']==receipt['sequence']+1 and use['artifact_hash']==receipt['artifact_sha256'] and
                 use['proof_prefix_hash']==receipt['proof_prefix_sha256'],'ENTRY_PINNED_ACCOUNTING_RECEIPT')
            times=[use['origin_time']+p['tau'] for p in receipt['forecast'][10::10]]
            locked=use['locked_Tc']
            remaining=times[use['initial_coarse_index']:]
            need(locked in times and (now==locked or now<locked and locked in remaining),'ENTRY_PINNED_LOCKED_TARGET')
            if now==locked:
                need(plan['state']==2 and plan['selected_time'] is None and plan['new_command'] is None,
                     'ENTRY_COMMIT_EXHAUSTION')
            offset=0;offered=ordered=[] if now==locked else [locked]
        elif phase==1:
            previous=[e for e in events[:events.index(decision)] if e['kind']=='PLAN']
            locked=previous[-1]['selected_time']
            ordered=[locked] if locked in offered else []
        elif pending in ordered:ordered.remove(pending);ordered.insert(0,pending)
        need(event['budget']==2 and event['offset']==offset,'ENTRY_ORIGINAL_SEARCH_BUDGET_OFFSET')
        need(plan['offered_times']==offered and plan['prefer_longest_horizon'],
             'ENTRY_FILTERED_WINDOW_INPUT')
        need([r['time'] for r in event['endpoints']]==times and
             [r['time'] for r in observed[now]['endpoints']]==times,'ENTRY_SEARCH_ALL20_ACCOUNTING')
        tried=event['attempted_times'];need(len(tried)==len(set(tried))==plan['attempts'] and len(tried)<=2,
                                            'ENTRY_ORIGINAL_MAXIMUM_TWO_ATTEMPTS')
        actual=[r['time'] for r in observed[now]['endpoints'] if r['status'] is not None]
        need(set(tried)==set(actual),'ENTRY_ACTUAL_ATTEMPT_SET')
        for row in observed[now]['endpoints']:
            expected=row['time'] in offered;eligible=row['eligible']
            need(eligible is expected or (type(eligible) is int and eligible==int(expected)),
                 'ENTRY_ACTUAL_ENDPOINT_ELIGIBILITY')
        need(tried==ordered[:len(tried)],'ENTRY_ACTUAL_SEARCH_ORDER')
        if tried and (not certified or plan['state']!=1):
            need(tried[-1] in times,'ENTRY_ATTEMPT_OUTSIDE_ORIGINAL_POOL')
            cursor=(20-times.index(tried[-1]))%20


def audit_entry_policy(data,events,frames,observations,publications,floor_commits,entry,source_usage=None):
    """Audit adjacent A, current S, rebuilt I and the first actual permitted ENTRY."""
    information=[(i,e) for i,e in enumerate(events) if e['kind']=='ENTRY_INFORMATION']
    unique([e for _,e in information],lambda e:e['tick'],'DUPLICATE_ENTRY_INFORMATION')
    by_tick={e['tick']:e for _,e in information}
    required_entry=None;reports=[]
    for index,event in information:
        tick=event['tick'];now=event['now']
        need(tick in frames and event['cycle']==tick and event['time']==now==frames[tick]['origin'],
             'ENTRY_INFORMATION_CURRENT_FRAME')
        frame=frames[tick];obs=observations.get(now)
        need(obs is not None and obs['cycle']==tick,'ENTRY_INFORMATION_OBSERVED_INPUT')
        close(obs['body_p'],frame['observation']['body_position_ned'],0.)
        close(obs['body_v'],frame['observation']['body_velocity_ned'],0.)
        need([row['T'] for row in event['offers20']]==obs['source_endpoints'],'ENTRY_ORIGINAL_OBSERVED_COARSE')
        prior=[p for p in floor_commits if p['time']<now]
        need(prior,'ENTRY_INFORMATION_BEFORE_FLOOR_COMMIT')
        last=prior[-1];anchor=event['anchor']
        need(anchor is not None and set(anchor)==set(last),'ENTRY_COMMIT_ANCHOR')
        for key,value in last.items():
            if key=='control':close(anchor[key],value,0.)
            else:need(anchor[key]==value,'ENTRY_COMMIT_ANCHOR: '+key)
        previous=[a for a in events[:index] if a['kind']=='ADOPT']
        need(previous,'ENTRY_NO_ACTUAL_PREVIOUS_ADOPTION')
        actual=previous[-1];close(frame['actual_previous'],actual['u'],0.)
        A=(last['tick']+1==tick and last['epoch']==data.get('epoch',obs['epoch']) and abs(last['hold_end_s']-now)<=1e-10 and
           last['adoption_sequence']==actual['sequence'] and last['control']==actual['u'])
        need(event['anchor_valid']==A,'ENTRY_ADJACENT_ACTUAL_ANCHOR')
        receipt=publications.get(tick+1)
        S=(frame['ready'] and not frame['failed'] and receipt is not None and
           receipt['origin_s']==now==receipt['observation_time_s'] and bool(obs['valid']))
        need(event['source_valid']==S,'ENTRY_CURRENT_VERIFIED_SOURCE')
        if S:receipt=current_source(event,frame,publications,obs)
        else:receipt=None
        audit_information_math(event,receipt,frame,data['physical'],actual['time'],data.get('time_origin',1000.),
                               data.get('forecast_continuity_policy')=='certified_forecast_continuity_v1',
                               data.get('terminal_handover_policy')=='observed_terminal_thrust_release_v1')
        pending,phase=entry_pending_before(events,index)
        audit_information_search(event,pending,phase)
        entered=entry is not None and entry['time']<now
        need(event['entered_before']==entered,'ENTRY_ENTERED_BEFORE')
        if not entered and A and S and event['information_ready'] and required_entry is None:
            required_entry=event
        reports.append(dict(tick=tick,time=now,anchor_valid=A,source_valid=S,
                            information_ready=event['information_ready'],pending_T=pending,phase=phase))
    if floor_commits:
        first=floor_commits[0]
        for tick,frame in frames.items():
            now=frame['origin']
            if tick<=first['tick']:continue
            need(frame.get('physical_refinement_requested') is True,'ENTRY_REFINEMENT_REQUEST_CAUSALITY')
            recovery=any(e['kind']=='RECOVERY_BEGIN' and e['time']<now for e in events)
            contact=any(e['kind']=='POSTCAPTURE_POSITION_ACK' and e['time']<=now for e in events)
            if not recovery and not contact:
                need(tick in by_tick,'MISSING_FLOOR_ENTRY_INFORMATION')
    for tick,frame in frames.items():
        if not any(p['tick']<tick for p in floor_commits):
            need(not frame.get('physical_refinement_requested',False),'ENTRY_REFINEMENT_BEFORE_FLOOR_COMMIT')
    if entry is not None:
        need(required_entry is not None and entry['tick']==required_entry['tick'] and entry['time']==required_entry['now'],
             'ENTRY_NOT_FIRST_A_S_I')
        need(entry['adoption_sequence']==required_entry['anchor']['adoption_sequence'],'ENTRY_ADOPTION_ANCHOR')
        need(events.index(entry)==events.index(required_entry)+1,'ENTRY_NOT_IMMEDIATE_INFORMATION_SUCCESSOR')
    else:need(required_entry is None,'MISSING_FIRST_A_S_I_ENTRY')
    audit_entry_scheduling(events,publications,source_usage,
        data.get('forecast_continuity_policy')==source_usage_audit.POLICY)
    return reports


def unique(rows,key,reason):
    result={}
    for row in rows:
        k=key(row);need(k not in result,reason);result[k]=row
    return result


def raw_native(row):return np.array([float(row[k]) for k in ['T','wx','wy','wz']])


def recovery_governed(previous,requested,dt):
    """Original actual harness bounded governor, including its inward slew correction."""
    previous,requested=np.asarray(previous,float),np.asarray(requested,float)
    lower,upper=np.array([0.,-1.5,-1.5,-1.5]),np.array([30.,1.5,1.5,1.5])
    need(previous.shape==requested.shape==(4,) and np.isfinite(previous).all() and
         np.isfinite(requested).all() and requested[0]>0 and 0<dt<=.05 and
         np.all(previous>=lower) and np.all(previous<=upper),'INVALID_RECOVERY_GOVERNOR_INPUT')
    return core.actual.governed(previous,requested,dt)


def native_row_audit(row,integral,parameters):
    """Advance exactly the actual CSV row; candidate native copies never reach this state."""
    need(int(row['reset']) in (0,1),'INVALID_NATIVE_RESET')
    if int(row['reset']):integral[:]=0
    need(0 < float(row['dt']) <= .05 and float(row['scale']) == 29.43,'NATIVE_DT_OR_SCALE')
    output=core.native.controller(row,integral,parameters)
    saved=[core.native.vec(row,k) for k in ['ovx ovy ovz','oax oay oaz','tx ty tz','dqw dqx dqy dqz','wx wy wz']]+[float(row['T']),float(row['body_tz'])]
    maximum=0.
    for index,(got,want) in enumerate(zip(output,saved)):
        got,want=np.asarray(got,float),np.asarray(want,float)
        if index==3 and np.dot(got,want)<0:want=-want
        need(got.shape==want.shape and np.array_equal(np.isnan(got),np.isnan(want)),'NATIVE_OUTPUT_MASK')
        finite=np.isfinite(got)
        if np.any(finite):maximum=max(maximum,close(got[finite],want[finite],5e-5))
    return maximum


def bind_actual_body(event,row,frame,previous,physical):
    state=np.asarray(frame['plant_state'],float);physical=np.asarray(physical,float)
    close(frame['actual_previous'],previous,0.)
    rotation=core.roll.point.rotate(state[6:10]);arm=-physical[8:11];omega=np.asarray(previous[1:])
    expected=[state[:3]+rotation@arm,state[3:6]+rotation@np.cross(omega,arm),
              np.array([0.,0.,physical[1]])-previous[0]/physical[0]*rotation[:,2]+rotation@np.cross(omega,np.cross(omega,arm)),state[6:10]]
    for part,keys,value in zip(['position','velocity','acceleration','q_wxyz'],['px py pz','vx vy vz','ax ay az','qw qx qy qz'],expected):
        close(event['body'][part],value,1e-10);close([float(row[k]) for k in keys.split()],value,1e-10)
    close(event['body']['position'],frame['observation']['body_position_ned'],0.)
    close(event['body']['velocity'],frame['observation']['body_velocity_ned'],0.)


def bind_native_input(event,row):
    for part,keys in [('position','px py pz'),('velocity','vx vy vz'),('acceleration','ax ay az'),('q_wxyz','qw qx qy qz')]:
        close(event['body'][part],[float(row[k]) for k in keys.split()],0.)
    for part,keys in [('position','spx spy spz'),('velocity','svx svy svz'),('acceleration','sax say saz')]:
        got=np.array([float('nan') if x is None else x for x in event['setpoint'][part]])
        want=np.array([float(row[k]) for k in keys.split()]);need(np.array_equal(np.isnan(got),np.isnan(want)),'ACTUAL_NATIVE_SETPOINT_MASK')
        mask=np.isfinite(got)
        if np.any(mask):close(got[mask],want[mask],0.)
    close(event['setpoint']['yaw'],float(row['yaw']),0.)
    expected=event['setpoint'].get('yawspeed');saved=float(row['yawspeed'])
    need((expected is None and math.isnan(saved)) or (expected is not None and expected==saved),'ACTUAL_NATIVE_YAWSPEED')


def bind_instant(event,observed,frame,frames):
    """Conjoin original OBSERVED_INPUT, actual body and sampled visual quaternion with enter gates."""
    need(observed is not None and observed['cycle']==event['tick'] and observed['time']==event['now'],'MISSING_CURRENT_OBSERVED_INPUT')
    sample=frame['observation'];instant=event['instant']['input'];body=event['body'];now=event['now']
    close(observed['body_p'],body['position'],0.);close(observed['body_v'],body['velocity'],0.)
    close(body['position'],sample['body_position_ned'],0.);close(body['velocity'],sample['body_velocity_ned'],0.)
    fresh=bool(observed['visual_fresh']);need(not fresh or (sample['available'] and sample['time_s']==now and observed['quality_age']==0.),'VISUAL_FRESH_NOT_CURRENT_SAMPLE')
    need(bool(instant['visual_fresh'])==fresh,'ORIGINAL_VISUAL_FRESH_MISMATCH')
    age=observed['quality_age'];age=float('inf') if age is None else age
    if math.isfinite(age):close(instant['visual_age_s'],age,0.)
    else:need(instant['visual_age_s'] is None,'ORIGINAL_VISUAL_AGE_MISMATCH')
    estimate=observed.get('estimate');valid=estimate is not None
    if valid:valid=all(math.isfinite(x) for key in ['p','v'] for x in estimate[key]) and math.isfinite(estimate['time'])
    need(instant['estimate_valid']==valid,'ORIGINAL_ESTIMATE_VALID_MISMATCH')
    prediction=valid and math.isfinite(estimate['cv_age']) and estimate['cv_age']>=0
    need(instant['prediction_valid']==prediction,'ORIGINAL_PREDICTION_VALID_MISMATCH')
    if valid:
        close(instant['horizontal_error_m'],np.linalg.norm(np.array(estimate['p'][:2])-body['position'][:2]),1e-12)
        close(instant['horizontal_relative_speed_mps'],np.linalg.norm(np.array(estimate['v'][:2])-body['velocity'][:2]),1e-12)
        close(instant['relative_height_m'],estimate['p'][2]-body['position'][2],1e-12)
    if math.isfinite(age) and 0<=age<=.2:
        target=now-age
        samples=[f['observation'] for f in frames.values() if f['observation']['time_s']==target and f['observation']['available']]
        need(len(samples)==1,'MISSING_LAST_ACCEPTED_ATTITUDE_SAMPLE')
        w,x,y,z=samples[0]['quaternion_wxyz']
        # Hamilton product observation * (0,1,0,0), exactly the original Warmup convention.
        w,x,y,z=-x,w,z,-y
        roll=math.atan2(2*(w*x+y*z),1-2*(x*x+y*y));pitch=math.asin(max(-1.,min(1.,2*(w*y-z*x))))
        close([instant['deck_roll_rad'],instant['deck_pitch_rad']],[roll,pitch],1e-12)
    else:need(instant['deck_roll_rad'] is None and instant['deck_pitch_rad'] is None,'ORIGINAL_STALE_ATTITUDE_MISMATCH')
    close(instant['now_s'],now,0.)
    sanitized={k:float('nan') if v is None else v for k,v in instant.items()}
    reasons=core.instant_reasons(sanitized)
    need(event['instant']['reject_reasons']==reasons and event['instant']['satisfied']==(reasons==0),'INSTANT_REJECT_MASK')
    return reasons


def current_source(event,frame,publications,observed):
    identity=event.get('source_identity');need(identity is not None,'MISSING_CURRENT_SOURCE_IDENTITY')
    receipt=publications.get(identity['sequence']+1)
    need(receipt is not None,'SOURCE_NOT_IN_ORIGINAL_VERIFIED_PUBLICATIONS')
    need(frame['ready'] and not frame['failed'] and frame['tick']==identity['sequence'] and frame['origin']==event['now'],'SOURCE_FRAME_NOT_CURRENT')
    for key in ['epoch','sequence','origin_s','observation_time_s','artifact_sha256','proof_prefix_sha256']:
        need(identity[key]==receipt[key],'CURRENT_SOURCE_IDENTITY: '+key)
    need(receipt['origin_s']==event['now']==receipt['observation_time_s'] and observed['valid'] and observed['sequence']==identity['sequence']+1 and observed['epoch']==identity['epoch'],'ORIGINAL_OBSERVED_SOURCE_MISMATCH')
    return receipt


def bind_baseline_xy(event,observed):
    """The proposed controller replaces only baseline z/vz; auxiliary axes keep original semantics."""
    for part,key in [('position','position_sp'),('velocity','velocity_sp')]:
        got,want=event['setpoint'][part][:2],observed[key][:2]
        need(len(got)==len(want)==2 and all((x is None)==(y is None) for x,y in zip(got,want)),
             'PROPOSED_BASELINE_XY_MASK')
        for x,y in zip(got,want):
            if x is not None:need(math.isfinite(x) and x==y,'PROPOSED_BASELINE_XY_VALUE')
    need(event['setpoint']['yaw']==0. and event['setpoint'].get('yawspeed') is None and
         event['setpoint']['acceleration']==[None,None,None],'PROPOSED_BASELINE_AUXILIARY')


def hold_audit(event,row,last_setpoint):
    need(last_setpoint is not None,'HOLD_WITHOUT_LAST_ADOPTED_POSITION_TARGET')
    close([float(row[k]) for k in ['spx','spy','spz']],last_setpoint['position'],0.)
    close(float(row['yaw']),last_setpoint['yaw'],0.)
    need(all(math.isnan(float(row[k])) for k in ['svx','svy','svz','sax','say','saz','yawspeed']),'UNQUALIFIED_HOLD_FEEDFORWARD_NOT_CLEARED')
    need(not event['committed'] and not event['adoption']['accepted'] and event['reference_after']==event['reference_before'],'REJECTED_TRIAL_REFERENCE_OR_ADOPTION_CHANGED')


def bootstrap_audit(event,row,observed,frame,started):
    need(not started,'BOOTSTRAP_AFTER_PROPOSED_STARTED')
    need(0<=event['tick']<100 and event['mode']=='UNQUALIFIED_ORIGINAL_BOOTSTRAP' and
         not frame['ready'] and event.get('source_identity') is None,'BOOTSTRAP_NOT_ORIGINAL_H0_PREFIX')
    need(event['reference_before']==dict(initialized=False,height_reference_m=0.) and
         event['reference_after']==event['reference_before'] and event.get('reference_trial') is None and
         not event['admitted'] and not event['committed'] and not event['adoption']['accepted'],'BOOTSTRAP_REFERENCE_OR_COMMIT_CHANGED')
    need(observed is not None and observed['time']==event['now'] and observed['cycle']==event['tick'],'BOOTSTRAP_MISSING_ORIGINAL_OBSERVED_INPUT')
    for keys,field in [('spx spy spz','position_sp'),('svx svy svz','velocity_sp')]:
        got=np.array([float(row[k]) for k in keys.split()]);want=np.array([float('nan') if x is None else x for x in observed[field]])
        need(got.shape==want.shape and np.array_equal(np.isnan(got),np.isnan(want)),'BOOTSTRAP_ORIGINAL_SP_MASK')
        mask=np.isfinite(want);need(np.array_equal(got[mask],want[mask]),'BOOTSTRAP_ORIGINAL_SP_VALUE')
    need(all(math.isnan(float(row[k])) for k in ['sax','say','saz','yawspeed']) and float(row['yaw'])==0.,'BOOTSTRAP_ORIGINAL_AUXILIARY_SP')


def row_setpoint(row):return dict(position=[float(row[k]) for k in ['spx','spy','spz']],yaw=float(row['yaw']))


def audit_approach_events(case,data,events,publications,native_parameters,source_usage=None):
    """Audit the entire actual native history plus P state/adoption causality; no full-mission verdict.

    publications is the existing verify_sources output keyed by raw Source sequence+1.
    The caller still must run all original Source, actor, physical, capture and continuous checks.
    Parameters are explicitly supplied (stored case member plus SHA at the final caller), never discovered.
    """
    policy=data.get('entry_information_policy')
    need(policy is None or policy==ENTRY_POLICY,'ENTRY_INFORMATION_POLICY')
    for event in events:
        if event['kind']=='ENTRY_INFORMATION':
            need(event.get('schema')==ENTRY_POLICY,'ENTRY_INFORMATION_SCHEMA')
            need(policy==ENTRY_POLICY,'ENTRY_INFORMATION_POLICY_MISSING')
    case=Path(case);native_paths=list(case.glob('*_native.csv'));need(len(native_paths)==1,'ONE_ACTUAL_NATIVE_CSV_REQUIRED')
    with native_paths[0].open(newline='') as stream:rows=list(csv.DictReader(stream))
    need(rows,'EMPTY_ACTUAL_NATIVE_HISTORY')
    for index,row in enumerate(rows):need(int(row['step'])==index,'NATIVE_STEP_ORDER')
    by_native=unique(rows,lambda e:float(e['time']),'DUPLICATE_NATIVE_TIME')
    frames=unique([json.loads(line) for line in (case/'source_frames.jsonl').read_text().splitlines()],lambda e:e['tick'],'DUPLICATE_SOURCE_FRAME')
    if any('physical_refinement_requested' in f for f in frames.values()):
        need(policy==ENTRY_POLICY,'ENTRY_INFORMATION_POLICY_MISSING')
    proposed=unique([e for e in events if e['kind']==P_KIND],lambda e:e['now'],'DUPLICATE_PROPOSED_TIME')
    unique(proposed.values(),lambda e:e['tick'],'DUPLICATE_PROPOSED_TICK')
    need(proposed,'NO_PROPOSED_APPROACH_RECORDS')
    observations=unique([e for e in events if e['kind']=='OBSERVED_INPUT'],lambda e:e['time'],'DUPLICATE_OBSERVED_INPUT')
    actors=unique([e for e in events if e['kind']=='POSITION_ACTUATOR_CONTROL'],lambda e:e['time'],'DUPLICATE_POSITION_ACTOR')
    recoveries=unique([e for e in events if e['kind']=='RECOVERY_CONTROL'],lambda e:e['time'],'DUPLICATE_RECOVERY_ACTOR')
    entries=[e for e in events if e['kind']=='PROPOSED_APPROACH_ENTRY'];need(len(entries)<=1,'DUPLICATE_APPROACH_ENTRY')
    entry=entries[0] if entries else None
    first_p=min(proposed)
    need('time_origin' not in data or first_p==data['time_origin']==float(rows[0]['time']),'MISSING_INITIAL_PROPOSED_DECISION')
    cache=np.asarray(data['initial_control'],float);integral=np.zeros(3,dtype=np.float32)
    reference=dict(initialized=False,height_reference_m=0.);last_setpoint=None;sequence=data.get('initial_adoption',1);seen=set();reports=[];maximum=0.;resets=0;h0=0;commits=0;recovery_rows=0;bootstrap_rows=0;proposed_started=False;reached=None;last_source=None;prior_time=-math.inf;floor_commits=[]
    for adoption in [e for e in events if e['kind']=='ADOPT']:
        now=adoption['time'];need(now>prior_time,'ACTUAL_ADOPTION_TIME_NOT_INCREASING');prior_time=now
        close(adoption['previous'],cache,0.);need(adoption['sequence']==sequence+1,'ACTUAL_ADOPTION_SEQUENCE');sequence=adoption['sequence']
        if adoption['producer']=='RECOVERY_GOVERNOR':
            need(now not in proposed,'PROPOSED_TRIAL_DURING_RECOVERY')
            need(now in by_native and now not in seen,'RECOVERY_NATIVE_CSV_BIJECTION');seen.add(now);row=by_native[now]
            need(int(row['step'])==len(seen)-1,'NATIVE_ACTUAL_HISTORY_ORDER')
            recovery=recoveries.get(now);need(recovery is not None and recovery['feedback_confirmed'],'MISSING_CONFIRMED_RECOVERY_ACTOR')
            close(recovery['previous'],cache,0.);close(recovery['native_requested'],raw_native(row),0.)
            need(0<recovery['hold_s']<=.05 and recovery['hold_s']==float(row['dt']),'RECOVERY_HOLD_DT')
            close(recovery_governed(cache,recovery['native_requested'],recovery['hold_s']),recovery['governed'],0.)
            close(recovery['governed'],adoption['u'],0.)
            resets+=int(row['reset']);maximum=max(maximum,native_row_audit(row,integral,native_parameters));recovery_rows+=1
            cache=np.asarray(adoption['u'],float);last_setpoint=row_setpoint(row);continue
        if adoption['producer']!='NATIVE_POSITION':
            need(now not in proposed,'PROPOSED_TRIAL_WITHOUT_POSITION_ADOPTION');cache=np.asarray(adoption['u']);continue
        need(now in by_native and now not in seen,'POSITION_NATIVE_CSV_BIJECTION');seen.add(now);row=by_native[now]
        need(int(row['step'])==len(seen)-1,'NATIVE_ACTUAL_HISTORY_ORDER')
        actor=actors.get(now);need(actor is not None and actor['confirmed'],'MISSING_CONFIRMED_POSITION_ACTOR')
        close(actor['previous'],cache,0.);close(core.actual.governed(cache,actor['requested'],actor['hold_s']),actor['governed'],0.);close(actor['governed'],adoption['u'],0.)
        need(actor['hold_s']==float(row['dt']),'ACTUAL_NATIVE_HOLD_DT')
        p=proposed.get(now);trial_report=None
        if first_p<=now and (entry is None or now<entry['time']):need(p is not None,'MISSING_PROPOSED_DECISION_FOR_POSITION_TICK')
        if p is not None:
            need(p['native_cold_start'] is False,'MAIN_NATIVE_COLD_START_FORBIDDEN')
            need(p['tick'] in frames and p['now']==now,'MISSING_CURRENT_SOURCE_FRAME')
            need(p['reference_before']==reference,'PROPOSED_REFERENCE_CHAIN')
            release=data.get('terminal_handover_policy')=='observed_terminal_thrust_release_v1'
            need(p.get('reference_policy')==('observed_release_compatible_approach_v1' if release else None),
                 'PROPOSED_REFERENCE_POLICY_BINDING')
            close(p['previous'],cache,0.)
            frame=frames[p['tick']];obs=observations.get(now)
            bind_actual_body(p,row,frame,cache,data['physical'])
            if last_setpoint is None:
                need(obs is not None and obs.get('position_sp') is not None,'MISSING_ORIGINAL_INITIAL_POSITION_TARGET')
                last_setpoint=dict(position=obs['position_sp'],yaw=0.)
            need(not frame['failed'],'SOURCE_MATH_FAILURE_NOT_A_HOLD_PERMISSION')
            stage=p.get('permission_stage');reason=p.get('reason','')
            if stage is None and reason.startswith('PROPOSED_COMPLETE_PATH'):stage='COVERAGE'
            if stage=='BOOTSTRAP':
                bootstrap_audit(p,row,obs,frame,proposed_started);bootstrap_rows+=1
                trial_report=dict(status='UNQUALIFIED_ORIGINAL_BOOTSTRAP_REPLAYED',committed=False)
            elif not p['admitted'] and (stage=='SOURCE' or p.get('mode')=='UNQUALIFIED_POSITION_HOLD'):
                proposed_started=True
                need(not frame['ready'] and p.get('source_identity') is None,'FALSE_H0_SOURCE_REASON')
                need(p.get('mode')=='UNQUALIFIED_POSITION_HOLD' and reason in ['UNQUALIFIED_POSITION_HOLD','PROPOSED_CURRENT_SOURCE'],'UNPROVEN_H0_REASON')
                hold_audit(p,row,last_setpoint);h0+=1;trial_report=dict(status='H0_INDEPENDENT_POSITION_HOLD',committed=False)
            else:
                proposed_started=True
                reasons=bind_instant(p,obs,frame,frames)
                if not p['admitted'] and (stage=='INSTANT' or reason=='PROPOSED_INSTANTANEOUS_GATE'):
                    need(reasons!=0 and reason=='PROPOSED_INSTANTANEOUS_GATE','FALSE_INSTANT_FAILURE_REASON')
                    hold_audit(p,row,last_setpoint);trial_report=dict(status='ORIGINAL_INSTANT_GATE_REJECTED',reject_reasons=reasons,committed=False)
                else:
                    need(reasons==0,'INSTANT_PERMISSION_MISSING')
                    receipt=current_source(p,frame,publications,obs)
                    if not p['admitted'] and stage not in ('COVERAGE','ADOPTION') and not reason.startswith('PROPOSED_COMPLETE_PATH'):
                        raise Rejected('UNPROVEN_FAILURE_STAGE: '+str(stage or reason))
                    bind_baseline_xy(p,obs)
                    candidate_integral=integral.copy()
                    if int(row['reset']):candidate_integral[:]=0
                    try:
                        trial_report=core.audit_trial(p,receipt,native_parameters,native_integral=candidate_integral,source_frame=frame,physical=data['physical'])
                    except AssertionError as error:
                        raise Rejected('INDEPENDENT_COVERAGE_MISMATCH: '+str(error)) from error
                    except Rejected as error:
                        need(not p['admitted'] and stage=='COVERAGE' and str(error) in ['ORIGINAL_PATH39_REJECTED','ONE_OF_TEN_CELLS_REJECTED'],'FAILED_TRIAL_EVIDENCE_NOT_REBUILT: '+str(error))
                        hold_audit(p,row,last_setpoint);trial_report=dict(status='ORIGINAL_FULL_PATH_INDEPENDENTLY_REJECTED',reason=str(error),committed=False)
                    else:
                        need(p['admitted'],'QUALIFIED_MATH_FALSELY_MARKED_REJECTED')
                        if p['committed']:
                            need(p['adoption']['accepted'] and p['adoption']['before_sequence']==sequence-1 and p['adoption']['sequence']==sequence and p['adoption']['actual_time']==now,'ACTUAL_COMMIT_ADOPTION_BINDING')
                            close(p['requested'],raw_native(row),0.);close(p['projected'],actor['requested'],0.);close(p['governed'],adoption['u'],0.);bind_native_input(p,row)
                            identity=p['source_identity'];source=(identity['epoch'],identity['sequence'],now)
                            need(last_source is None or (source[0]==last_source[0] and source[1]>last_source[1] and now>last_source[2]),'COMMITTED_SOURCE_NOT_ADVANCED')
                            last_source=source;reference=dict(p['reference_after']);commits+=1
                            if reached is None and p['reference_trial']['reached_test_height']:reached=dict(time=now,tick=p['tick'],adoption_sequence=sequence)
                            if p['reference_trial']['reached_test_height']:
                                floor_commits.append(dict(tick=p['tick'],time=now,hold_end_s=now+.05,
                                    epoch=identity['epoch'],adoption_sequence=sequence,control=list(adoption['u'])))
                        else:
                            need(not p['adoption']['accepted'],'UNCOMMITTED_ACCEPTED_CANDIDATE')
                            rejection=p.get('commit_rejection')
                            clock=[e for e in events if e['kind']=='PROPOSED_APPROACH_REJECT' and e.get('tick')==p['tick'] and e.get('candidate_now')==now]
                            need(rejection is not None and len(clock)==1 and clock[0]['reason']=='STALE_EXECUTION_TIME' and
                                 clock[0]['actual_time']!=now and rejection.get('actual_time')==clock[0]['actual_time'] and
                                 p['adoption']['actual_time']==clock[0]['actual_time'],'UNPROVEN_ADOPTION_FAILURE')
                            hold_audit(p,row,last_setpoint)
            need(p['reference_after']==reference,'PROPOSED_REFERENCE_AFTER_CHAIN')
            reports.append(dict(time=now,tick=p['tick'],audit=trial_report))
        else:close(raw_native(row),actor['requested'],0.)
        if p is not None and not p['committed']:close(raw_native(row),actor['requested'],0.)
        resets+=int(row['reset']);maximum=max(maximum,native_row_audit(row,integral,native_parameters))
        if p is not None and p['committed']:close(integral,trial_report['trial_native_integral_after'],0.)
        cache=np.asarray(adoption['u'],float);last_setpoint=row_setpoint(row)
    need(len(seen)==len(rows),'UNADOPTED_NATIVE_CSV_ROW')
    need(len(reports)==len(proposed),'UNPAIRED_PROPOSED_DECISION')
    information=[]
    if policy==ENTRY_POLICY:
        information=audit_entry_policy(data,events,frames,observations,publications,floor_commits,entry,source_usage)
    elif entry is not None:
        need(reached is not None,'ENTRY_WITHOUT_PREVIOUS_COMMITTED_REACHED')
        need(entry['tick']==reached['tick']+1 and abs(entry['time']-(reached['time']+.05))<=1e-10 and entry['adoption_sequence']==reached['adoption_sequence'],'ENTRY_NOT_NEXT_TICK_FROM_COMMITTED_REFERENCE')
    elif reached is not None and any(e.get('time',-math.inf)>reached['time'] for e in events):raise Rejected('MISSING_NEXT_TICK_APPROACH_ENTRY')
    return dict(status='PASS_PROPOSED_CAUSAL_AUDIT_ONLY',native_rows=len(rows),bootstrap_rows=bootstrap_rows,recovery_native_rows=recovery_rows,native_resets=resets,committed_trials=commits,h0_holds=h0,
        native_float_error=maximum,native_integral_after=integral.tolist(),reference_after=reference,trials=reports,entry=entry,entry_information=information,
        full_offline_functional_pass=False,strict_qualification=False,source_math_rerun=False,original_physical_reader_modified=False)

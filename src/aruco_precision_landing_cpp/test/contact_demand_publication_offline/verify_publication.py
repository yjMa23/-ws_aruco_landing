"""Independent full original-row, physical-span, fresh200cell and clock verification; no LP."""
from fractions import Fraction as F
import argparse
import hashlib
import json
from pathlib import Path
import sys
HERE = Path(__file__).resolve().parent.parent
saved_import_path = sys.path.copy()
try:
    sys.path.insert(0, str(HERE/'contact_completed_family_offline'))
    import verify_completed as completed
finally:
    sys.path[:] = saved_import_path
row = completed.physical.row
provider = completed.live
geometry = completed.physical.cohort.continuous.geometry
need = completed.need
same = completed.same
INPUT_SHA = '407112a9d2a429ed17179c45ce7a34754bb25b77540d235d90e5ab58657ff0ca'
OWNER_SHA = '7f68ab1563bc4e0839de3ee885fec7dee27f4583b2ebcb128c81b04adc127021'


def load(path):
    values = []; failure = None
    try:
        with path.open('rb') as f:
            for _, _, value in completed.previous.cpj.records(f):
                values.append(completed.previous.expand(value))
    except (ValueError, EOFError) as error:
        failure = str(error)
    return values, failure


def coefficients(spec, s, d):
    v = geometry.iv; x = v(s); w = v(spec['frequency']); sn = geometry.mp.iv.sin(w*x); cs = geometry.mp.iv.cos(w*x)
    if not spec['harmonic']:
        terms = ([v(1), x], [v(0), v(1)], [v(0), v(0)])[d]
    elif d == 0:
        terms = [v(1), x, sn, cs-v(1), x*cs, -x*sn, v(0)]
    elif d == 1:
        terms = [v(0), v(1), w*cs, -w*sn, cs-w*x*sn, -sn-w*x*cs, v(0)]
    else:
        terms = [v(0), v(0), -w*w*sn, -w*w*cs, -2*w*sn-w*w*x*cs, -2*w*cs+w*w*x*sn, v(0)]
    return [t*v(scale) for t, scale in zip(terms, spec['scale'])]


def reference(mean, d, h):
    if d == 0: return F(mean[0])+h*F(mean[1])+h*h*F(mean[2])/2
    if d == 1: return F(mean[1])+h*F(mean[2])
    return F(mean[2])


def direction(models, mean, origin, record, ordinal, group):
    endpoint, derivative, side = ordinal//6, ordinal % 6//2, ordinal % 2
    tau = F(.16) if endpoint else F(0); sign = side*2-1; zero = not models[0]['spec']['harmonic'] and derivative == 2
    need(record['ordinal'] == ordinal and record['group'] == (-1 if zero else group) and record['tau'] == float(tau) and record['derivative'] == derivative and record['sign'] == sign and record['analytic_zero'] is zero, 'FIXED_BUSINESS_ORDER')
    need(len(record['queries']) == len(models), 'ALL_CURRENT_LEAF_DIRECTIONS'); result = []
    for leaf, (m, q) in enumerate(zip(models, record['queries'])):
        need(q['leaf'] == leaf and q['id'] == m['id'] and q['revision'] == m['revision'], 'CURRENT_DIRECTION_IDENTITY')
        s = F(origin)+tau-F(m['spec']['reference']); spec = m['spec']; need(len(q['q']) == m['problem']['columns'], 'FULL_DIRECTION_SHAPE')
        rounding = sum((max(map(abs, geometry.bounds(sign*a-geometry.iv(b)))) for a, b in zip(coefficients(spec, s, derivative), q['q'])), F(0))
        x = abs(s); factor = (x*x, 2*x+3*x*x, 2+12*x+9*x*x)[derivative]
        remainder = F(spec['amplitude'])*F(spec['radius'])**2*factor/2 if spec['harmonic'] else F(0)
        need(F(q['pad']) >= rounding+remainder+F(2e-10) and F(q['pad'])-rounding-remainder-F(2e-10) < F(1e-7), 'ORIGINAL_DIRECTION_PADDING')
        constant = F(q['pad'])+sign*((F(spec['offset']) if derivative == 0 else F(0))-reference(mean, derivative, tau))
        lo, hi = map(F, q['constant_interval']); need(lo <= constant <= hi, 'EXACT_REFERENCE_CONSTANT')
        if zero: need(all(F(v) == 0 for v in q['q']), 'ANALYTIC_ZERO')
        result.append({**q, 'constant_exact': str(constant)})
    return result, zero


def failed_group_certificate(models,queries,record,pending,old_families,points,axis,group):
    events={r['leaf']:r for r in pending if r['record']=='upper'};families=list(old_families)
    for f in record['families_added']:
        need(f['id']==len(families) and f['axis']==axis and f['columns']==models[0]['problem']['columns'] and f['original_rows']==len(models[0]['problem']['b']),'FAILED_GROUP_CURRENT_FAMILY')
        if f['source_group']<0:need(f['source_group']==f['source_leaf']==-1 and f['rows'] in ([f['original_rows']-2],[f['original_rows']-1]),'FAILED_GROUP_ANALYTIC_FAMILY')
        else:need(f['source_group']==group and f['source_leaf'] in events and f['rows']==[k for k,w in enumerate(events[f['source_leaf']]['weights']) if w>0],'FAILED_GROUP_REAL_FAMILY')
        families.append(f)
    upper=[]
    for proof in record['proofs']:
        leaf=proof['leaf'];fid=proof['family']
        if fid>=0:need(fid<len(families),'FAILED_GROUP_EXISTING_FAMILY');completed.family(models[leaf],queries[leaf],families[fid],proof)
        elif fid==-2:need(leaf in events and list(zip(proof['rows'],proof['weights']))==[(i,w) for i,w in enumerate(events[leaf]['weights']) if w>0],'FAILED_GROUP_REAL_DIRECT_CERTIFICATE')
        else:need(fid==-1 and proof['rows']==proof['weights']==[],'FAILED_GROUP_REAL_BOX')
        upper.append(row.demand.certificate(models[leaf],queries[leaf],proof))
    lg,li=record['lower_group'],record['lower_leaf'];need((lg,li) in points,'FAILED_GROUP_STRICT_LOWER_PROVENANCE');q=queries[li]
    lower=F(record['lower']);exact=F(q['constant_exact'])+sum((F(a)*v for a,v in zip(q['q'],points[lg,li])),F(0));U=max(upper)
    need(lower<=exact and U==F(record['upper']) and lower<=U,'FAILED_GROUP_VALID_LP_BRACKET')
    need(record['tight'] is False and U-lower>F(1e-9)*max(F(1),abs(lower)),'RECORDED_NON_TIGHT_GROUP')
    return dict(group=group,ordinal=record['ordinal'],all_certificates_valid=True,strict_lower_valid=True,gap_exact=str(U-lower),tight=False)


def owner_audit(data, assignment, records):
    axis = assignment['axis']; pool = {m['id']: m for m in data['axes'][axis]['models']}; models = [pool[i] for i in assignment['model_ids']]
    need([m['key'][3] for m in models] == assignment['original_leaf_ids'], 'ORIGINAL_OWNER_LEAF_IDENTITY')
    mean = data['reference_axes'][axis]['curve']['mean_pva']; groups = []; endpoints = []; signs = []; physical = []; families = []; pending = []; current = None; ordinal = 0; group = 0; proposals = []; upper_count = lower_count = native_count = phase_count = 0
    complete = bool(records and records[-1]['record'] == 'owner_end'); failures = []; began = False; begin_ns = None; failed_groups = []; strict_points = {}
    for record_index,record in enumerate(records):
        kind = record['record']
        if kind == 'owner_begin':
            need(not began and record_index==0,'SINGLE_OWNER_BEGIN');began=True;begin_ns=record['begin_ns']
            need(type(begin_ns)is int and begin_ns>=0 and record['begin_ms']==begin_ns/1e6,'INTEGER_OWNER_BEGIN_CLOCK')
            need(record['axis'] == axis and record['owner'] == assignment['owner'] and record['ids'] == assignment['model_ids'], 'OWNER_BEGIN_IDENTITY'); continue
        if kind == 'directions':
            need(current is None and ordinal < 12 and not failed_groups, 'SINGLE_PENDING_DIRECTION'); queries, zero = direction(models, mean, data['origin'], record, ordinal, group); current = (queries, zero, record); pending = []
            continue
        if kind in ('upper', 'lower'):
            need(current is not None and not current[1], 'REAL_TRANSACTION_DIRECTION'); queries = current[0]; leaf = record['leaf']; need(type(leaf) is int and 0 <= leaf < len(models) and record['group'] == group and record['revision'] == models[leaf]['revision'] and same(record['q'], queries[leaf]['q']), 'REAL_CURRENT_TRANSACTION_IDENTITY')
            if kind == 'upper':
                upper_count += 1; native_count += record['raw']['backend_attempted']
                if record['admitted']: provider.upper(models[leaf], queries[leaf], record)
            else:
                lower_count += 1; phase_count += record['phase_called']; native_count += record['phase_called']
                if record['admitted']: strict_points[(group,leaf)]=row.demand.lower(models[leaf], queries[leaf], record)
            pending.append(record); continue
        if kind == 'group':
            need(current is not None and record['ordinal'] == ordinal, 'GROUP_BUSINESS_IDENTITY'); queries, zero, declaration = current
            need(record['id'] == (-1 if zero else group) and record['analytic_zero'] is zero and record['axis'] == axis and record['tau'] == declaration['tau'] and record['derivative'] == declaration['derivative'] and record['sign'] == declaration['sign'], 'GROUP_SAME_DIRECTION')
            need(len(record['proofs']) == len(models) and sorted(p['leaf'] for p in record['proofs']) == list(range(len(models))), 'ALL_LEAF_CERTIFICATES')
            if zero:
                need(group > 0 and not pending and record['lower'] is None and record['lower_leaf'] == record['lower_group'] == -1 and record['tight'] is False and record['visits'] == record['lower_requests'] == record['families_added'] == [], 'ZERO_NO_FAKE_LOWER_OR_HEALTH')
                for p in record['proofs']:
                    need(p['family'] == -1 and p['rows'] == p['weights'] == [], 'ANALYTIC_ZERO_UNIT_BOX'); row.demand.certificate(models[p['leaf']], queries[p['leaf']], p)
                need(F(record['upper']) == max(F(p['upper']) for p in record['proofs']), 'ZERO_UNION_UPPER')
            elif record['tight'] is False:
                failed_groups.append(failed_group_certificate(models,queries,record,pending,families,strict_points,axis,group))
            else:
                endpoints.append(queries); signs.append(declaration['sign']); physical.extend([{**declaration, 'derivative': 0}]+pending+[{**record, 'derivative': 0}]); groups.append(record); families.extend(record['families_added']); group += 1
            current = None; pending = []; ordinal += 1; continue
        if kind == 'coefficient_proposal':
            need(ordinal == 12 and current is None, 'COEFFICIENT_AFTER_ENDPOINTS'); leaf = record['leaf']; need(type(leaf) is int and 0 <= leaf < len(models) and models[leaf]['spec']['harmonic'], 'HARMONIC_COEFFICIENT_LEAF'); m = models[leaf]
            coordinate, sign = record['coordinate'], record['sign']; need(coordinate in (2, 3) and sign in (-1, 1), 'ORIGINAL_FOUR_COEFFICIENT_DIRECTIONS'); q = [0.]*m['problem']['columns']; q[coordinate] = float(sign)
            need(same(q, record['q']) and record['id'] == m['id'] and record['revision'] == m['revision'] and record['constant_interval'] == [0., 0.] and record['tight'] is False and record['lower'] is None and record['native_calls'] == 0 and len(record['proofs']) == 1, 'EXPLICIT_NO_DISCOVERY_COEFFICIENT')
            p = record['proofs'][0]; need(p['leaf'] == leaf, 'COEFFICIENT_PROOF_LEAF'); query = dict(q=q, constant_exact='0')
            if p['family'] >= 0:
                need(p['family'] < len(families), 'EXISTING_CURRENT_FAMILY'); completed.family(m, query, families[p['family']], p)
            else:
                need(p['family'] == -1 and p['rows'] == p['weights'] == p['signed_weights'] == [], 'REAL_COEFFICIENT_BOX_FALLBACK')
            need(row.demand.certificate(m, query, p) == F(record['upper']), 'COEFFICIENT_FULL_RHS_CERTIFICATE'); proposals.append((leaf, coordinate, sign)); continue
        if kind == 'owner_failure': failures.append(record); continue
        need(kind == 'owner_end' and record_index==len(records)-1, 'KNOWN_FINAL_OWNER_RECORD')
    proof = row.endpoint_audit(dict(models=models, axis=axis), endpoints, physical, signs=signs, upper_check=provider.upper, family_check=completed.family) if groups else None
    if not complete:
        ended=bool(records and records[-1]['record']=='owner_failure')
        if ended:need(records[-1]['native_calls']==native_count and records[-1]['phases']==phase_count,'ALL_RECORDED_FAILED_NATIVE_CALLS')
        return dict(complete=False,verified_groups=len(groups),recorded_native_lower_bound=native_count,executed_native_calls=native_count if ended else None,failed_groups=failed_groups,failures=failures,pending_group=current is not None,leaves=[])
    need(began and current is None and not pending and ordinal == 12 and not failures and not failed_groups, 'COMPLETE_OWNER_BUSINESS')
    need(proposals == [(leaf, coordinate, sign) for leaf,m in enumerate(models) if m['spec']['harmonic'] for coordinate in (2,3) for sign in (-1,1)], 'ALL_FOUR_COEFFICIENT_QUERIES_IN_ORIGINAL_ORDER')
    end = records[-1]; need(end['groups'] == group and end['business_directions'] == 12 and end['coefficients'] == len(proposals) and end['upper_calls'] == upper_count and end['lower_calls'] == lower_count and end['native_calls'] == native_count and end['phases'] == phase_count and end['source_gate_pass'] is False and end['adoptable'] is False, 'FULL_OWNER_COUNTERS')
    business = [r for r in records if r['record'] == 'group']; need(len(end['leaves']) == len(models), 'ALL_PHYSICAL_LEAVES'); leaves = []
    for leaf,(m,bound) in enumerate(zip(models,end['leaves'])):
        upper = [[[next(p['upper'] for p in business[endpoint*6+d*2+side]['proofs'] if p['leaf']==leaf) for side in range(2)] for d in range(3)] for endpoint in range(2)]
        need(bound['id'] == m['id'] and bound['axis'] == axis and bound['revision'] == m['revision'] and same(upper,bound['upper']), 'SAME_TRANSACTION_CURRENT_AND_FUTURE_PROOFS')
        spec=m['spec']; w=max(map(abs,map(F,m['interval']))) if spec['harmonic'] else F(0); required=[abs(F(mean[2]))+F(spec['amplitude'])*w*w,F(spec['amplitude'])*w**3,F(spec['amplitude'])*w**4]
        need(all(F(value)>=exact and F(value)-exact<F(1e-8) for value,exact in zip(bound['curvature'],required)) and bound['jerk'] == bound['curvature'][1], 'FULL_SPAN_PHYSICAL_DERIVATIVES')
        leaves.append(bound)
    return dict(complete=True,begin_ns=begin_ns,groups=group,endpoint_obligations=sum(len(g['proofs']) for g in groups),analytic_zero_obligations=sum(len(g['proofs']) for g in business if g['analytic_zero']),coefficients=len(proposals),native_calls=native_count,phases=phase_count,proof_counts=proof['counts'],leaves=leaves)


def add(a,b): return (a[0]+b[0],a[1]+b[1])
def multiply(a,b):
    v=[a[0]*b[0],a[0]*b[1],a[1]*b[0],a[1]*b[1]]; return min(v),max(v)
def scale(a,b): return multiply(a,(b,b))


def fresh_intervals(leaves,k):
    h=(F(k)/200,F(k+1)/200); h=(F(float(h[0])),F(float(h[1]))); h2=(h[0]*h[0],h[1]*h[1]); out=[[None]*3 for _ in range(6)]
    for leaf in leaves:
        initial=[(-F(pair[0]),F(pair[1])) for pair in leaf['upper'][0]]; axis=leaf['axis']; J=F(leaf['jerk'])
        for d in range(3):
            value=initial[d]
            if d==0: value=add(add(value,multiply(h,initial[1])),scale(multiply(h2,initial[2]),F(1,2)))
            elif d==1: value=add(value,multiply(h,initial[2]))
            rem=J*h[1]**(3-d)/(6 if d==0 else (2 if d==1 else 1)); value=add(value,(-rem,rem))
            if k<32:
                c=F(leaf['curvature'][d])*F(.16)**2/2; span=[row.chord_maximum(leaf['upper'][0][d][side],leaf['upper'][1][d][side],c) for side in range(2)]
                value=(max(value[0],-span[0]),min(value[1],span[1])); need(value[0]<=value[1],'NONEMPTY_VALID_OUTER_INTERSECTION')
            old=out[axis][d]; out[axis][d]=value if old is None else(min(old[0],value[0]),max(old[1],value[1]))
    need(all(all(v is not None for v in axis) for axis in out),'ALL_SIX_CURRENT_AXES');return out


def run(cells):
    longest=F(0);start=None;runs=[]
    for cell in cells:
        if cell['ideal_cell_sufficient']:
            if start is None:start=F(cell['start'])
            end=F(cell['end']);longest=max(longest,end-start)
        elif start is not None:
            runs.append([str(start),str(F(cell['start']))]);start=None
    if start is not None:runs.append([str(start),str(F(cells[-1]['end']))])
    return longest,runs


def check_snapshot(data,leaves,snapshot):
    need(len(snapshot['cells'])==200 and snapshot['H_s']==0 and snapshot['not_reachable_window'] is True,'FULL200_NO_SOURCE_QUALIFICATION')
    means=[a['curve']['mean_pva'] for a in data['reference_axes']]; curves=[a['curve'] for a in data['reference_axes']]
    rates=[max(abs(F(means[axis][1])),abs(F(means[axis][1])+F(means[axis][2]))) for axis in (4,5)]
    need(all(F(got)>=expected and F(got)-expected<F(1e-8) for got,expected in zip(snapshot['rate'],rates)),'ORIGINAL_NOMINAL_RATE_BOUNDS')
    good=0
    for k,cell in enumerate(snapshot['cells']):
        need(cell['start']==k/200 and cell['end']==(k+1)/200,'ORIGINAL200_GRID');expected=fresh_intervals(leaves,k);error=[]
        for axis in range(6):
            row_errors=[]
            for d in range(3):
                lo,hi=map(F,cell['axis_error'][axis][d]); a,b=expected[axis][d];need(lo<=a<=b<=hi and a-lo<F(1e-7) and hi-b<F(1e-7),'FRESH_TAYLOR_AND_PHYSICAL_INTERSECTION');row_errors.append((lo,hi))
            error.append(row_errors)
        required=geometry.gap(curves,data['origin'],(F(cell['start']),F(cell['end'])),error);budget=F(cell['ideal_gap_budget_m']);need(required<=budget and budget-required<F(1e-7),'SAME_ORIGINAL_FOOTPOINT_GEOMETRY')
        radii=[[max(map(abs,v))+F(2e-10) for v in axis] for axis in error]
        for d in (0,1):need(F(cell['balls'][d])**2>=sum((radii[j][d]**2 for j in range(3)),F(0)),'ORIGINAL_TRANSLATION_BALLS')
        need(F(cell['balls'][2])>=sum((radii[j][0] for j in range(3,6)),F(0)),'ORIGINAL_ANGLE_BALL')
        need(F(cell['balls'][3])>=sum((radii[j][1] for j in range(3,6)),F(0))+(F(snapshot['rate'][0])+F(snapshot['rate'][1]))*radii[3][0]+F(snapshot['rate'][1])*radii[4][0]+F(2e-10),'ORIGINAL_ANGULAR_RATE_BALL')
        task=F(data['origin'])+F(cell['end'])<=F(1030);accepted=task and budget<F(.005);need(cell['inside_original_task'] is task and cell['ideal_cell_sufficient'] is accepted,'ORIGINAL_TASK_AND_5MM_GATE');good+=accepted
    longest,runs=run(snapshot['cells']);need(snapshot['ideal_inside_cells']==good and F(snapshot['longest_ideal_run_s'])<=longest and longest-F(snapshot['longest_ideal_run_s'])<F(1e-12),'CONTINUOUS_FULL_RUN')
    return longest,runs


def cost_gates(timing,runner,launcher,summary,clocks,assignments,owners,native):
    need(timing['record']=='timing' and len(clocks)==12,'ALL_COMPLETE_CLOCKS')
    values=[timing[k] for k in ('dom_ns','core_ns','internal_ns')]+[runner['subprocess_through_fsync_ns'],launcher['launcher_total_ns'],summary['joined_ns']]
    need(all(type(v)is int and v>=0 for v in values),'INTEGER_NONNEGATIVE_CLOCKS')
    dom,core,internal,parent,whole,joined=values
    need(dom+core==internal and joined<=core<=internal<=parent<=whole,'COMPLETE_INCLUSIVE_CLOCKS')
    need(timing['dom_ms']==dom/1e6 and timing['core_inclusive_ms']==core/1e6 and timing['internal_inclusive_ms']==internal/1e6 and summary['joined_ms']==joined/1e6 and runner['subprocess_through_fsync_ms']==parent/1e6 and launcher['launcher_total_ms']==whole/1e6,'EXACT_NS_TO_MS_DIAGNOSTICS')
    need(runner['exit']==0 and runner['failure'] is None and runner['subprocess_executed'] is True and launcher['exit']==0,'ACTUAL_PROCESS_COMPLETION')
    durations=[]
    for index,(clock,a,o) in enumerate(zip(clocks,assignments,owners)):
        begin,end=clock['begin_ns'],clock['finish_ns']
        need(clock['id']==index and clock['axis']==a['axis'] and clock['owner']==a['owner'] and clock['complete'] is True and type(begin)is int and type(end)is int and 0<=begin<=end<=joined and begin==o['begin_ns'],'OWNER_CAUSAL_NS_CLOCK')
        need(clock['begin_ms']==begin/1e6 and clock['finish_ms']==end/1e6,'OWNER_MS_DIAGNOSTIC');durations.append(end-begin)
    need(len(durations)==12 and type(native)is int and native>=0,'ALL_BUSINESS_CLOCKS_AND_NATIVE')
    return dict(core=core<=25000000,parent=whole<=450000000,owner=max(durations)<=10290698,native=native<=60),[n/1e6 for n in durations]


def audit(input_path,map_path,actual):
    need(hashlib.sha256(input_path.read_bytes()).hexdigest()==INPUT_SHA and hashlib.sha256(map_path.read_bytes()).hexdigest()==OWNER_SHA,'FROZEN_INPUT_AND_ORIGINAL_OWNER_MAP')
    data=json.loads(input_path.read_bytes());mapping=json.loads(map_path.read_bytes());owners=[];truncated=[]
    for index,assignment in enumerate(mapping['owners']):
        path=actual/'owners'/f'owner{index}.cpj'
        if not path.is_file():owners.append(dict(complete=False,missing=True,leaves=[]));continue
        records,failure=load(path);owners.append(owner_audit(data,assignment,records));
        if failure:truncated.append(dict(owner=index,reason=failure));owners[-1]['complete']=False
    records,failure=load(actual/'raw.cpj');summary=next((r for r in records if r['record']=='summary'),None);runner=json.loads((actual/'runner.json').read_bytes());launcher=json.loads((actual/'launcher.json').read_bytes())
    complete=all(o['complete'] for o in owners) and summary is not None and failure is None and not truncated
    base=dict(complete=complete,owners=owners,truncation=truncated,main_truncation=failure,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False,observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None)
    if not complete:
        timing_path=actual/'native.stderr';timing=None
        if timing_path.is_file():
            for line in timing_path.read_text().splitlines():
                try:value=json.loads(line)
                except json.JSONDecodeError:continue
                if value.get('record')=='timing':timing=value
        counts=[o.get('native_calls',o.get('executed_native_calls')) for o in owners]
        return {**base,'pass_math':False,'development_pass':False,'full_native_calls':None,'executed_native_calls':sum(counts) if all(v is not None for v in counts) else None,'recorded_native_lower_bound':sum(o.get('native_calls',o.get('recorded_native_lower_bound',0)) for o in owners),'core_ms':timing['core_inclusive_ms'] if timing else None,'core_is_failed_prefix_only':True,'parent_ms':launcher['launcher_total_ms'],'new_full_run_s':None,'reason':'incomplete/non-tight transaction; all available original proofs and measured failed-prefix costs retained','runner':runner,'launcher':launcher}
    need(records[0]['record']=='setup' and summary['all_owners_complete'] is True and summary['groups']==132 and summary['business_directions']==144 and summary['coefficients']==1088,'COMPLETE_FIXED_ORIGINAL_BUSINESS')
    need(all(summary[k] is False for k in ('source_gate_pass','adoptable','full_offline_goal_pass')) and all(summary[k] is None for k in ('observation_to_publication_ms','handover_ms','command_adoption_ms')),'NO_UNEXECUTED_CLOCK_OR_QUALIFICATION')
    native=sum(o['native_calls'] for o in owners);phases=sum(o['phases'] for o in owners);need(summary['native_calls']==native and summary['phases']==phases,'ALL_NATIVE_AND_PHASE_CALLS')
    comparison=next(r for r in records if r['record']=='comparison');need(comparison['gates_deferred_to_independent_reader'] is True,'INDEPENDENT_GATES');leaves=[leaf for o in owners for leaf in o['leaves']];need(len(leaves)==275 and len({l['id'] for l in leaves})==275,'ALL_ORIGINAL_PHYSICAL_LEAVES')
    longest,runs=check_snapshot(data,leaves,comparison['new_snapshot']);baseline=comparison['baseline'];counts={'continuous_derivative_intervals':0,'continuous_snapshots':0};completed.physical.cohort.continuous.check_continuous(dict(axes=data['reference_axes'],continuous=baseline,origin=data['origin']),counts);old,old_runs=run(baseline['cells']);window=longest>=F('0.16') and longest-old>=F('0.05')
    clocks=[r for r in records if r['record']=='owner_clock'];timing=json.loads((actual/'native.stderr').read_bytes())
    gates,durations=cost_gates(timing,runner,launcher,summary,clocks,mapping['owners'],owners,native)
    gates['window']=window
    return {**base,'pass_math':True,'development_pass':all(gates.values()),'gates':gates,'new_full_run_s':float(longest),'new_full_run_exact':str(longest),'old_full_run_s':float(old),'old_full_run_exact':str(old),'new_runs_exact':runs,'old_runs_exact':old_runs,'hypothetical_after_50ms_s':float(max(F(0),longest-F('.05'))),'hypothetical_is_not_adoption':True,'full_native_calls':native,'phases':phases,'core_ms':timing['core_inclusive_ms'],'parent_ms':launcher['launcher_total_ms'],'owner_ms':durations,'endpoint_obligations':sum(o['endpoint_obligations'] for o in owners),'analytic_zero_obligations':sum(o['analytic_zero_obligations'] for o in owners),'coefficient_obligations':1088}


if __name__=='__main__':
    p=argparse.ArgumentParser()
    for key in ('input','mapping','actual','output'):p.add_argument('--'+key,type=Path,required=True)
    a=p.parse_args();report=audit(a.input,a.mapping,a.actual)
    with a.output.open('x') as f:json.dump(report,f,indent=2,allow_nan=False);f.write('\n')
    print(json.dumps({k:report[k] for k in ('complete','development_pass','source_gate_pass')}))

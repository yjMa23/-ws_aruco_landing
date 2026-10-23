"""Independent causal rows, all consumed cap/prune proofs and20 forecast snapshots."""
import argparse,bisect,hashlib,json,lzma,math,os,sys
from fractions import Fraction as F
from pathlib import Path
import mpmath as mp
HERE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(HERE/'contact_native_forest_offline'))
import verify_forest as old
import verify_forest_recurrence as recurrence
sys.path.insert(0,str(HERE/'contact_joint_continuous_offline'))
import verify_continuous as geometry
import independent_reference as reference_math
import independent_current_state as current_math
mp.iv.dps=80;mp.mp.dps=80

def sha(p):
    h=hashlib.sha256()
    with p.open('rb')as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def save(p,x):
    with p.open('x')as f:json.dump(x,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def strip(x):
    if isinstance(x,dict):return {k:strip(v)for k,v in x.items()if not k.endswith('_s')and k not in ['episode','frame_id','tick','observed_clock','axis_generation']}
    if isinstance(x,list):return list(map(strip,x))
    return x

def histories(frames):
    out={};generations={};current=-1;gen=[0]*6
    for f in frames:
        ep=f['episode']
        if ep!=current:current=ep;gen=[0]*6
        if f['recapture']:gen[3]+=1
        generations[f['id']]=tuple(gen)
        if f['available']:
            for j in range(6):
                h=out.setdefault((ep,j,gen[j]),{'times':[],'values':[],'errors':[]})
                h['times'].append(f['time']);h['values'].append(f['values'][j]);h['errors'].append(f['errors'][j])
    return out,generations

def padding(spec,t,d,q,cap,cache):
    value=recurrence.padding(spec,t,d,q,cap,cache)
    # RHS版本复验同一A；保留不随cap变化的系数误差，只丢弃当次大向量。
    cache.pop((F(t),d),None)
    return value

def product_requirements(spec,ranges):
    assert spec['harmonic']and len(spec['scale'])==7 and len(ranges)==2
    numeric=lambda v:type(v)in [int,float]and math.isfinite(v)
    assert numeric(spec['radius'])and spec['radius']>=0 and all(numeric(v)and v>0 for v in spec['scale'])
    required=[]
    for j,pair in enumerate(ranges):
        assert len(pair)==2 and all(numeric(v)for v in pair)and -1<=pair[0]<=pair[1]<=1
        required.append(min(F(1),F(spec['radius'])*F(spec['scale'][2+j])*max(map(abs,map(F,pair)))/F(spec['scale'][4+j])))
    return required

def check_product_bounds(values,required,previous=None):
    assert len(values)==2
    for j,v in enumerate(values):
        assert type(v)in [int,float]and math.isfinite(v)and 0<=v<=1
        target=required[j]if previous is None else min(F(previous[j]),required[j])
        assert F(v)>=target and F(v)-target<F(1e-8)
        if previous is not None:assert F(v)<=F(previous[j])

def initialize_products(e,c,counts):
    assert c.get('product_expected',False)and c.get('product_start')is None and c['rhs_revision']==0 and not c['pool']
    assert type(e['initial_samples'])is int and e['initial_samples']==c['init']and e['ranges']==c['initial_ranges']
    assert type(e['old_initial_rows'])is int and e['old_initial_rows']==c['m0']and type(e['initial_rows'])is int and e['initial_rows']==c['m0']+4
    check_product_bounds(e['product_bounds'],product_requirements(c['spec'],e['ranges']))
    extra=[]
    for j in range(2):
        for sign in [1,-1]:
            q=[0.]*7;q[4+j]=float(sign);extra.extend(q)
    assert e['extra_a']==c['extra_a']+extra and e['extra_b']==c['extra_b']+[v for v in e['product_bounds']for _ in range(2)]
    c['product_start']=c['m0'];c['m0']+=4;c['extra_a']=e['extra_a'];c['extra_b']=e['extra_b'];c['product_bounds']=e['product_bounds'];counts['product_initializations']+=1

def check_pool(event,c,h,counts):
    versioned=c.get('versioned_rhs',False)
    if versioned:assert type(event['rhs_revision'])is int and event['rhs_revision']==c['rhs_revision']and not c['pending_rhs']
    if c.get('product_expected',False):assert c.get('product_start')is not None and event['product_bounds']==c['product_bounds']
    s=c['spec'];n=len(s['scale']);init=c['init'];extra=c['extra_b'];prior=old.prior_rows(s);m0=len(prior)+2*init+len(extra);N=event['samples'];assert event['initial_rows']==m0 and len(event['row_caps'])==N
    assert event['row_caps'][:len(c['row_caps'])]==c['row_caps']
    c['row_caps'].extend([c['cap']]*(N-len(c['row_caps'])));assert event['row_caps']==c['row_caps'];assert event['extra_a']==c['extra_a']and event['extra_b']==extra
    expected=dict(s,amplitude=c['cap']);assert event['spec']==expected
    for row in event['row_pool']:
        i=row['id'];assert type(i)is int and 0<=i<len(prior)+2*N+len(extra)+2*n;b=F(row['b'])
        if 'a'in row:assert i not in c['pool'];a=list(map(F,row['a']))
        else:
            assert versioned and set(row)=={'id','b'}and i in c['pool']and c['pool_revision'][i]<c['rhs_revision'];a=list(map(F,c['pool'][i][0]));assert b<=F(c['pool'][i][1]);counts['rhs_refresh_rows']+=1
        assert len(a)==n
        if m0<=i<m0+2*n:
            q=[F(0)]*n;q[(i-m0)//2]=F(1 if(i-m0)%2==0 else -1);assert a==q and b==1
        else:
            index=i if i<m0 else i-2*n
            if index<len(prior):
                q,rhs=prior[index];assert a==q
                if rhs is None:assert b*b>=2 and float(b)-math.sqrt(2)<1e-12
                else:assert b==rhs
            elif len(prior)+2*init<=index<m0:
                k=index-len(prior)-2*init;expected=c['product_bounds'][(index-c['product_start'])//2]if c.get('product_start')is not None and index>=c['product_start']else extra[k]
                assert a==list(map(F,c['extra_a'][k*n:k*n+n]))and b==F(expected)
            else:
                k=(index-len(prior))//2 if index<m0 else init+(index-m0)//2;sign=1 if(index-len(prior))%2==0 else -1
                # 新观测原索引在12个初始局部面后，面数为偶数，正负行奇偶不变。
                q=[sign*v for v in a];required=sign*(F(h['values'][k])-F(s['offset']))+F(h['errors'][k])+padding(s,h['times'][k],0,q,c['row_caps'][k],c['cache']);assert b>=required and b-required<F(1e-8),(event['episode'],event['axis'],event['leaf'],i,'physical row')
        c['pool'][i]=(tuple(a),row['b']);counts['physical_rows']+=1
        if versioned:c['pool_revision'][i]=c['rhs_revision']

def current_rows(c,rows):
    if c.get('versioned_rhs',False):assert all(c['pool_revision'].get(i)==c['rhs_revision']for i in rows)

def apply_rhs_event(e,c,counts):
    assert c.get('versioned_rhs',False)and c['pending_rhs']and c['spec']['harmonic']
    assert type(e['rhs_revision'])is int and type(e['previous_revision'])is int and e['previous_revision']==c['rhs_revision']and e['rhs_revision']==c['rhs_revision']+1
    extra=4 if c.get('product_start')is not None else 0
    assert e['new_cap']==c['cap']and type(e['samples'])is int and e['samples']==len(c['row_caps'])and type(e['changed_rows'])is int and 0<=e['changed_rows']<=2*e['samples']+extra
    assert all(F(v)>=F(e['new_cap'])for v in c['row_caps'])
    if extra:
        assert e['product_bounds']==c['pending_product_bounds'];c['product_bounds']=e['product_bounds'];c['pending_product_bounds']=None
    c['row_caps']=[e['new_cap']]*e['samples'];c['rhs_revision']=e['rhs_revision'];c['pending_rhs']=False;counts['rhs_updates']+=1;counts['rhs_updated_rows']+=e['changed_rows']

def coefficient_event(e,c,counts):
    assert len(e['supports'])==4 and e['old_cap']==c['cap'];ranges=[]
    for j in range(2):
        for k,sign in enumerate([-1,1]):
            q=[0.]*len(c['spec']['scale']);q[j+2]=float(sign);assert e['supports'][2*j+k]['q']==q
        ranges.append([max(-1.,-e['supports'][2*j]['bound']),min(1.,e['supports'][2*j+1]['bound'])])
    assert e['ranges']==ranges;cap=F(e['new_cap']);previous=F(c['cap']);assert 0<=cap<=previous
    if e['record']=='cap_event':
        assert cap<previous;maximum=[max(map(abs,map(F,x)))for x in ranges]
        assert cap*cap>=sum((F(c['spec']['scale'][2+j])**2*v*v for j,v in enumerate(maximum)),F(0));counts['cap_updates']+=1
    else:assert e['record']=='product_support_event'and cap==previous and c.get('product_start')is not None
    if c.get('product_start')is not None:
        check_product_bounds(e['new_product_bounds'],product_requirements(c['spec'],ranges),c['product_bounds']);c['pending_product_bounds']=e['new_product_bounds'];counts['product_support_updates']+=1
        if e['record']=='product_support_event':assert e['new_product_bounds']!=c['product_bounds'];counts['product_only_updates']+=1
    c['cap']=e['new_cap'];c['pending_rhs']=c.get('versioned_rhs',False)

def certificate(q,rows,weights,pool,bound,phase=False):
    n=len(q);cols=[F(0)]*n;rhs=F(0);total=F(0);assert len(rows)==len(weights)and len(set(rows))==len(rows)
    for i,v in zip(rows,weights):
        w=F(v);assert w>=0;a,b=pool[i];rhs+=w*F(b);total+=w
        for j in range(n):cols[j]+=w*F(a[j])
    if phase:assert total>0;assert F(bound)<=(-rhs-sum(map(abs,cols),F(0)))/total
    else:assert F(bound)>=rhs+sum((abs(F(v)-x)for v,x in zip(q,cols)),F(0))

def support(r,c,counts):
    q=r['q'];current_rows(c,r['rows']);certificate(q,r['rows'],r['weights'],c['pool'],r['sparse_bound']);expected=r['sparse_bound'];n=len(q);m0=c['m0']
    if r['backend_attempted']:
        b=r['backend']
        if b['valid']:
            assert b['status']==0 and b['bound']is not None
            if r['used_backend']:
                ids=[];weights=[]
                for i,v in enumerate(b['dual']):
                    if v>0:ids.append(i if i<m0 else i+2*n);weights.append(v)
                current_rows(c,ids);certificate(q,ids,weights,c['pool'],b['bound']);counts['consumed_dense_backend_certificates']+=1
            expected=min(expected,b['bound'])
        else:assert b['bound']is None and not r['used_backend'];counts['raw_invalid_backend_records']+=1
    else:assert r['backend']is None and not r['used_backend']
    assert r['bound']==expected;counts['support_certificates']+=1

def physical_cap(leaves,derivative):
    bound=F(0)
    for leaf in leaves:
        amplitude=F(leaf['cap'])
        if leaf['interval']is None:assert amplitude==0  # 原仿射轴没有频率区间。
        else:bound=max(bound,amplitude*max(map(abs,map(F,leaf['interval'])))**derivative)
    return bound

def check_continuous(frame,counts):
    axes=frame['axes'];out=frame['continuous'];origin=frame['origin'];current=out.get('kind')==current_math.KIND
    if not current:
        anchors=[[[tuple(map(F,pair))for pair in d]for d in a]for a in out['anchor']];caps=[{k:F(v)for k,v in zip([4,5,6],a)}for a in out['derivative_cap456']]
    for j,a in enumerate(axes):
        c=a['curve'];new_reference=c.get('kind')==reference_math.KIND
        assert (c.get('kind')==current_math.KIND)==current
        if current:
            assert F(a['physical_jerk_cap'])>=physical_cap(a['retained'],3)
            for d in range(3):
                for k,tau in enumerate([.05,.25,1.]):
                    expected=current_math.add(current_math.reference(c,origin,d,(tau,tau)),current_math.error(a,origin,d,(tau,tau)))
                    stored=F(a['lower'][d][k]),F(a['upper'][d][k]);assert stored[0]<=expected[0]<=expected[1]<=stored[1]
                    assert max(expected[0]-stored[0],stored[1]-expected[1])<F(1e-8)
            if j in [4,5]:assert F(out['rate'][j-4])>=max(map(abs,current_math.reference(c,origin,1,(0,1))))
            continue
        if new_reference:
            assert F(c['reference'])==F(origin)
            assert c['centers']==[[float(lo)/2.+float(hi)/2. for lo,hi in zip(low,high)]for low,high in zip(a['lower'],a['upper'])]
            reference_math.centers(c)
        else:amp2=sum((F(x)**2 for x in c['coefficients'][2:]),F(0))if c['harmonic']else F(0);w=abs(F(c['frequency']))
        for d in range(3):
            for k,tau in enumerate([.05,.25,1.]):
                lo,hi=geometry.bounds(geometry.nominal(c,origin,geometry.iv(tau))[d]);assert anchors[j][d][k][0]<=F(a['lower'][d][k])-hi-F(2e-10);assert anchors[j][d][k][1]>=F(a['upper'][d][k])-lo+F(2e-10)
        for d,k in enumerate([4,5,6]):
            physical=physical_cap(a['retained'],k)
            assert F(a['physical_derivative_cap456'][d])>=physical
            if new_reference:
                required=max(map(abs,reference_math.interval(c,k,0,1)))
                assert caps[j][k]>=F(a['physical_derivative_cap456'][d])+required
            else:
                remainder=caps[j][k]-physical;assert remainder>=0 and remainder*remainder>=amp2*w**(2*k)
        if j in [4,5]:
            if new_reference:assert F(out['rate'][j-4])>=max(map(abs,reference_math.interval(c,1,0,1)))
            else:
                remaining=F(out['rate'][j-4])-abs(F(c['coefficients'][1]));assert remaining>=0 and remaining*remaining>=amp2*w*w
    assert len(out['cells'])==200;inside=0;best=None;run_start=None;longest=F(0)
    for index,cell in enumerate(out['cells']):
        period=(F(float(index/200)),F(float((index+1)/200)));assert F(cell['start'])==period[0]and F(cell['end'])==period[1];error=[]
        for j in range(6):
            axis=[]
            for d in range(3):
                expected=current_math.error(axes[j],origin,d,period)if current else geometry.hermite.independent_cell(anchors[j],d,period,caps[j]);stored=tuple(map(F,cell['axis_error'][j][d]));assert stored[0]<=expected[0]<=expected[1]<=stored[1];assert max(expected[0]-stored[0],stored[1]-expected[1])<F(1e-8);axis.append(stored);counts['continuous_derivative_intervals']+=1
            error.append(axis)
        required=geometry.gap([a['curve']for a in axes],origin,period,error);assert F(cell['ideal_gap_budget_m'])>=required and F(cell['ideal_gap_budget_m'])-required<F(1e-7)
        radii=[[max(map(abs,pair))+F(2e-10)for pair in a]for a in error]
        for d in [0,1]:assert F(cell['balls'][d])**2>=sum((radii[j][d]**2 for j in range(3)),F(0))
        assert F(cell['balls'][2])>=sum((radii[j][0]for j in range(3,6)),F(0))
        assert F(cell['balls'][3])>=sum((radii[j][1]for j in range(3,6)),F(0))+(F(out['rate'][0])+F(out['rate'][1]))*radii[3][0]+F(out['rate'][1])*radii[4][0]+F(2e-10)
        in_task=F(origin)+period[1]<=1030;good=in_task and cell['ideal_gap_budget_m']<.005;assert cell['inside_original_task']==in_task and cell['ideal_cell_sufficient']==good
        if in_task:best=cell['ideal_gap_budget_m']if best is None else min(best,cell['ideal_gap_budget_m'])
        if good:
            inside+=1
            if run_start is None:run_start=period[0]
            longest=max(longest,period[1]-run_start)
        else:run_start=None
    assert out['ideal_inside_cells']==inside and out['minimum_inside_ideal_gap_m']==best and F(out['longest_ideal_run_s'])<=longest;counts['continuous_snapshots']+=1

def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);p.add_argument('--output',required=True,type=Path);args=p.parse_args();r=args.run.resolve();root=r.parents[1]
    for name,h in load(r/'output_freeze.json')['sha256'].items():assert sha(r/name)==h,name
    for name,h in load(r/'independent_protocol_before_execution.json')['sha256'].items():assert sha(root/name)==h,name
    frames=load(r/'inputs/frames.json');hist,gen=histories(frames);prefix=load(r/'inputs/prefixes.json');names=prefix['episode_names'];parent=root/'build/contact_native_forest_equilibrated_20261019';assert load(parent/'independent_report.json')['pass_math'];contexts={};aggregates={};counts={k:0 for k in ['physical_rows','support_certificates','consumed_dense_backend_certificates','raw_invalid_backend_records','cap_updates','strict_phase_prunes','continuous_derivative_intervals','continuous_snapshots','reused_identical_bootstrap_records','yaw_bootstrap_supports','frames','rhs_updates','rhs_updated_rows','rhs_refresh_rows','product_initializations','product_support_updates','product_only_updates']};ref=None;current=-1;rhs_enabled=False;products_enabled=False
    with(r/'independent_progress.jsonl').open('x')as progress,lzma.open(r/'native_raw.jsonl.xz','rt')as data:
        for line in data:
            e=json.loads(line);kind=e['record']
            if kind=='setup':
                rhs_enabled=e.get('observation_rhs_contraction',False);products_enabled=e.get('posterior_product_bounds',False);current_enabled=e.get('current_state_taylor',False)
                assert type(rhs_enabled)is bool and type(products_enabled)is bool and type(current_enabled)is bool and (not products_enabled or rhs_enabled)and(not current_enabled or products_enabled);continue
            if kind in ['summary','frame_timing','persistent_axis_initialized']:continue
            ep=e['episode']
            if ep!=current:
                assert all(not c.get('pending_rhs',False)and(not c.get('product_expected',False)or c.get('product_start')is not None)for c in contexts.values())
                if ref is not None:assert json.loads(ref.readline())['record']=='case';assert not ref.readline();ref.close()
                current=ep;contexts={};aggregates={};ref=lzma.open(parent/'cases'/(names[ep]+'_100.jsonl.xz'),'rt')
            if kind in ['bootstrap_node','bootstrap_axis']:
                axis=e['axis'];g=e['axis_generation'];h=hist[(ep,axis,g)];N=bisect.bisect_right(h['times'],e['observed_clock']);small={k:v[:N]for k,v in h.items()}
                if e['tick']==100:
                    expected=json.loads(ref.readline());actual={**e,'record':'node'if kind=='bootstrap_node'else'axis'};assert strip(actual)==strip(expected),(ep,axis,'bootstrap identity');counts['reused_identical_bootstrap_records']+=1
                elif kind=='bootstrap_node':
                    assert axis==3 and not e['spec']['harmonic']and e['kind']=='RETAINED';old.verify_spec(e,small,axis);base,_=old.verify_pool(e['base_pool'],e['spec'],small,0.,[],[],{});pool,_=old.verify_pool(e['refined_pool'],e['spec'],small,0.,[],[],{})
                    for q in e['supports']:old.support_check(q,pool);counts['yaw_bootstrap_supports']+=1
                if kind=='bootstrap_node'and e['kind']=='RETAINED':
                    s=dict(e['spec'],amplitude=e['cap']);key=(axis,g,e['id']);assert key not in contexts;n=len(s['scale']);m0=(12 if s['harmonic']else 0)+2*N+len(e['extra_b']);contexts[key]={'spec':s,'cap':e['cap'],'init':N,'m0':m0,'extra_a':e['extra_a'],'extra_b':e['extra_b'],'row_caps':[e['cap']]*N,'pool':{},'cache':{},'active':True,'interval':e['interval'],'versioned_rhs':rhs_enabled,'rhs_revision':0,'pool_revision':{},'pending_rhs':False,'product_expected':products_enabled and s['harmonic'],'product_start':None,'initial_ranges':e.get('ranges')}
                continue
            if kind=='product_bounds_initialized':
                key=(e['axis'],e['axis_generation'],e['leaf']);initialize_products(e,contexts[key],counts);continue
            if kind=='rhs_event':
                key=(e['axis'],e['axis_generation'],e['leaf']);c=contexts[key];h=hist[(ep,key[0],key[1])];assert e['samples']==bisect.bisect_right(h['times'],e['observed_clock']);apply_rhs_event(e,c,counts);continue
            if kind in ['cap_event','product_support_event','phase_event','query_proof','current_query_proof','support_failure']:
                key=(e['axis'],e['axis_generation'],e['leaf']);c=contexts[key];h=hist[(ep,key[0],key[1])];assert e['samples']==bisect.bisect_right(h['times'],e['observed_clock']);check_pool(e,c,h,counts)
                for q in e['supports']:support(q,c,counts)
                if kind in ['cap_event','product_support_event']:coefficient_event(e,c,counts)
                elif kind=='phase_event'and e['pruned']:
                    cert=e['phase']['certificate'];assert e['phase']['valid']and cert is not None;current_rows(c,cert['rows']);certificate([0.]*len(c['spec']['scale']),cert['rows'],cert['weights'],c['pool'],cert['bound'],True);assert cert['bound']>1e-10;c['active']=False;counts['strict_phase_prunes']+=1
                elif kind in ['query_proof','current_query_proof']:
                    current_query=kind=='current_query_proof';assert current_query==current_enabled and len(e['supports'])==(6 if current_query else 18);seen={}
                    if current_query:assert e['query_time']==h['times'][e['samples']-1]and 0<=F(e['time'])-F(e['query_time'])<=1
                    for q in e['supports']:
                        d,k,sign=q['derivative'],(0 if current_query else [.05,.25,1.].index(q['tau'])),q['sign'];assert d in [0,1,2]and sign in [-1,1]and(d,k,sign)not in seen
                        if current_query:assert q['tau']==0
                        seen[(d,k,sign)]=q;direction=[sign*v for v in q['q']];required=padding(c['spec'],F(e['query_time'])if current_query else F(e['time'])+F(q['tau']),d,direction,c['cap'],c['cache'])+F(2e-10);assert F(q['pad'])>=required
                    for d in range(3):
                        for k in range(1 if current_query else 3):
                            a,b=seen[(d,k,-1)],seen[(d,k,1)];offset=F(c['spec']['offset'])if d==0 else F(0)
                            lower=e['lower'][d]if current_query else e['lower'][d][k];upper=e['upper'][d]if current_query else e['upper'][d][k]
                            assert F(lower)<=offset-F(a['bound'])-F(a['pad']);assert F(upper)>=offset+F(b['bound'])+F(b['pad'])
                    aggregates.setdefault((e['frame_id'],key[0]),{})[key[2]]=e
                continue
            assert kind=='frame';frame=frames[e['id']];assert e['episode']==frame['episode']and e['tick']==frame['tick']and e['origin']==frame['time']and tuple(e['generation'])==gen[e['id']];counts['frames']+=1
            for a in e['axes']:
                if a.get('complete'):assert (a['curve'].get('kind')==current_math.KIND)==current_enabled
            if e['proof_snapshot']and e['ready']:
                for j,a in enumerate(e['axes']):
                    active={key[2]:c for key,c in contexts.items()if key[:2]==(j,gen[e['id']][j])and c['active']};q=aggregates[(e['id'],j)];assert set(q)==set(active)=={l['id']for l in a['retained']}
                    for l in a['retained']:assert l['cap']==active[l['id']]['cap']and l['interval']==active[l['id']]['interval']
                    current_query=a['curve'].get('kind')==current_math.KIND
                    if current_query:
                        assert a['current_time']==hist[(ep,j,gen[e['id']][j])]['times'][e['samples'][j]-1]
                        for d in range(3):assert a['current_lower'][d]==min(x['lower'][d]for x in q.values())and a['current_upper'][d]==max(x['upper'][d]for x in q.values())
                    else:
                        for d in range(3):
                            for k in range(3):assert a['lower'][d][k]==min(x['lower'][d][k]for x in q.values())and a['upper'][d][k]==max(x['upper'][d][k]for x in q.values())
                check_continuous(e,counts);row={'episode':ep,'tick':e['tick'],**counts};progress.write(json.dumps(row)+'\n');progress.flush();os.fsync(progress.fileno());print(json.dumps(row),flush=True)
    assert all(not c.get('pending_rhs',False)and(not c.get('product_expected',False)or c.get('product_start')is not None)for c in contexts.values());assert ref is not None;assert json.loads(ref.readline())['record']=='case';assert not ref.readline();ref.close();assert counts['frames']==3005
    save(args.output,{'pass_math':True,'GT_read':False,'counts':counts,'bootstrap_complete_math_reused_only_after_all_non_time_records_identical':True,'all_logged_cap_updates_and_phase_prunes_verified':True,'H_s':0,'not_full_source_gate_or_actual_control_or_plant':True})
if __name__=='__main__':main()

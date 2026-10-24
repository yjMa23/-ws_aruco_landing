"""Exact original193 physical rows and request whitelist; no old optimum in input."""
import copy
import hashlib
import json
import math

SOURCE='build/contact_row_cone_support_20261024/incremental_actual/input.json'
SHA='02dfd5d78d4fb4d5bffacd4b753dca3c7219cd6f34c3edcef30f70f4fe49921f'


def need(ok,why):
    if not ok:raise ValueError(why)


def same(a,b):
    return json.dumps(a,sort_keys=True,separators=(',',':'),allow_nan=False)==json.dumps(b,sort_keys=True,separators=(',',':'),allow_nan=False)


def physical(model):
    p=model['problem'];n=p['columns'];a=p['a'];b=p['b']
    need(type(n) is int and n in (2,7) and model['samples']==171 and len(a)==n*len(b),'CURRENT_SHAPE_AND_SAMPLES')
    need(all(type(v) in (int,float) and math.isfinite(v) for v in a+b),'FINITE_CURRENT_P')
    initial=len(b)-2*n-156;need(initial>=186 and len(b)-2*n<=2048,'ORIGINAL_INITIAL_ROWS')
    for k in range(n):
        for j,sign in enumerate((1,-1)):
            row=initial+2*k+j
            need(a[row*n:(row+1)*n]==[float(sign if i==k else 0) for i in range(n)] and b[row]==1.,'ORIGINAL_STABLE_BOX')
    return dict(columns=n,a=a[:initial*n]+a[(initial+2*n)*n:],b=b[:initial]+b[initial+2*n:])


def select(source):
    ids=sorted({q['leaf'] for g in source['groups'] if g['cohort']=='state_screen' for q in g['queries']})
    need(len(ids)==6 and {source['models'][i]['axis'] for i in ids}==set(range(6)),'SIX_REAL_STATE_SCREEN_MODELS')
    models=[]
    for i in ids:
        original=source['models'][i]
        need(original['id']==i and original['frame_id']==193 and original['observed_time']==1009.65,'ORIGINAL_MODEL_VERSION')
        models.append(dict(id=i,axis=original['axis'],revision=original['revision'],samples=original['samples'],
                           observed=original['observed_time'],key=original['key'],spec=copy.deepcopy(original['original_spec']),problem=physical(original)))
    requests=[]
    for g,group in enumerate(source['groups']):
        kept=[q for q in group['queries'] if q['leaf'] in ids]
        need(len(kept)==1,'ONE_SELECTED_QUERY_PER_ORIGINAL_GROUP')
        q=kept[0];m=source['models'][q['leaf']]
        need(q['revision']==m['revision'] and len(q['q'])==m['problem']['columns'] and all(math.isfinite(v) for v in q['q']),'CURRENT_DIRECTION_VERSION')
        requests.append(dict(id=len(requests),group=g,axis=group['axis'],cohort=group['cohort'],context=copy.deepcopy(group['context']),
                             **{k:copy.deepcopy(q[k]) for k in ('leaf','revision','q','constant_exact','constant_interval')}))
    need(len(requests)==132 and sum(r['cohort']=='state_screen' for r in requests)==120,'COMPLETE_SELECTED132')
    return dict(source_sha256=SHA,models=models,requests=requests,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)


def source(root):
    p=root/SOURCE;need(hashlib.sha256(p.read_bytes()).hexdigest()==SHA,'FROZEN_ORIGINAL_SOURCE');return json.loads(p.read_bytes())


def fixture(data):
    by_id={m['id']:m for m in data['models']};lines=[str(len(data['requests']))]
    for r in data['requests']:
        p=by_id[r['leaf']]['problem'];lines.append(' '.join(map(str,(r['id'],p['columns'],len(p['b']),0))))
        lines.append(' '.join(repr(v) for v in p['a']+p['b']+r['q']))
    return ('\n'.join(lines)+'\n').encode()

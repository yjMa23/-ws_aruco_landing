"""Verify nominal identity and transfer all certified leaves to the existing envelope."""
import argparse,hashlib,json,lzma,math,os
from pathlib import Path
import mpmath as mp
mp.mp.dps=80

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,d):
    with p.open('x')as f:json.dump(d,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def exact(x):
    a,b=float(x).as_integer_ratio();return mp.mpf(a)/b

def verify_nominal(axis,spec,origin):
    nominal=axis['nominal'];curve=axis['curve'];assert nominal['valid']and nominal['status']==0 and nominal['curve']==curve
    for key in ['reference','offset','frequency','harmonic']:assert curve[key]==spec[key],key
    n=4 if spec['harmonic']else 2;p=nominal['primal'];assert len(p)==n+1 and all(math.isfinite(v)for v in p)
    coefficients=[p[j]*spec['scale'][j]if j<n else 0. for j in range(4)]
    assert curve['coefficients'][1:]==coefficients[1:]
    t=float(origin+.05-spec['reference']);s=exact(t);w=exact(spec['frequency']);a,b,c,d=map(exact,coefficients)
    original=exact(spec['offset'])+a+b*s
    if spec['harmonic']:original+=c*mp.sin(w*s)+d*(mp.cos(w*s)-1)
    target=axis['lower'][0][0]/2.+axis['upper'][0][0]/2.
    error=abs(exact(curve['coefficients'][0])-(a+exact(target)-original));assert error<exact(2e-10)
    return float(error)

def main():
    p=argparse.ArgumentParser();p.add_argument('--forest-run',required=True,type=Path);p.add_argument('--run',required=True,type=Path);args=p.parse_args();r=args.run.resolve();root=r.parents[1];parent=args.forest_run.resolve()
    assert json.loads((parent/'independent_report.json').read_text())['pass_math']
    for name,h in json.loads((parent/'implementation_freeze.json').read_text())['sha256'].items():assert sha(root/name)==h,name
    for name,h in json.loads((parent/'output_freeze.json').read_text())['sha256'].items():assert sha(parent/name)==h,name
    entries=json.loads((parent/'development_index.json').read_text())['cases'];assert len(entries)==20;inputs=r/'inputs';inputs.mkdir();records=[];maximum=0.;sources={}
    for entry in entries:
        path=parent/'cases'/(entry['case']+'.jsonl.xz');source=parent/'inputs'/(entry['case']+'.json');assert sha(path)==entry['raw_sha256']and sha(source)==entry['source_input_sha256'];job=json.loads(source.read_text());axes=[];selected=None;best=math.inf
        with lzma.open(path,'rt')as f:
            for line in f:
                x=json.loads(line)
                if x['record']=='node'and x['kind']=='RETAINED':
                    phase=x['refined_phase'];score=phase['primal'][-1]if phase['ranking_valid']else math.inf
                    if selected is None or score<best:selected=x['spec'];best=score
                elif x['record']=='axis':
                    assert selected is not None and x['axis']==len(axes);maximum=max(maximum,verify_nominal(x,selected,job['origin']));axes.append({'curve':x['curve'],'lower':x['lower'],'upper':x['upper'],'retained':[{'parent_leaf':a['id'],'cap':a['cap'],'interval':a['interval']}for a in x['retained']]});selected=None;best=math.inf
        assert len(axes)==6;snapshot={'qualified_compact_input':True,'origin':job['origin'],'axes':axes,'job':job};target=inputs/(entry['case']+'.json');save(target,snapshot);episode,tick=entry['case'].rsplit('_',1);records.append({'case':entry['case'],'episode':episode,'tick':int(tick),'origin':job['origin'],'file':target.name,'sha256':sha(target)});sources[str(path.relative_to(root))]=sha(path);sources[str(source.relative_to(root))]=sha(source)
    save(inputs/'index.json',{'cases':records,'GT_read':False,'parent_math_sha256':sha(parent/'independent_report.json')})
    names=[str(p.relative_to(r))for p in inputs.iterdir()if p.is_file()]
    save(r/'verified_input_receipt.json',{'pass_':True,'sha256':{name:sha(r/name)for name in names},'parent_source_sha256':sources,'nominal_curves_checked':120,'maximum_independent_centering_error':maximum,'GT_read':False,'nominal_not_a_feasibility_witness':True,'H_s':0})
    print('FULL20_NATIVE_FOREST_TRANSFER_PASS',maximum,flush=True)
if __name__=='__main__':main()

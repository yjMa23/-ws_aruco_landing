"""Independent exact certificates and unchanged1680 reference quality checks."""
import argparse,csv,hashlib,json,lzma,math,os,sys
from fractions import Fraction as F
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_reoptimized_support_offline'))
from verify_reoptimized import augmented,final_certificate,stats

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);r=p.parse_args().run.resolve();root=r.parents[1]
    for path,h in load(r/'implementation_freeze.json')['sha256'].items():assert sha(root/path)==h,path
    for path,h in load(r/'independent_protocol_before_execution.json')['sha256'].items():assert sha(root/path)==h,path
    for path,h in load(r/'verified_input_receipt.json')['sha256'].items():assert sha(r/path)==h,path
    assert sha(r/'native_raw.jsonl.xz')==load(r/'native_wrapper.json')['raw_sha256'];fixtures=load(r/'fixtures.json.xz');matrices=[augmented(x)for x in fixtures['matrices']];refs={x['id']:x for x in load(r/'reference_values.json.xz')['references']};assert len(matrices)==40 and len(refs)==1680
    count=cached=backends=invalid=prepared=0;timing=[];quality=[];batches=[];prepare=[];padding=0.
    with lzma.open(r/'native_raw.jsonl.xz','rt')as stream:
        for line in stream:
            x=json.loads(line)
            if x['kind']=='prepare':assert x['matrix']==len(prepare)and x['input_seed_count_not_consumed']==6;prepare.append(x['one_session_prepare_s']);continue
            if x['kind']=='batch':assert x['matrix']==len(batches);batches.append(x['prepare_queries_json_flush_s']);continue
            if x.get('backend_basis_prepared',False):
                assert x['used_fallback']and x['backend_attempted']and x['backend']['valid'];prepared+=1
            q=fixtures['queries'][count];assert x['kind']=='query'and x['id']==count==q['id']and x['matrix']==q['matrix']and x['local']==q['local']and x['slot']==q['local']%18 and x['valid'];m=matrices[x['matrix']];exact=final_certificate(m,q['objective'],x);witness=sum((F(a)*b for a,b in zip(q['objective'],m['point'])),F(0));assert exact>=witness and F(x['bound'])>=witness;padding=max(padding,float(F(x['sparse_bound'])-exact));assert x['cached']!=x['used_fallback']and x['new_rows_checked']==0
            if x['cached']:assert x['fallback']is None and not x['backend_attempted'];cached+=1
            else:
                f=x['fallback'];assert f is not None and 0<=f['pivots']<=100 and f['stop']in range(5)
                if x['backend_attempted']:backends+=1;invalid+=not x['backend']['valid']
            fields={k:x[k]for k in ['check_s','certify_s','retighten_s','total_s','whole_call_s']};assert all(math.isfinite(v)and v>=0 for v in fields.values());assert fields['whole_call_s']>=fields['total_s']and sum(fields[k]for k in ['check_s','certify_s','retighten_s'])<=fields['total_s']+1e-9;timing.append({'id':count,'matrix':x['matrix'],'slot':x['slot'],'cached':x['cached'],**fields})
            if count in refs:
                ref=refs[count];assert ref['matrix']==x['matrix']and ref['local']==x['local'];delta=F(x['bound'])-F(ref['reference_bound']);quality.append({'id':count,'matrix':x['matrix'],'bound':x['bound'],'reference':ref['reference_bound'],'difference_m':float(delta),'within1um':delta<=F(1e-6)})
            count+=1
    assert count==16080 and len(batches)==len(prepare)==40 and len(quality)==1680
    for name,rows in [('timing_samples.csv',timing),('quality_samples.csv',quality)]:
        with(r/name).open('x')as f:writer=csv.DictWriter(f,fieldnames=rows[0]);writer.writeheader();writer.writerows(rows);f.flush();os.fsync(f.fileno())
    report={'pass_exact_certificates':True,'matrices':40,'support_queries':count,'cached_queries':cached,'full_reoptimizations':count-cached,'backend_basis_prepared':prepared,'backend_calls':backends,'invalid_backend_calls':invalid,'maximum_interval_padding':padding,'qualified_reference_values_reused':1680,'quality_above1um':sum(not x['within1um']for x in quality),'maximum_reference_widening_m':max(x['difference_m']for x in quality),'query_timing':stats([x['whole_call_s']for x in timing]),'cached_timing':stats([x['whole_call_s']for x in timing if x['cached']]),'batch_prepare_queries_parse_json_flush_timing':stats(batches),'one_prepare_timing':stats(prepare),'not_append_stream_or_full_source_or_50ms_system_gate':True,'GT_read':False,'H_s':0}
    with(r/'independent_report.json').open('x')as f:json.dump(report,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps(report),flush=True)
    if invalid or report['quality_above1um']:raise SystemExit(1)
if __name__=='__main__':main()

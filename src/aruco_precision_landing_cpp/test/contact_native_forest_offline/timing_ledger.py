"""Preserve every emitted duration by scope; overlapping timers are never added."""
import argparse,csv,hashlib,json,lzma,math,os
from pathlib import Path

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def summary(values):
    a=sorted(values);n=len(a)
    return {'n':n,'mean_s':math.fsum(a)/n,'P95_s':a[math.ceil(.95*n)-1],'P99_s':a[math.ceil(.99*n)-1],'max_s':a[-1],'deadline50ms_exceeded':sum(v>.05 for v in a),'quantile':'nearest_rank'}
def walk(value,path=''):
    if isinstance(value,dict):
        for k,v in value.items():
            key=path+'.'+k if path else k
            if k.endswith('_s')and k!='H_s'and isinstance(v,(float,int))and not isinstance(v,bool):
                assert math.isfinite(v)and v>=0,(key,v);yield key,float(v)
            elif isinstance(v,(dict,list)):yield from walk(v,key)
    elif isinstance(value,list):
        for i,v in enumerate(value):
            if isinstance(v,(dict,list)):yield from walk(v,path+'['+str(i)+']')
def scope(path):
    import re
    return re.sub(r'\[\d+\]','[]',path)
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);args=p.parse_args();r=args.run.resolve();index=json.loads((r/'development_index.json').read_text());groups={};fail={'raw_phase_failures':0,'raw_support_backend_failures':0,'equivalent_phase_recoveries':0,'equivalent_support_recoveries':0,'precise_support_recoveries':0,'unresolved_phase_queries':0,'unresolved_support_queries':0};count=0
    def add(writer,case,record,axis,node,path,value):
        nonlocal count
        key=record+'.'+scope(path);groups.setdefault(key,[]).append(value);writer.writerow([case,record,axis,node,path,value]);count+=1
    with lzma.open(r/'complete_timing_samples.csv.xz','xt',preset=1,newline='')as f:
        writer=csv.writer(f);writer.writerow(['case','record','axis','node','scope_path','duration_s'])
        for entry in index['cases']:
            path=r/'cases'/(entry['case']+'.jsonl.xz');assert sha(path)==entry['raw_sha256']
            for key in ['native_child_parse_forest_json_communicate_s','compress_fsync_parse_summary_s','whole_s']:add(writer,entry['case'],'wrapper','','',key,entry[key])
            with lzma.open(path,'rt')as src:
                for line in src:
                    x=json.loads(line)
                    for key,value in walk(x):add(writer,entry['case'],x['record'],x.get('axis',''),x.get('id',''),key,value)
                    if x['record']=='node':
                        for key in ['phase','refined_phase']:
                            if key not in x:continue
                            y=x[key];failed='original_failure'in y or not y['valid'];fail['raw_phase_failures']+=failed;fail['equivalent_phase_recoveries']+=failed and y.get('equilibrated_retry')is not None and y['equilibrated_retry']['valid'];fail['unresolved_phase_queries']+=not y['valid']
                        for y in x.get('coefficients',[])+x.get('supports',[]):
                            b=y.get('backend')
                            if b is None:continue
                            failed='original_failure'in b or not b['valid'];fail['raw_support_backend_failures']+=failed;fail['equivalent_support_recoveries']+=failed and b.get('equilibrated_retry')is not None and b['equilibrated_retry']['valid'];fail['precise_support_recoveries']+=y.get('resolved_by_precision',False);fail['unresolved_support_queries']+=not b['valid']and not y.get('resolved_by_precision',False)
    with(r/'complete_timing_samples.csv.xz').open('rb')as f:os.fsync(f.fileno())
    report={'samples':count,'scopes':{k:summary(v)for k,v in groups.items()},'numerical_classification':fail,'not_full_sensor_to_plant_timing':True,'excluded':['pixels/observation-generation','coordinate/time alignment','window and four-state','NMPC','actual command adoption','plant/contact','full mission journal'],'nested_timers_overlap_do_not_sum':True,'native_case_timer_stops_before_final_case_JSON_write':True,'wrapper_child_includes_final_case_write_and_communicate':True,'H_s':0}
    with(r/'complete_timing_summary.json').open('x')as f:json.dump(report,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps({'samples':count,'classification':fail,'wrapper':report['scopes']['wrapper.native_child_parse_forest_json_communicate_s']}),flush=True)
if __name__=='__main__':main()

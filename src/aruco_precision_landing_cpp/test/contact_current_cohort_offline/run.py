"""One fixed six-axis cold transaction. Every stdout byte and failure is retained."""
import json
import os
from pathlib import Path
import queue
import subprocess
import threading
import time
from common import dump,need,module,finite_tree
cpj=module('cohort_cpj',Path(__file__).resolve().parent.parent/'contact_prediction_journal_offline/independent_journal.py')


def capture(axis,stream,path,events):
    try:
        with path.open('xb') as f:
            magic=stream.read(8);f.write(magic);need(magic==cpj.MAGIC,'CPJ magic')
            while True:
                header=stream.read(5);f.write(header)
                if not header:break
                need(len(header)==5,'header truncated');tag=header[0];size=int.from_bytes(header[1:],'little')
                need(tag in (0,1) and 0<size<=cpj.MAX_PAYLOAD,'bounded CPJ')
                payload=stream.read(size);f.write(payload);need(len(payload)==size,'payload truncated')
                if tag==1:
                    r=cpj.payload_value(tag,payload);need(set(r)=={'record','value'} and r['record']=='frame','control wrapper');v=r['value'];finite_tree(v)
                    need(v['kind'] in ('boot','done','failure'),'known control');events.put((axis,v,time.perf_counter()))
            f.flush();os.fsync(f.fileno())
    except Exception as e:events.put((axis,dict(kind='capture_failure',reason=str(e)),time.perf_counter()))


def execute(worker,compare,inputs,out):
    begin=time.perf_counter();out.mkdir(parents=True,exist_ok=False);events=queue.Queue();processes=[];threads=[];errors=[];stderr=[];boots={};done={};failures=[]
    reference=json.loads((inputs/'reference.json').read_bytes())
    for axis in range(6):
        err=(out/f'axis{axis}.stderr').open('xb');stderr.append(err)
        p=subprocess.Popen([str(worker),str(inputs/f'axis{axis}.json')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=err,env={**os.environ,'OMP_NUM_THREADS':'1','OPENBLAS_NUM_THREADS':'1'})
        processes.append(p);t=threading.Thread(target=capture,args=(axis,p.stdout,out/f'axis{axis}.cpj',events));t.start();threads.append(t)
    while len(boots)<6:
        try:axis,value,stamp=events.get(timeout=5.)
        except queue.Empty:failures.append(dict(kind='boot_timeout'));break
        if value['kind']!='boot' or axis in boots or value.get('axis')!=axis:failures.append(dict(value,axis=axis));break
        boots[axis]=stamp
    query_start=None;delivery=None
    if len(boots)==6:
        query_start=time.perf_counter()
        for p in processes:p.stdin.write(b'START\n');p.stdin.flush();p.stdin.close()
        while len(done)+len(errors)<6:
            try:axis,value,stamp=events.get(timeout=5.)
            except queue.Empty:failures.append(dict(kind='result_timeout'));break
            if value['kind']=='done' and axis not in done and axis not in errors and value.get('axis')==axis:
                need(value['groups']==6 and value['obligations']>0 and value['source_gate_pass'] is False,'complete axis result');done[axis]=(value,stamp)
            else:errors.append(axis);failures.append(dict(value,axis=axis))
        if len(done)==6:delivery=max(v[1] for v in done.values())-query_start
    exits=[]
    for p in processes:
        if p.stdin and not p.stdin.closed:p.stdin.close()
        try:exits.append(p.wait(timeout=5.))
        except subprocess.TimeoutExpired:p.kill();exits.append(p.wait());failures.append(dict(kind='watchdog_kill'))
    for t in threads:t.join(timeout=5.);need(not t.is_alive(),'capture stopped')
    for p in processes:p.stdout.close()
    for f in stderr:f.close()
    while not events.empty():
        axis,value,stamp=events.get();failures.append(dict(value,axis=axis))
    comparison=None;comparison_wall=None
    if len(done)==6 and not failures and exits==[0]*6:
        axes=[done[a][0]['formed'] for a in range(6)]
        need(sum(done[a][0]['obligations'] for a in range(6))==1650,'all 1650 obligations')
        dump(out/'comparison_input.json',dict(origin=reference['origin'],reference=reference['reference'],axes=axes))
        start=time.perf_counter()
        with (out/'comparison.json').open('xb') as f,(out/'comparison.stderr').open('xb') as err:
            result=subprocess.run([str(compare),str(out/'comparison_input.json')],stdout=f,stderr=err,timeout=5.,check=False);f.flush();os.fsync(f.fileno())
        comparison_wall=time.perf_counter()-start
        if result.returncode:failures.append(dict(kind='comparison_failure',exit=result.returncode))
        else:comparison=json.loads((out/'comparison.json').read_bytes());finite_tree(comparison)
    elapsed=time.perf_counter()-begin
    result=dict(exits=exits,boots=len(boots),completed_axes=len(done),failures=failures,query_delivery_ms=None if delivery is None else delivery*1000,
                startup_to_all_boot_ms=None if len(boots)!=6 else (max(boots.values())-begin)*1000,comparison_wall_ms=None if comparison_wall is None else comparison_wall*1000,
                parent_before_report_ms=elapsed*1000,axes=[dict(v[0]) for a,v in sorted(done.items())],
                observation_to_publication_ms=None,handover_ms=None,command_adoption_ms=None,source_gate_pass=False,adoptable=False,full_offline_goal_pass=False)
    dump(out/'transaction.json',result)
    with (out/'transaction.json').open('rb') as f:os.fsync(f.fileno())
    dump(out/'completion_clock.json',dict(parent_including_report_fsync_ms=(time.perf_counter()-begin)*1000))
    return result


if __name__=='__main__':
    raise SystemExit('STOP: fixed original193 trial retained; no repeat or parameter search; use reader.py')

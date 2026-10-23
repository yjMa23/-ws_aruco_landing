"""Inspect every published model frame; ideal cells never imply actual control success."""
import argparse,csv,json,lzma,os
from pathlib import Path

def main():
    p=argparse.ArgumentParser();p.add_argument('--run',required=True,type=Path);r=p.parse_args().run;summary={};rows=[]
    with lzma.open(r/'native_raw.jsonl.xz','rb')as source:
        for line in source:
            if b'"record":"frame"'not in line:continue
            f=json.loads(line);c=f['continuous'];row={'id':f['id'],'episode':f['episode'],'tick':f['tick'],'ready':f['ready'],'available':f['available'],'recapture':f['recapture'],'minimum_inside_ideal_gap_m':c['minimum_inside_ideal_gap_m']if c else None,'ideal_inside_cells':c['ideal_inside_cells']if c else 0,'longest_ideal_run_s':c['longest_ideal_run_s']if c else 0.};rows.append(row)
            s=summary.setdefault(str(f['episode']),{'frames':0,'ready_frames':0,'frames_with_ideal_cell':0,'minimum_inside_ideal_gap_m':None,'longest_ideal_run_s':0.});s['frames']+=1;s['ready_frames']+=f['ready'];s['frames_with_ideal_cell']+=row['ideal_inside_cells']>0;s['longest_ideal_run_s']=max(s['longest_ideal_run_s'],row['longest_ideal_run_s'])
            if row['minimum_inside_ideal_gap_m']is not None:s['minimum_inside_ideal_gap_m']=min(s['minimum_inside_ideal_gap_m']if s['minimum_inside_ideal_gap_m']is not None else float('inf'),row['minimum_inside_ideal_gap_m'])
    assert len(rows)==3005 and len(summary)==5
    with(r/'model_frame_samples.csv').open('x')as f:w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows);f.flush();os.fsync(f.fileno())
    with(r/'model_development_summary.json').open('x')as f:json.dump({'frames':3005,'summary_by_episode':summary,'not_reachable_window_or_actual_control':True,'H_s':0,'full_source_gate_pass':False},f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps(summary),flush=True)
if __name__=='__main__':main()

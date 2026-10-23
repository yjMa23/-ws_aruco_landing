"""Read the immutable raw callback clocks; this is not full-loop qualification."""
import argparse,csv,hashlib,json,os
from pathlib import Path
import numpy as np


def statistics(rows,key):
    values=np.array([float(row[key])for row in rows]);assert len(values)and np.isfinite(values).all()and np.all(values>=0)
    return dict(count=len(values),mean_s=float(np.mean(values)),P95_s=float(np.quantile(values,.95)),P99_s=float(np.quantile(values,.99)),max_s=float(np.max(values)),deadline_misses=int(np.count_nonzero(values>.05)),deadline_s=.05)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();run=args.run
    ledger={}
    for mode in ['development_prefixes','development_stream','restored_stream_replay']:
        path=run/mode/'journal.csv';rows=list(csv.DictReader(path.open()));assert len(rows)==3005
        selected=[row for row in rows if row['prediction_valid']=='1'];assert len(selected)==(20 if mode=='development_prefixes'else 2426)
        stages=['update_s','fit_s','predict_s','serialize_s','actual_write_s','through_export_s']
        ledger[mode]=dict(raw_journal=str(path.resolve()),raw_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),all_frames={k:statistics(rows,k)for k in stages},valid_predictions={k:statistics(selected,k)for k in stages},missed_callbacks=[{k:row[k]for k in ['episode','tick','origin','through_export_s']}for row in rows if float(row['through_export_s'])>.05])
    result=dict(pass_=True,groups=ledger,clock='steady_clock wall time',included=['CSV split/parse','causal observation update','fit','201 predictions and shapes','all201 digest','21 stream anchors or201 prefix serialization','predictions and parameter flush'],excluded=['getline input I/O','journal own serialization/write/flush','pixel simulation/detection','coordinate/time upstream','window/state machine','NMPC/command adoption','independent plant and full-loop recording'],full_loop_deadline_qualified=False,WCET_claim=False,H_s=0)
    with args.output.open('x')as stream:json.dump(result,stream,indent=2);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    print(json.dumps({mode:record['valid_predictions']['through_export_s']for mode,record in ledger.items()}),flush=True)


if __name__=='__main__':main()

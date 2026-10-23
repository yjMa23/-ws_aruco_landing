"""One predeclared alternative on every first-run lifted LP failure, unchanged."""
import argparse,hashlib,json,lzma,os,time
from fractions import Fraction as F
from pathlib import Path
import numpy as np
from scipy.optimize import linprog
from independent_replay import exact


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--development',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);args=parser.parse_args()
    index=json.loads((args.development/'index.json').read_text());assert len(index['cases'])==20
    records=[];options=dict(presolve=False,primal_feasibility_tolerance=1e-9,dual_feasibility_tolerance=1e-9)
    for path in sorted(args.development.glob('*/failure_channel_*.json.xz')):
        with lzma.open(path,'rt')as stream:lp=json.load(stream)
        start=time.monotonic()
        result=linprog(lp['c'],A_ub=lp['A_ub'],b_ub=lp['b_ub'],bounds=lp['bounds'],method='highs-ipm',options=options)
        record=dict(case=path.parent.name,failure_sha256=hashlib.sha256(path.read_bytes()).hexdigest(),
                    stage=lp['stage'],original_status=lp['status'],original_message=lp['message'],
                    replacement_status=int(result.status),replacement_success=bool(result.success),
                    replacement_message=result.message,elapsed_s=time.monotonic()-start)
        if result.x is not None:
            residual=max(sum((F(v)*F(float(z))for v,z in zip(row,result.x)),F(0))-F(b)for row,b in zip(lp['A_ub'],lp['b_ub']))
            box=[float(bound[1])for bound in lp['bounds'] if bound[1]is not None]
            a=np.array(lp['A_ub']);b=np.array(lp['b_ub']);phase=lp['stage']!='support'
            dual=[[i,-float(v)]for i,v in enumerate(result.ineqlin.marginals)if v<0.]
            certificate=exact(a[:,:-1]if phase else a,b,box,dual,None if phase else -np.array(lp['c']))
            record.update(x=result.x.tolist(),marginals=result.ineqlin.marginals.tolist(),fun=float(result.fun),
                          exact_max_primal_violation=str(residual),certificate=str(certificate))
        records.append(record)
    report=dict(method='highs-ipm',options=options,cases=records,all_success=all(row['replacement_success']for row in records),
                all_residuals_within_1e_9=all('exact_max_primal_violation'in row and F(row['exact_max_primal_violation'])<=F(1e-9)for row in records))
    with args.output.open('x')as stream:json.dump(report,stream,indent=2,allow_nan=False);stream.write('\n');stream.flush();os.fsync(stream.fileno())
    print(json.dumps({k:v for k,v in report.items()if k!='cases'}),flush=True)
    assert records and report['all_success']and report['all_residuals_within_1e_9']


if __name__=='__main__':main()

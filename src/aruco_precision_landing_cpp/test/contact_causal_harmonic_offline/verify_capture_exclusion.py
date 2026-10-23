"""Exact rational exclusion of the current proxy, never of observational feasibility."""
import argparse,csv,hashlib,json,math,os
from fractions import Fraction as F
from pathlib import Path
import numpy as np


def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):return json.loads(p.read_text())
def down(value):
    result=float(value)
    return math.nextafter(result,-math.inf)if F(result)>value else result
def solve(matrix,vector):
    n=len(vector);rows=[[F(v)for v in row]+[F(b)]for row,b in zip(matrix,vector)]
    for j in range(n):
        pivot=next(i for i in range(j,n)if rows[i][j]);rows[j],rows[pivot]=rows[pivot],rows[j]
        value=rows[j][j];rows[j]=[v/value for v in rows[j]]
        for i in range(n):
            if i!=j:
                value=rows[i][j];rows[i]=[a-value*b for a,b in zip(rows[i],rows[j])]
    return [r[-1]for r in rows]
def normal(q):
    w,x,y,z=map(F,q);norm=w*w+x*x+y*y+z*z
    assert norm>0
    return [2*(x*z+w*y)/norm,2*(y*z-w*x)/norm,(w*w-x*x-y*y+z*z)/norm]
def leverage(times,now):
    times=list(map(F,times));now=F(now);n=len(times);mean=sum(times,F(0))/n
    spread=sum(((t-mean)**2 for t in times),F(0));assert n>=20 and spread>0 and now>=max(times)
    return F(1,n)+(now-mean)**2/spread
def matrix_from_numeric(values):
    matrix=np.zeros((12,12));index=31
    for i in range(12):
        for j in range(i,12):matrix[i,j]=matrix[j,i]=values[index];index+=1
    return matrix
def save(path,value):
    with path.open('x')as stream:json.dump(value,stream,indent=2);stream.write('\n');stream.flush();os.fsync(stream.fileno())


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);run=parser.parse_args().run.resolve();root=run.parents[1]
    protocol=load(run/'capture_exclusion_protocol_before_implementation.json')
    for name,value in protocol['docs_sha256'].items():assert sha(root/name)==value
    report_path=Path(protocol['evaluation_report']);assert sha(report_path)==protocol['evaluation_report_sha256'];evaluation=load(report_path)
    assert sha(run/'development_freeze.json')==protocol['source_development_freeze_sha256']
    for name,value in load(run/'development_freeze.json')['sha256'].items():assert sha(run/name)==value
    errors_path=report_path.parent/'errors.csv';witness=None
    for row in csv.DictReader(errors_path.open()):
        if row['inside_original_task']=='1'and(witness is None or float(row['score'])>float(witness['score'])):witness=row
    assert witness is not None
    for row in csv.reader((run/witness['mode']/'predictions.csv').open()):
        if row[0]==witness['episode']and row[1]==witness['tick']and float(row[3])==float(witness['tau']):
            numeric=list(map(float,row[5:]));matrix=matrix_from_numeric(numeric);witness_matrix=matrix.copy();break
    else:raise AssertionError('source witness missing')
    error=[F(float(witness['e'+str(i)]))for i in range(12)];solution=solve(matrix,error);q2=sum((a*b for a,b in zip(error,solution)),F(0));assert q2>0
    assert F(evaluation['q_dev'])**2>=q2
    output=run/'capture_exclusion';output.mkdir();threshold=F(.005)**2;sigma2=min(F(.01)**2,F(.01*.01));histories={};frames=0;theoretical=0;closest_origin=None
    with(output/'origin_lower_bounds.csv').open('x',newline='')as stream:
        writer=csv.writer(stream);writer.writerow(['episode','tick','origin','samples','projected_square_lower','threshold_square','excluded_in_exact_proxy_definition'])
        for row in csv.DictReader((run/'development_stream/journal.csv').open()):
            history=histories.setdefault(row['episode'],[])
            if row['available']=='1':
                if row['update_status']=='1':history.clear()
                assert row['update_status']in ['0','1'];history.append(F(float(row['origin'])))
                while len(history)>601 or history[-1]-history[0]>30:history.pop(0)
            assert len(history)==int(row['samples'])
            if row['prediction_valid']!='1':continue
            value=q2*sigma2*leverage(history,float(row['origin']));lower=down(value);excluded=F(lower)>threshold
            frames+=1;theoretical+=excluded
            writer.writerow([row['episode'],row['tick'],row['origin'],len(history),lower,float(threshold),int(excluded)])
            if closest_origin is None or value<F(closest_origin['exact_projected_square']):closest_origin=dict(episode=row['episode'],tick=int(row['tick']),exact_projected_square=str(value),lower_float=lower)
        stream.flush();os.fsync(stream.fileno())
    points=0;actual_excluded=0;eligible_points=0;eligible_excluded=0;closest_point=None
    with(output/'point_lower_bounds.csv').open('x',newline='')as stream:
        writer=csv.writer(stream);writer.writerow(['mode','episode','tick','origin','tau','inside_original_task','projected_square_lower','threshold_square','certified_proxy_empty'])
        for mode in ['development_prefixes','development_stream']:
            rows=csv.reader((run/mode/'predictions.csv').open());next(rows)
            for row in rows:
                numeric=list(map(float,row[5:]));matrix=matrix_from_numeric(numeric)
                assert all(matrix[i,j]==0 for i in range(3)for j in range(6,9))
                n=normal(numeric[9:13]);variance=sum((n[i]*F(matrix[i,j])*n[j]for i in range(3)for j in range(3)),F(0));value=q2*variance;lower=down(value);excluded=F(lower)>threshold
                eligible=(float(row[2])+float(row[3]))<=1030.;points+=1;actual_excluded+=excluded;eligible_points+=eligible;eligible_excluded+=eligible and excluded
                writer.writerow([mode,row[0],row[1],row[2],row[3],int(eligible),lower,float(threshold),int(excluded)])
                if closest_point is None or value<F(closest_point['exact_projected_square']):closest_point=dict(mode=mode,episode=row[0],tick=int(row[1]),tau=float(row[3]),exact_projected_square=str(value),lower_float=lower)
        stream.flush();os.fsync(stream.fileno())
    result=dict(pass_=True,scale_witness=witness,scale_witness_matrix=witness_matrix.tolist(),
                exact_required_scale_square=str(q2),recorded_error_witness=[str(v)for v in error],sigma_floor_square=str(sigma2),gap_threshold_square=str(threshold),
                valid_origins=frames,origins_excluded_in_exact_proxy_definition=theoretical,closest_origin=closest_origin,exported_points=points,
                actual_point_proxy_exclusions=actual_excluded,points_inside_original_task=eligible_points,excluded_points_inside_original_task=eligible_excluded,closest_point=closest_point,
                source_evaluation_report_sha256=sha(report_path),source_errors_sha256=sha(errors_path),scope='THIS_PROXY_ONLY_NOT_OBSERVATIONAL_IMPOSSIBILITY',H_s=0,landing_success=None)
    assert frames==2426 and points==54966
    save(output/'report.json',result)
    print(json.dumps({k:v for k,v in result.items()if k not in ['scale_witness_matrix','recorded_error_witness','scale_witness']}),flush=True)


if __name__=='__main__':main()

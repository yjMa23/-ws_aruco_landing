"""Exact dyadic/rational certificate reader; imports no tested implementation."""
import argparse,csv,hashlib,json,math,os,time
from fractions import Fraction as F
from pathlib import Path


def matrix(values):
    result=[[F(0)for _ in range(6)]for _ in range(6)];index=0
    for i in range(6):
        for j in range(i,6):result[i][j]=result[j][i]=values[index];index+=1
    return result
def ldlt(a,strict=False):
    n=len(a);l=[[F(int(i==j))for j in range(n)]for i in range(n)];d=[]
    for j in range(n):
        pivot=a[j][j]-sum((l[j][k]**2*d[k]for k in range(j)),F(0));assert pivot>0 if strict else pivot>=0
        d.append(pivot)
        for i in range(j+1,n):
            residual=a[i][j]-sum((l[i][k]*l[j][k]*d[k]for k in range(j)),F(0))
            if pivot:l[i][j]=residual/pivot
            else:assert residual==0
    return d
def check(status,numeric):
    x=list(map(F,numeric));c=x[:6];q=matrix(x[6:27]);a=x[27:33];y,epsilon,beta,klo,khi,error=x[33:39];nc=x[39:45];nq=matrix(x[45:66]);direction=x[66:72];low,high=x[72:74]
    assert epsilon>0 and beta>=0 and error>=0;ldlt(q,True);ldlt(nq,True)
    w=[sum((q[i][j]*a[j]for j in range(6)),F(0))for i in range(6)];s=sum((a[i]*w[i]for i in range(6)),F(0));d=y-sum((a[i]*c[i]for i in range(6)),F(0));t=beta/(1+beta*s);k=1+beta*epsilon**2-t*d*d
    if status==0:
        assert beta>0 and k>0 and klo<=k<=khi
        exact_center=[c[i]+t*d*w[i]for i in range(6)];assert sum(((nc[i]-exact_center[i])**2 for i in range(6)),F(0))<=error
        factor=1+F(1,2**20);ball=1+F(2**20)
        difference=[[nq[i][j]-factor*k*(q[i][j]-t*w[i]*w[j])-(ball*error if i==j else 0)for j in range(6)]for i in range(6)]
        ldlt(difference)
    else:
        assert nc==c and nq==q
        if status==2:
            if any(a):assert k<0 and klo<=k<=khi<0
            else:assert abs(y)>epsilon
        elif status==1:assert beta==0 and(any(a)or abs(y)<=epsilon)
        else:assert status==3
    mean=sum((direction[i]*nc[i]for i in range(6)),F(0));variance=sum((direction[i]*nq[i][j]*direction[j]for i in range(6)for j in range(6)),F(0))
    assert high>=mean>=low and(high-mean)**2>=variance and(mean-low)**2>=variance
    return c,q,nc,nq
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--input',required=True,type=Path);parser.add_argument('--output',required=True,type=Path);args=parser.parse_args();counts={str(i):0 for i in range(5)};previous={};rows=0;start=time.monotonic()
    for row in csv.DictReader(args.input.open()):
        assert int(row['id'])==rows;status=int(row['status']);sequence=int(row['sequence']);numeric=[F(float(row['v'+str(i)]))for i in range(74)];c,q,nc,nq=check(status,numeric)
        if sequence>=0:
            if sequence in previous:assert (c,q)==previous[sequence]
            previous[sequence]=(nc,nq)
        counts[str(status)]+=1;rows+=1
        if rows%64==0:print(json.dumps({'exact_records':rows}),flush=True)
    assert rows==576 and len(previous)==8 and counts['4']==0 and all(counts[str(i)]>0 for i in range(4))
    result=dict(pass_=True,records=rows,statuses=counts,all_updates_exact_center_and_PSD_certified=True,all_empty_exactly_certified=True,all_supports_exactly_certified=True,all_fallbacks_keep_original_bytes=True,input_sha256=sha(args.input),elapsed_s=time.monotonic()-start,zero_mathematical_tolerance=True,not_source_or_window_qualified=True,H_s=0,landing_success=None)
    with args.output.open('x')as f:json.dump(result,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps(result),flush=True)


if __name__=='__main__':main()

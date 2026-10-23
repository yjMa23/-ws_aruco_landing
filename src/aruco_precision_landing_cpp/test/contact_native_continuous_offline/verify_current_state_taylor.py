"""Independent exact rational whole-cell Taylor identities, without native math."""
import argparse,hashlib,json,math,os
from fractions import Fraction as F
from pathlib import Path

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def add(a,b):return a[0]+b[0],a[1]+b[1]
def mul(a,b):
    values=[x*y for x in a for y in b];return min(values),max(values)
def scale(a,k):return mul(a,(k,k))
def square(a):return (F(0)if a[0]<=0<=a[1]else min(x*x for x in a),max(x*x for x in a))
def poly(c,d,h):
    if d==0:return add(add(c[0],mul(h,c[1])),scale(mul(square(h),c[2]),F(1,2)))
    if d==1:return add(c[1],mul(h,c[2]))
    return c[2]
def contain(stored,exact):
    assert stored[0]<=exact[0]<=exact[1]<=stored[1],(stored,exact)
    return max(exact[0]-stored[0],stored[1]-exact[1])
def main():
    p=argparse.ArgumentParser();p.add_argument('--run',type=Path,required=True);r=p.parse_args().run.resolve();root=r.parents[1]
    protocol=json.loads((r/'independent_protocol_before_execution.json').read_text())
    for name,h in protocol['sha256'].items():assert sha(root/name)==h,name
    wrapper=json.loads((r/'kernel_native_wrapper.json').read_text());assert wrapper['native_exit']==0 and sha(r/'kernel_raw.txt')==wrapper['raw_sha256']
    count=corners=0;maximum=F(0)
    with(r/'kernel_raw.txt').open()as source:
        for line in source:
            tokens=line.split();assert len(tokens)==18 and int(tokens[0])==count;d=int(tokens[1]);assert d in [0,1,2]
            values=list(map(float,tokens[2:]));assert all(map(math.isfinite,values));J,hlo,hhi,*tail=map(F,values);assert J>=0 and hlo<=hhi
            bounds=[tuple(tail[2*j:2*j+2])for j in range(3)];mean=tail[6:9];stored_value=tail[9:11];stored_error=tail[11:13];h=(hlo,hhi)
            for b,m in zip(bounds,mean):assert b[0]<=b[1]and F(float(b[0])/2.+float(b[1])/2.)==m
            centered=[(a-m,b-m)for (a,b),m in zip(bounds,mean)];reference=poly([(m,m)for m in mean],d,h);error=poly(centered,d,h)
            radius=J*max(map(abs,h))**(3-d)/math.factorial(3-d);error=add(error,(-radius,radius))
            maximum=max(maximum,contain(tuple(stored_value),reference),contain(tuple(stored_error),error));assert maximum<F(1e-9)
            # 独立三次真函数达到正/负三阶界，所有初态角点与时差端点均须包含。
            for corner in range(8):
                c=[(b[(corner>>j)&1]-mean[j],)*2 for j,b in enumerate(bounds)]
                for t in h:
                    for sign in [-1,1]:
                        exact=poly(c,d,(t,t))[0]+sign*J*t**(3-d)/math.factorial(3-d)
                        assert stored_error[0]<=exact<=stored_error[1];corners+=1
            count+=1
    assert count==288
    report=dict(pass_math=True,records=count,whole_cell_reference_and_error_identities=2*count,cubic_corner_endpoint_checks=corners,maximum_outward_excess=float(maximum),GT_read=False,scalar_kernel_only_not_full_source_or_controller_gate=True)
    with(r/'kernel_independent_report.json').open('x')as f:json.dump(report,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
    print(json.dumps(report),flush=True)
if __name__=='__main__':main()

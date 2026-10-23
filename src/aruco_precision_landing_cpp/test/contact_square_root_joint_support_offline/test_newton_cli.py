"""Synthetic process boundary checks; never reads the real failure snapshot."""
import argparse
from fractions import Fraction as F
import json
from pathlib import Path
import subprocess
import verify_newton as reader


def run(binary):
    def mat(rows,columns,values):return dict(rows=rows,columns=columns,values=values)
    r=dict(record='recorded_affine_input',G=mat(4,2,[1.,0.,-1.,0.,0.,1.,0.,-1.]),
        s=mat(4,1,[1.]*4),w=mat(4,1,[1.]*4),rp=mat(4,1,[.3]*4),rd=mat(2,1,[.2]*2))
    literal=json.dumps(r)+'\n'
    def call(data,mode='--recorded-affine',stdout=subprocess.PIPE):
        return subprocess.run([str(binary),mode],input=data.encode(),stdout=stdout,stderr=subprocess.PIPE,timeout=5)
    good=call(literal);assert good.returncode==0,good.stderr
    out=json.loads(good.stdout);g=[[F(x)for x in r['G']['values'][i*2:(i+1)*2]]for i in range(4)]
    vectors=[list(map(F,r[k]['values']))for k in('s','w','rp','rd')]+[list(map(F,out[k]))for k in('rc','dx','ds','dw')]
    assert reader.check(g,*vectors)['pass_newton']
    for data in('',literal+literal,'{}\n',literal.replace('"rows": 4','"rows": 4000'),literal.replace('"values": [1.0, 1.0, 1.0, 1.0]','"values": [0.0, 1.0, 1.0, 1.0]')):
        bad=call(data);assert bad.returncode==2 and not bad.stdout,(data,bad)
    assert call(literal,'--unsupported').returncode==2
    with open('/dev/full','wb',buffering=0)as full:assert call(literal,stdout=full).returncode==2
    return dict(pass_synthetic_process_boundary=True,cases=8,real_snapshot_read=False)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--binary',type=Path,required=True);a=p.parse_args();print(json.dumps(run(a.binary.resolve())))

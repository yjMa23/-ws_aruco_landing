"""Fixed40 delivered matrices, six original future directions plus one phase each."""
import argparse,hashlib,json,lzma,os,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_retained_halfspace_offline'))
from retained_halfspace import future_direction


def load(path):
    with(lzma.open(path,'rt')if path.suffix=='.xz'else path.open())as f:return json.load(f)
def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for name,digest in load(r/'input_protocol_before_execution.json')['sha256'].items():assert sha(root/name)==digest,name
    original=root/'build/contact_support_realizability_20261019';records=load(original/'records.json.xz')['records'];assert len(records)==40;matrices=[];queries=[]
    for identity,record in enumerate(records):
        assert record['status']=='EXACT_FEASIBLE_OUTER_POINT';p=root/'build/contact_retained_halfspace_20261019/cases'/record['case']/'axis2.json.xz';assert sha(p)==record['source_axis_sha256'];leaf=load(p)['nodes'][record['leaf_index']];assert leaf['interval']==record['spec']['interval'];matrices.append({'identity':identity,'case':record['case'],'original_sign':record['sign'],'leaf_index':record['leaf_index'],'A':record['A'],'b':record['b'],'strict_fraction_witness':record['point'],'strict_interior':record['interior'],'phase_reference':record['interior_phase']})
        for k,tau in enumerate([.05,.25,1.]):
            q,pad=future_direction(record['spec'],record['origin'],tau)
            for sign in [-1.,1.]:queries.append({'id':len(queries),'matrix':identity,'phase':False,'objective':(sign*q).tolist(),'tau':tau,'sign':sign,'offset':record['spec']['offset'],'future_pad':pad,'old_value_limit':leaf['support'][k]['lower'if sign<0 else'upper']})
        queries.append({'id':len(queries),'matrix':identity,'phase':True,'objective':[],'phase_reference':record['interior_phase']})
    assert len(queries)==280
    with lzma.open(r/'fixtures.json.xz','xt',preset=1)as f:json.dump({'matrices':matrices,'queries':queries,'GT_read':False,'original_delivered40_only':True},f,separators=(',',':'),allow_nan=False);f.write('\n')
    with lzma.open(r/'fixtures.txt.xz','xt',preset=1)as f:
        f.write(str(len(queries))+'\n')
        for query in queries:
            matrix=matrices[query['matrix']];n=len(matrix['A'][0]);m=len(matrix['b']);f.write(f"{query['id']} {n} {m} {int(query['phase'])}\n");values=[x for row in matrix['A']for x in row]+matrix['b']+query['objective'];f.write(' '.join(format(v,'.17g')for v in values)+'\n')
    for name in ['fixtures.json.xz','fixtures.txt.xz']:
        with(r/name).open('rb')as f:os.fsync(f.fileno())


if __name__=='__main__':main()

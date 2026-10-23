"""Pin fixed40 original matrices/six certified seeds; create 201 dual-sign directions."""
import argparse,hashlib,json,lzma,os,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parents[1]/'contact_retained_halfspace_offline'))
from retained_halfspace import future_direction

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def main():
    parser=argparse.ArgumentParser();parser.add_argument('--run',required=True,type=Path);args=parser.parse_args();r=args.run.resolve();root=r.parents[1]
    for name,h in load(r/'protocol_before_code.json')['sha256'].items():assert sha(root/name)==h,name
    native=root/'build/contact_native_support_20261019';data=load(native/'fixtures.json.xz');results=[json.loads(line)for line in(native/'fixed280_actual.log').read_text().splitlines()];records=load(root/'build/contact_support_realizability_20261019/records.json.xz')['records'];assert len(records)==len(data['matrices'])==40;matrices=[];queries=[]
    for identity,(matrix,record)in enumerate(zip(data['matrices'],records)):
        assert matrix['A']==record['A']and matrix['b']==record['b'];seeds=[]
        for query,result in zip(data['queries'],results):
            if query['matrix']==identity and not query['phase']:
                assert query['id']==result['id']and result['valid']and result['status']==0;seeds.append([max(0.,v)for v in result['dual']])
        assert len(seeds)==6;matrices.append({**matrix,'seeds':seeds,'source_spec':record['spec'],'origin':record['origin']})
        for index in range(201):
            tau=float(index/200);direction,pad=future_direction(record['spec'],record['origin'],tau)
            for sign in [-1.,1.]:queries.append({'id':len(queries),'matrix':identity,'local':index*2+int(sign>0),'tau':tau,'sign':sign,'objective':(sign*direction).tolist(),'future_pad':pad,'offset':record['spec']['offset']})
    assert len(queries)==16080
    with lzma.open(r/'fixtures.json.xz','xt',preset=1)as f:json.dump({'matrices':matrices,'queries':queries,'GT_read':False,'seed_count_fixed':6},f,separators=(',',':'),allow_nan=False);f.write('\n')
    with lzma.open(r/'fixtures.txt.xz','xt',preset=1)as f:
        f.write('40\n')
        for identity,matrix in enumerate(matrices):
            n=len(matrix['A'][0]);m=len(matrix['b']);f.write(f'{identity} {n} {m} 6 402\n');values=[v for row in matrix['A']for v in row]+matrix['b']+[v for seed in matrix['seeds']for v in seed];f.write(' '.join(format(v,'.17g')for v in values)+'\n')
            for q in queries[identity*402:(identity+1)*402]:f.write(str(q['local'])+' '+' '.join(format(v,'.17g')for v in q['objective'])+'\n')
    for name in ['fixtures.json.xz','fixtures.txt.xz']:
        with(r/name).open('rb')as f:os.fsync(f.fileno())
if __name__=='__main__':main()

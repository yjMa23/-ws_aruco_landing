import hashlib,json,lzma,os
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def save(p,d):
    with p.open('x')as f:json.dump(d,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def non_time(x):
    if isinstance(x,dict):return {k:non_time(v)for k,v in x.items()if not k.endswith('_s')}
    if isinstance(x,list):return list(map(non_time,x))
    return x

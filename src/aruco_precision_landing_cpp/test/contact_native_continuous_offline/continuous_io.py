"""Literal records and directed Fraction conversion; no estimator or GT access."""
import hashlib,json,lzma,math,os
from fractions import Fraction as F

def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def load(p):
    with(lzma.open(p,'rt')if p.suffix=='.xz'else p.open())as f:return json.load(f)
def save(p,value):
    with p.open('x')as f:json.dump(value,f,indent=2,allow_nan=False);f.write('\n');f.flush();os.fsync(f.fileno())
def directed(value,sign):
    exact=F(value);out=float(exact)
    if not math.isfinite(out):raise ValueError('finite representable input required')
    if(sign>0 and F(out)<exact)or(sign<0 and F(out)>exact):out=math.nextafter(out,math.inf if sign>0 else-math.inf)
    return out
def tokens(row):
    return [row['id']]+[v for axis in row['anchor']for order in axis for pair in order for v in pair]+[v for axis in row['cap']for v in axis]+row['rate']

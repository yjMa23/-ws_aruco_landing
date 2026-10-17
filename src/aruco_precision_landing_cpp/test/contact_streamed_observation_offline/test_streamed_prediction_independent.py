"""Compare every rebuilt coarse field against the unchanged authenticated original CSV."""
import argparse,csv,hashlib,itertools,json,math
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--reference',type=Path,required=True);p.add_argument('--actual',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
rows=values=0;maximum=0.
with a.reference.open()as left,a.actual.open()as right:
    old=csv.reader(left);new=csv.reader(right);header=next(old);assert header==next(new)and len(header)==31
    for x,y in itertools.zip_longest(old,new):
        assert x is not None and y is not None and len(x)==len(y)==31
        assert x[:3]==y[:3]
        for old_value,new_value in zip(x[3:],y[3:]):
            v,w=float(old_value),float(new_value);assert math.isfinite(v)and math.isfinite(w)
            maximum=max(maximum,abs(v-w));values+=1;assert v==w,(rows,old_value,new_value)
        rows+=1
assert rows>3005
result=dict(pass_=True,rows=rows,numeric_values=values,maximum_difference=maximum,all_values_float_identical=True,reference_sha256=hashlib.sha256(a.reference.read_bytes()).hexdigest(),actual_sha256=hashlib.sha256(a.actual.read_bytes()).hexdigest(),whole_file_byte_identical=a.reference.read_bytes()==a.actual.read_bytes(),scope='Original five development inputs; not a new statistical or controller test')
with a.output.open('x')as f:json.dump(result,f,indent=2);f.write('\n')
print(json.dumps(result))

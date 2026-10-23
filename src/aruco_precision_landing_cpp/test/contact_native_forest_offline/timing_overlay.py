"""Lossless lexical timing overlays; SHA confirms the exact original XZ bytes."""
import argparse,hashlib,json,lzma,os,re
from pathlib import Path
TOKEN=re.compile(rb'("[^"\n]+_s":)(-?[0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?)')
def sha(p):
    h=hashlib.sha256()
    with p.open('rb')as f:
        for b in iter(lambda:f.read(1048576),b''):h.update(b)
    return h.hexdigest()
def save(p,d):
    with p.open('x')as f:json.dump(d,f,indent=2);f.write('\n');f.flush();os.fsync(f.fileno())
def encode(base,cold,overlay):
    rows=tokens=0
    with lzma.open(base,'rb')as a,lzma.open(cold,'rb')as b,lzma.open(overlay,'xb',preset=1)as patch:
        for first in a:
            second=b.readline();assert second and TOKEN.sub(rb'\1#',first)==TOKEN.sub(rb'\1#',second),'non-time bytes differ'
            old=list(TOKEN.finditer(first));new=list(TOKEN.finditer(second));assert len(old)==len(new);patch.write(b' '.join(m[2]for m in new)+b'\n');rows+=1;tokens+=len(new)
        assert not b.readline()
    with overlay.open('rb')as f:os.fsync(f.fileno())
    return {'base_sha256':sha(base),'cold_sha256':sha(cold),'cold_bytes':cold.stat().st_size,'overlay_sha256':sha(overlay),'overlay_bytes':overlay.stat().st_size,'records':rows,'tokens':tokens}
def restore(base,overlay,target,expected):
    with lzma.open(base,'rb')as source,lzma.open(overlay,'rb')as patch,target.open('xb')as output:
        compressor=lzma.LZMACompressor(preset=1)
        for line in source:
            row=patch.readline();assert row.endswith(b'\n');values=iter(row.rstrip(b'\n').split())
            def replace(m):return m[1]+next(values)
            result=TOKEN.sub(replace,line);assert next(values,None)is None;output.write(compressor.compress(result))
        assert not patch.readline();output.write(compressor.flush());output.flush();os.fsync(output.fileno())
    assert sha(target)==expected,'reconstructed XZ bytes differ'
def main():
    p=argparse.ArgumentParser();p.add_argument('--base',required=True,type=Path);p.add_argument('--overlay',required=True,type=Path);p.add_argument('--output',required=True,type=Path);p.add_argument('--sha256',required=True);a=p.parse_args();restore(a.base,a.overlay,a.output,a.sha256);print('EXACT_COLD_XZ_RESTORED',a.output,flush=True)
if __name__=='__main__':main()

"""Only unpack the retained full-P unit fixture; never launch a source or solver."""
import hashlib
import lzma
from pathlib import Path
import sys
p=Path(sys.argv[1]);out=Path(sys.argv[2]);data=p.read_bytes()
if hashlib.sha256(data).hexdigest()!='9f7dfd2dd67cd0bc51a7e9f02c95c14a2cad64797dfb95665ba6d4950af3966e':raise ValueError('retained fixture SHA')
decoded=lzma.decompress(data)
if out.exists():
    if out.read_bytes()!=decoded:raise ValueError('existing fixture differs')
else:out.write_bytes(decoded)

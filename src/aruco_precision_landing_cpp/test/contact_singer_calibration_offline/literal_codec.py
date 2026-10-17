"""Lossless literal case archive: integer XOR-20, byte transpose, LZMA; no float reconstruction."""
from pathlib import Path
import hashlib,io,json,lzma,os,struct,tarfile
import numpy as np
MAGIC=b'SJCLZ001';MAX_TAR=64*1048576

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def encode_bytes(raw):
 if len(raw)%8 or len(raw)>MAX_TAR:raise ValueError('tar length/domain')
 words=np.frombuffer(raw,dtype='<u8');delta=words.copy();delta[20:]=words[20:]^words[:-20];shuffled=delta.view(np.uint8).reshape(-1,8).T.copy().tobytes();return MAGIC+struct.pack('<Q',len(raw))+hashlib.sha256(raw).digest()+lzma.compress(shuffled,preset=3)

def decode_bytes(encoded):
 if len(encoded)<48 or encoded[:8]!=MAGIC:raise ValueError('codec magic/header')
 n=struct.unpack('<Q',encoded[8:16])[0]
 if n%8 or n>MAX_TAR:raise ValueError('codec size')
 decoder=lzma.LZMADecompressor();data=decoder.decompress(encoded[48:],max_length=n+1)
 if len(data)!=n or not decoder.eof or decoder.unused_data:raise ValueError('codec length/trailing data')
 words=np.frombuffer(data,dtype=np.uint8).reshape(8,-1).T.copy().reshape(-1).view('<u8');offset=20
 while offset<len(words):words[offset:]=words[offset:]^words[:-offset];offset*=2
 raw=words.tobytes()
 if hashlib.sha256(raw).digest()!=encoded[16:48]:raise ValueError('codec checksum')
 return raw

def pack_case(case,archive):
 case=Path(case);archive=Path(archive);rows=[]
 for path in sorted(case.rglob('*')):
  if path.is_symlink():raise ValueError('symlink in literal case')
  if path.is_file():rows.append(dict(name=str(path.relative_to(case)),bytes=path.stat().st_size,sha256=sha(path),mode=path.stat().st_mode&0o777))
 if not rows:raise ValueError('empty case')
 memory=io.BytesIO()
 with tarfile.open(fileobj=memory,mode='w',format=tarfile.PAX_FORMAT,dereference=True)as tar:
  for row in rows:tar.add(case/row['name'],arcname=row['name'],recursive=False)
 raw=memory.getvalue();encoded=encode_bytes(raw);archive.parent.mkdir(parents=True,exist_ok=True)
 with archive.open('xb')as out:out.write(encoded);out.flush();os.fsync(out.fileno())
 if archive.read_bytes()!=encoded:raise ValueError('durable archive reread')
 fd=os.open(archive.parent,os.O_RDONLY|os.O_DIRECTORY);os.fsync(fd);os.close(fd)
 return dict(path=str(archive.resolve()),bytes=len(encoded),sha256=sha(archive),raw_tar_sha256=hashlib.sha256(raw).hexdigest(),raw_tar_bytes=len(raw),rows=rows)

def restore_case(archive,output,expected=None):
 archive=Path(archive);output=Path(output)
 if output.exists():raise ValueError('restore target exists')
 if expected and sha(archive)!=expected['sha256']:raise ValueError('archive sha')
 raw=decode_bytes(archive.read_bytes());members=[];seen=set();output.mkdir(parents=True)
 with tarfile.open(fileobj=io.BytesIO(raw),mode='r:')as tar:
  for member in tar:
   path=Path(member.name)
   if not member.isfile()or path.is_absolute()or '..'in path.parts or member.name in seen:raise ValueError('unsafe/nonliteral member')
   seen.add(member.name);dest=output/path;dest.parent.mkdir(parents=True,exist_ok=True)
   with tar.extractfile(member)as inp,dest.open('xb')as out:out.write(inp.read());os.fchmod(out.fileno(),member.mode&0o777);out.flush();os.fsync(out.fileno())
   members.append(dict(name=member.name,bytes=dest.stat().st_size,sha256=sha(dest),mode=dest.stat().st_mode&0o777))
 if expected and members!=expected['rows']:raise ValueError('full literal member mismatch')
 return dict(pass_=True,files=len(members),all_full_files_actually_written_fsynced_reread=True,full_episode_simultaneously_restored=True,archive_sha256=sha(archive),raw_tar_sha256=hashlib.sha256(raw).hexdigest())

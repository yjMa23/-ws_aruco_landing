from pathlib import Path
import hashlib,io,json,lzma,os,struct,tarfile,tempfile,unittest
import numpy as np
from literal_codec import encode_bytes,decode_bytes,pack_case,restore_case,MAGIC
class LiteralCodecTests(unittest.TestCase):
 def test_integer_roundtrip_boundaries(self):
  rng=np.random.RandomState(19)
  for n in [0,1,19,20,21,39,40,41,320,131072]:
   raw=rng.bytes(n*8);self.assertEqual(decode_bytes(encode_bytes(raw)),raw)
 def test_truncated_corrupted_and_extra_data_rejected(self):
  encoded=encode_bytes(np.arange(300,dtype='<u8').tobytes())
  for candidate in [encoded[:7],encoded[:-3],encoded+b'extra',b'badmagic'+encoded[8:],encoded[:16]+bytes(32)+encoded[48:]]:
   with self.assertRaises(ValueError):decode_bytes(candidate)
  with self.assertRaises(ValueError):encode_bytes(b'unalign')
  with self.assertRaises(ValueError):decode_bytes(MAGIC+struct.pack('<Q',2**40)+bytes(32))
 def test_literal_case_and_actual_disk_restore(self):
  with tempfile.TemporaryDirectory()as d:
   d=Path(d);case=d/'case';case.mkdir();(case/'one').write_bytes(b'hello');(case/'nested').mkdir();(case/'nested/two').write_bytes(bytes(range(256))*1000);q=pack_case(case,d/'case.sjc');proof=restore_case(d/'case.sjc',d/'restored',q);self.assertTrue(proof['all_full_files_actually_written_fsynced_reread']);self.assertEqual((case/'nested/two').read_bytes(),(d/'restored/nested/two').read_bytes())
 def test_path_and_link_attack_rejected(self):
  for name,kind in [('../escape',tarfile.REGTYPE),('/absolute',tarfile.REGTYPE),('symbolic',tarfile.SYMTYPE)]:
   with tempfile.TemporaryDirectory()as d:
    d=Path(d);m=io.BytesIO()
    with tarfile.open(fileobj=m,mode='w')as tar:
     t=tarfile.TarInfo(name);t.type=kind;t.size=0;tar.addfile(t)
    archive=d/'bad.sjc';archive.write_bytes(encode_bytes(m.getvalue()))
    with self.assertRaises(ValueError):restore_case(archive,d/'restore')
if __name__=='__main__':unittest.main()

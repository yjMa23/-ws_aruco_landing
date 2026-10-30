"""无损保存只改变编码，所有字节和异常仍可核验。"""
import gzip
import hashlib
import json
import math
from pathlib import Path
import tempfile
import unittest

import proof_io


class ProofStorageTest(unittest.TestCase):
    def test_plain_and_gzip_restore_identical_canonical_bytes(self):
        value = dict(interval=['-0x1', '0x2', '0x3', '0x4'], integer=2**130,
                     floats=[-0., math.nextafter(1., 2.)], text='完整证明', payload=[{'r': [1, 2]}]*30)
        with tempfile.TemporaryDirectory(dir='/home/j') as directory:
            root = Path(directory); plain = root/'proof.json'; first = root/'proof.json.gz'; second = root/'copy.json.gz'
            for path in [plain, first, second]:
                member = proof_io.write_json(path, value)
                self.assertEqual(member['sha256'], hashlib.sha256(path.read_bytes()).hexdigest())
                self.assertEqual(member['bytes'], path.stat().st_size)
                self.assertEqual(proof_io.read_json(path), value)
            self.assertEqual(gzip.decompress(first.read_bytes()), plain.read_bytes())
            self.assertEqual(first.read_bytes(), second.read_bytes())
            self.assertEqual(math.copysign(1., proof_io.read_json(first)['floats'][0]), -1.)

    def test_existing_file_is_preserved(self):
        with tempfile.TemporaryDirectory(dir='/home/j') as directory:
            path = Path(directory)/'proof.json.gz'; path.write_bytes(b'old FAIL')
            with self.assertRaises(FileExistsError): proof_io.write_json(path, {'passed': True})
            self.assertEqual(path.read_bytes(), b'old FAIL')

    def test_corrupt_and_truncated_compressed_proofs_reject(self):
        with tempfile.TemporaryDirectory(dir='/home/j') as directory:
            path = Path(directory)/'proof.json.gz'
            for data in [b'not gzip', gzip.compress(b'{"complete":true}')[:-5]]:
                path.write_bytes(data)
                with self.assertRaises(OSError): proof_io.read_json(path)

    def test_nonfinite_write_leaves_no_usable_proof(self):
        with tempfile.TemporaryDirectory(dir='/home/j') as directory:
            path = Path(directory)/'proof.json.gz'
            with self.assertRaises(ValueError): proof_io.write_json(path, {'number': float('nan')})
            with self.assertRaises((OSError, json.JSONDecodeError)): proof_io.read_json(path)


if __name__ == '__main__': unittest.main()

"""Bit-exact optimized result against a frozen synthetic reference, no real rerun."""
from copy import deepcopy
import hashlib
import json
import lzma
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from identity import canonical, compare
from reuse_census import census
from test_readers import toy
from verify import verify
from wire import frames


class Identity(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        folder = Path(__file__).with_name('fixtures'); contract = json.loads((folder/'reference_synthetic_contract.json').read_bytes())
        data = toy(); encoded = json.dumps(data, separators=(',', ':')).encode()
        if hashlib.sha256(encoded).hexdigest() != contract['input_sha256']:
            raise ValueError('SYNTHETIC_INPUT_CHANGED')
        with lzma.open(folder/'reference_synthetic.cbor.xz', 'rb') as f:
            reference = f.read()
        if hashlib.sha256(reference).hexdigest() != contract['raw_sha256']:
            raise ValueError('FROZEN_SYNTHETIC_REFERENCE_CHANGED')
        with tempfile.TemporaryDirectory() as temp:
            inputs = Path(temp)/'input.json'; inputs.write_bytes(encoded)
            result = subprocess.run([os.environ['ROW_CONE_PROBE'], str(inputs)], capture_output=True, check=True)
        cls.old, cls.new = frames(reference), frames(result.stdout); cls.census = census(data, cls.old)
        verify(data, cls.new)

    def test_same_math_and_exact_dag_counts(self):
        result = compare(self.old, self.new, self.census)
        self.assertTrue(result['pass_bit_identity']); self.assertGreater(result['trial_reuses'], 0)

    def test_float_bits_and_types_are_not_masked(self):
        self.assertNotEqual(canonical(dict(value=-0.)), canonical(dict(value=0.)))
        self.assertNotEqual(canonical(dict(value=False)), canonical(dict(value=0)))

    def test_mathematical_difference_rejected(self):
        bad = deepcopy(self.new); bad[0]['proofs'][0]['upper'] += 1e-12
        with self.assertRaises(ValueError):
            compare(self.old, bad, self.census)


if __name__ == '__main__':
    unittest.main()

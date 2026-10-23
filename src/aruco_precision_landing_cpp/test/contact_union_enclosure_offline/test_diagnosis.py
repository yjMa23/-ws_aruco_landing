"""Singleton roots use original leaf bounds; aggregation is separately diagnosed."""
from fractions import Fraction as F
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest
from test_readers import toy, enclosure
from verify_union import verify
from wire import frames


class Diagnosis(unittest.TestCase):
    def run_diagnosis(self, data):
        with tempfile.TemporaryDirectory() as temp:
            folder = Path(temp); path = folder/'input.json'; path.write_text(json.dumps(data))
            raw = subprocess.run([os.environ['UNION_PROBE'], str(path)], capture_output=True, check=True).stdout
            (folder/'raw.cbor').write_bytes(raw); report = verify(data, frames(raw))
            report.update(input_sha256=hashlib.sha256(path.read_bytes()).hexdigest(), raw_sha256=hashlib.sha256(raw).hexdigest())
            (folder/'qualified.json').write_text(json.dumps(report))
            command = [sys.executable, str(Path(__file__).with_name('diagnose_relaxation.py'))]
            for key, name in (('input', 'input.json'), ('raw', 'raw.cbor'), ('qualified', 'qualified.json'), ('output', 'result.json')):
                command.extend(['--'+key, str(folder/name)])
            result = subprocess.run(command, capture_output=True)
            self.assertEqual(result.returncode, 0, result.stderr.decode())
            return json.loads((folder/'result.json').read_bytes())

    def test_singleton_root_not_block(self):
        data = toy(); data['models'] = data['models'][:1]; data['groups'] = data['groups'][:1]
        data['groups'][0]['queries'] = data['groups'][0]['queries'][:1]
        q = data['groups'][0]['queries'][0]; q['original_upper'] = float(sum(map(F, q['q'])))+1e-12
        report = self.run_diagnosis(data)
        self.assertEqual(report['roots'], 1); self.assertEqual(report['obstructions'], 0)

    def test_direction_constant_correlation_floor(self):
        data = toy()
        for group in data['groups']:
            for j, q in enumerate(group['queries']):
                if j == 1:
                    q['q'] = [2*x for x in q['q']]; q['dual'] = [2*x for x in q['dual']]
                    constant = -sum(map(F, map(abs, q['q'])), F(0))/2
                else:
                    constant = F(0)
                low = sum(map(F, map(abs, q['q'])), F(0))+constant
                q.update(constant_exact=str(constant), constant_interval=enclosure(constant), lower_interval=enclosure(low), original_upper=float(low)+1e-12)
        report = self.run_diagnosis(data)
        self.assertGreater(report['obstructions'], 0)


if __name__ == '__main__':
    unittest.main()

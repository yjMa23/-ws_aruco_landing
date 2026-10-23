"""The complete reader keeps both valid and invalid query records."""
import copy
import json
import lzma
from pathlib import Path
import tempfile
import unittest
import verify_all as reader


class CompleteReader(unittest.TestCase):
    def test_worker_keeps_failed_certificate(self):
        reader.initialize([dict(columns=2, a=[], b=[])])
        record = dict(id=0, matrix=0, q=[1., 0.],
                      result=dict(valid=True, status=0, primal=[1., 0.], dual=[], bound=1.))
        self.assertTrue(reader.check(record)['pass'])
        bad = copy.deepcopy(record)
        bad.update(id=1)
        bad['result']['bound'] = 0.
        proof = reader.check(bad)
        self.assertFalse(proof['pass'])
        self.assertEqual(proof['id'], 1)
        self.assertEqual(proof['error_type'], 'ValueError')

    def test_order_failure_cannot_be_hidden_as_missing_sample(self):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)/'bad.jsonl.xz'
            with lzma.open(path, 'wt') as stream:
                stream.write(json.dumps(dict(id=1))+'\n')
            with self.assertRaises(ValueError):
                list(reader.records(path))


if __name__ == '__main__':
    unittest.main()

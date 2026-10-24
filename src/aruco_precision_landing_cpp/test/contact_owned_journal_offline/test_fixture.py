"""Small actual failure: representation identity cannot refresh stale source."""
import hashlib
import importlib.util
import json
import lzma
from pathlib import Path
import unittest

s=importlib.util.spec_from_file_location('journal_fixture_clock',Path(__file__).resolve().parent.parent/'contact_owned_source_offline/run.py')
clock=importlib.util.module_from_spec(s);s.loader.exec_module(clock)

class Actual(unittest.TestCase):
    def setUp(self):
        p=Path(__file__).parent/'fixtures/lossless_but_late.json.xz'
        self.assertEqual(hashlib.sha256(p.read_bytes()).hexdigest(),'dd9afd9daea56913635e3bc0473974d0a8b6ee914d351eda67ec55ea8d457144')
        self.data=json.loads(lzma.decompress(p.read_bytes()))

    def test_six_partitions_are_insufficient_and_no_command_is_adopted(self):
        pub=self.data['publication193'];cohort={tuple(o['key']):o['frame'] for o in self.data['owners'] if o['receipt']['taken_ns']<=pub['prepared_ns']}
        self.assertEqual(len(cohort),6);self.assertFalse(clock.ready(cohort,pub['scheduled_ns'],pub['prepared_ns']))
        self.assertFalse(pub['frontier_complete']);self.assertFalse(pub['command_adopted'])

    def test_all_model_hashes_arrive_after_validity_deadline(self):
        cohort={tuple(o['key']):o['frame'] for o in self.data['owners']};self.assertEqual(sum(len(v['models']) for v in cohort.values()),275)
        now=max(o['receipt']['decoded_ns'] for o in self.data['owners']);self.assertFalse(clock.ready(cohort,self.data['publication193']['scheduled_ns'],now))

if __name__=='__main__':unittest.main()

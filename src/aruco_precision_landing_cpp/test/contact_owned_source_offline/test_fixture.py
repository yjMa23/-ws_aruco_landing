"""Small actual deadline failure remains a refusal, not an unavailable model proof."""
import hashlib
import json
import lzma
from pathlib import Path
import unittest
import run

class ActualFailure(unittest.TestCase):
    def setUp(self):
        path=Path(__file__).parent/'fixtures/current_deadline_failure.json.xz'
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(),'4d31b74b0a9f499d0a1b428df27e74beeb210df83bfc1662acb76081346ab4f3')
        self.data=json.loads(lzma.decompress(path.read_bytes()))

    def test_only_three_current_partitions_at_actual_cutoff(self):
        pub=self.data['publication193'];current={tuple(o['key']):o['frame'] for o in self.data['owners'] if o['receipt']['taken_ns']<=pub['prepared_ns']}
        self.assertEqual(len(current),3)
        self.assertFalse(run.ready(current,pub['scheduled_ns'],pub['prepared_ns']))
        self.assertFalse(pub['frontier_complete'])
        self.assertFalse(pub['command_adopted'])

    def test_late_full_population_does_not_refresh_observation(self):
        owners=self.data['owners'];cohort={tuple(o['key']):o['frame'] for o in owners}
        self.assertEqual(sum(len(o['frame']['models']) for o in owners),275)
        latest=max(o['receipt']['decoded_ns'] for o in owners)
        self.assertFalse(run.ready(cohort,self.data['publication193']['scheduled_ns'],latest))

    def test_valid_partial_math_cannot_be_adopted_as_global_source(self):
        for o in self.data['owners']:
            self.assertTrue(o['frame']['value']['owner_complete'])
            self.assertFalse(o['frame']['value']['complete'])
            self.assertFalse(o['frame']['source_gate_pass'])
        self.assertFalse(self.data['clock193']['full193_gate'])

if __name__=='__main__':unittest.main()

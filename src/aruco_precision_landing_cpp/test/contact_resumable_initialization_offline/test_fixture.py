"""Real completed initialization is still a stale snapshot with pending observations."""
from copy import deepcopy
import json
import lzma
from pathlib import Path
import unittest
from clocks import clock_sample


class ActualSnapshot(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.data = json.loads(lzma.decompress((Path(__file__).parent/'fixtures/stale_snapshot_at_completion.json.xz').read_bytes()))

    def test_complete_cycle_fits50ms_without_implying_source_ready(self):
        f = self.data; sample = clock_sample(f['start'], f['frame'], f['publication']['received_complete_ns'])
        self.assertFalse(sample['observation_miss']); self.assertTrue(f['frame']['all_snapshot_initialized'])
        self.assertFalse(f['frame']['source_gate_pass']); self.assertFalse(f['frame']['adoptable'])

    def test_snapshot_age_and_pending_observations_are_retained(self):
        f = self.data; age = f['publication']['received_complete_ns']-(f['clock_start_ns']+100*50_000_000)
        self.assertGreater(age, 2_000_000_000); self.assertEqual(f['frame']['snapshot_observed'], 1005.)
        self.assertTrue(all(a > b for a, b in zip(f['frame']['received_history_sizes'], f['frame']['snapshot_history_sizes'])))
        self.assertEqual(f['frame']['reason'], 'SNAPSHOT_INITIALIZED_NOT_CAUGHT_UP')

    def test_completed_snapshot_cannot_be_relabelled_adoptable(self):
        f = deepcopy(self.data); f['frame']['adoptable'] = True
        with self.assertRaises(ValueError):
            clock_sample(f['start'], f['frame'], f['publication']['received_complete_ns'])

    def test_same_real_input_and_raw_are_bound(self):
        f = self.data; self.assertEqual(f['raw_sha256'], 'ff6b118772e21dabee442328163e853f34ee30dbf34e6c90346a06d08f588ad9')
        self.assertEqual(f['input_sha256'], '4a9f07316917e728d48247c4dead48b594831e54376701f75885842c0cce37a8')
        self.assertEqual(f['original_input_packet']['frame']['id'], f['frame']['id']); self.assertTrue(f['seen_regression_only'])


if __name__ == '__main__':
    unittest.main()

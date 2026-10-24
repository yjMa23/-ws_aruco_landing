"""All timestamps retained; initialization and publisher delay cannot be hidden."""
from copy import deepcopy
import unittest
from clocks import clock_sample


def sample():
    start = dict(id=100, scheduled_ns=1_000_000_000, send_start_ns=1_001_000_000, receive_ns=1_002_000_000)
    frame = dict(**start, completed_ns=1_040_000_000, native_work_miss=False, source_gate_pass=False, adoptable=False,
                 full_offline_goal_pass=False, H_s=0, slice_steps=5, active_init_ns=35_000_000, max_step_ns=8_000_000)
    return start, frame, 1_041_000_000


class Clocks(unittest.TestCase):
    def reject(self, change):
        a, b, t = sample(); change(a, b)
        with self.assertRaises(ValueError):
            clock_sample(a, b, t)

    def test_complete_cycle_includes_input_and_output(self):
        r = clock_sample(*sample()); self.assertEqual(r['observation_to_publication_ns'], 41_000_000)
        self.assertEqual(r['send_to_publication_ns'], 40_000_000)

    def test_exact50ms_is_not_overdue(self):
        a, b, t = sample(); self.assertFalse(clock_sample(a, b, a['scheduled_ns']+50_000_000)['observation_miss'])

    def test_initialization_timeout_is_retained(self):
        a, b, t = sample(); r = clock_sample(a, b, a['scheduled_ns']+50_000_001)
        self.assertTrue(r['observation_miss']); self.assertTrue(r['all_initialization_and_slow_samples_retained'])

    def test_publisher_delay_cannot_reset_observation_clock(self):
        a, b, t = sample(); a['scheduled_ns'] -= 20_000_000; b['scheduled_ns'] = a['scheduled_ns']; b['native_work_miss'] = True
        r = clock_sample(a, b, t); self.assertTrue(r['observation_miss']); self.assertFalse(r['send_miss'])

    def test_changed_input_timestamp_rejected(self):
        self.reject(lambda a, b: b.update(send_start_ns=b['send_start_ns']+1))

    def test_clock_order_rejected(self):
        self.reject(lambda a, b: b.update(completed_ns=0))

    def test_boolean_clock_rejected(self):
        self.reject(lambda a, b: (a.update(scheduled_ns=False), b.update(scheduled_ns=False)))

    def test_nonfinite_clock_rejected(self):
        self.reject(lambda a, b: b.update(completed_ns=float('nan')))

    def test_snapshot_done_is_not_source_ready(self):
        self.reject(lambda a, b: b.update(source_gate_pass=True))

    def test_adoptable_always_false_for_initialization(self):
        self.reject(lambda a, b: b.update(adoptable=True))

    def test_false_native_deadline_flag_rejected(self):
        self.reject(lambda a, b: b.update(native_work_miss=True))

    def test_partial_step_timing_rejected(self):
        self.reject(lambda a, b: b.update(active_init_ns=b['max_step_ns']-1))


if __name__ == '__main__':
    unittest.main()

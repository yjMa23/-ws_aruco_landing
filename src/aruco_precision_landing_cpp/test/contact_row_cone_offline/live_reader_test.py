"""Real LP synthetic witnesses and independent damaged-raw rejection."""
from copy import deepcopy
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
from live_io import live_input, verify_live
from test_readers import toy
from wire import frames


class LiveReader(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory(); cls.original = toy()
        for g in cls.original['groups']:
            for q in g['queries']:
                q['oracle_source'] = {'kind': 'SYNTHETIC'}
        zero = deepcopy(cls.original['groups'][0]['queries'][0]); zero.update(q=[0., 0.], dual=[0.]*6)
        cls.original['groups'].insert(0, dict(axis=0, cohort='state_screen', context=[0, 'ZERO'], members=[0], queries=[zero]))
        cls.data = live_input(cls.original)
        path = Path(cls.temp.name)/'live.json'; path.write_text(json.dumps(cls.data))
        cls.raw = subprocess.run([os.environ['ROW_CONE_LIVE_PROBE'], str(path)], capture_output=True, check=True).stdout
        cls.records = frames(cls.raw); cls.report = verify_live(cls.original, cls.data, cls.records)

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def reject(self, mutate):
        data, records = deepcopy(self.data), deepcopy(self.records); mutate(data, records)
        with self.assertRaises((ValueError, KeyError, IndexError)):
            verify_live(self.original, data, records)

    def first(self, records):
        return next(x for x in records if x['record'] == 'discovery' and x['support']['native_called'])

    def test_complete_real_discoveries(self):
        self.assertTrue(self.report['pass_math']); self.assertGreater(self.report['real_native_lp_calls'], 0)
        self.assertTrue(self.report['old_oracle_not_in_producer'])

    def test_no_old_points_or_duals(self):
        for g in self.data['groups']:
            for q in g['queries']:
                self.assertFalse({'dual', 'point_exact', 'point_interval', 'oracle_admitted', 'oracle_source'} & set(q))

    def test_original_signed_zero_preserved(self):
        self.reject(lambda d, r: d['groups'][0]['queries'][0]['q'].__setitem__(1, -0.))

    def test_raw_negative_cannot_hide_behind_other_family(self):
        self.reject(lambda d, r: self.first(r)['support']['weights'].__setitem__(0, -1e-30))

    def test_status_and_timeout_cannot_admit(self):
        self.reject(lambda d, r: self.first(r)['support'].update(status=1))
        self.reject(lambda d, r: self.first(r)['support'].update(deadline=True))

    def test_mapping_bool_rejected(self):
        self.reject(lambda d, r: self.first(r)['support']['library_to_canonical'].__setitem__(0, False))

    def test_strict_point_not_replaced(self):
        self.reject(lambda d, r: self.first(r)['lower']['point'].__setitem__(0, 2.))

    def test_missing_discovery_and_wrong_group(self):
        self.reject(lambda d, r: r.pop(0))
        self.reject(lambda d, r: self.first(r).update(group=99))

    def test_actual_lp_count_retained(self):
        self.reject(lambda d, r: r[-1].update(new_lp_calls=0))

    def test_exact_point_enclosure_required(self):
        self.reject(lambda d, r: self.first(r)['point_interval'].__setitem__(0, [2., 2.]))

    def test_real_phase_is_verified(self):
        self.assertGreater(self.report['real_phase_calls'], 0)
        self.reject(lambda d, r: r[0]['phase']['certificate'].update(state=True))
        self.reject(lambda d, r: r[0]['phase']['primal'].__setitem__(0, 2.))

    def test_zero_is_not_nonempty_without_phase(self):
        self.reject(lambda d, r: r[0].update(phase_called=False, phase=None))
        self.reject(lambda d, r: r[0]['support'].update(status=0))

    def test_nonfinite_raw_rejected(self):
        self.reject(lambda d, r: self.first(r)['support']['primal'].__setitem__(0, float('nan')))

    def test_live_cost_gate_never_uses_old_450ms(self):
        from run_live import qualify_live
        report = dict(pass_math=True, models=275, groups=132, obligations=670, real_support_discoveries=100, math_ms=20.)
        self.assertTrue(qualify_live(report, 0, 0, 49., True)['pass_screen'])
        self.assertFalse(qualify_live(report, 0, 0, 51., True)['pass_screen'])
        self.assertFalse(qualify_live(report, 1, 0, 49., True)['pass_screen'])
        self.assertFalse(qualify_live(report, 0, 1, 49., True)['pass_screen'])
        self.assertFalse(qualify_live(dict(report, math_ms=26.), 0, 0, 49., True)['pass_screen'])
        self.assertFalse(qualify_live(dict(report, real_support_discoveries=135), 0, 0, 49., True)['pass_screen'])


if __name__ == '__main__':
    unittest.main()

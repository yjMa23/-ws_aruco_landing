"""Literal clock/query identity and strict raw integer admission types."""
from copy import deepcopy
import unittest
from reader import audit, lower
from live_io import live_input
from test_readers import toy
from test_reader import model, point


class IdentityGuards(unittest.TestCase):
    def test_original_signed_zero_cannot_be_changed(self):
        source = toy()
        for g in source['groups']:
            for q in g['queries']:
                q['oracle_source'] = dict(kind='SYNTHETIC')
        supplied = live_input(source); supplied['groups'][0]['queries'][0]['q'][1] = -0.
        with self.assertRaisesRegex(ValueError, 'ORIGINAL_INPUT_NO_PREPAID_ORACLE'):
            audit(source, supplied, [])

    def test_boolean_status_cannot_be_valid_phase(self):
        r = point(); r.update(phase_called=True, phase=dict(valid=True, status=False, iterations=0, primal=[0., 0., -.1]))
        with self.assertRaisesRegex(ValueError, 'ORIGINAL_PHASE_STATUS'):
            lower(model(), dict(q=[1., 0.]), r)


if __name__ == '__main__':
    unittest.main()

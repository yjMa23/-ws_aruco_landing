import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest import mock
import prepare_battery
from prepare_battery import SELECTED, same_model, select_screen


class PreparationTests(unittest.TestCase):
    def fixture(self):
        models = {i: dict(key=[0, 0, 0, i], frame_id=193, rhs_revision=0, samples=171,
                         matrix_sha256=str(i), spec={'reference': 1000}, problem={'b': [.25]})
                  for i in SELECTED}
        cases = [dict(m, kind='state_193', model_index=i, id=100+i, queries=[{}]*20)
                 for i, m in models.items()]
        return cases, models

    def test_fixed_order_and_original_ids_are_retained(self):
        cases, models = self.fixture()
        result = list(select_screen(reversed(cases), models))
        self.assertEqual([v['model_index'] for v in result], list(SELECTED))
        self.assertEqual([v['id'] for v in result], list(range(6)))
        self.assertEqual(result[0]['original_case_id'], cases[0]['id'])

    def test_complete_problem_is_not_a_hash_only_identity(self):
        cases, models = self.fixture()
        changed = copy.deepcopy(cases[0]);changed['problem']['b'][0] = .5
        with self.assertRaisesRegex(ValueError, 'problem'):
            same_model(changed, models[SELECTED[0]])

    def test_missing_duplicate_and_missing_direction_reject(self):
        cases, models = self.fixture()
        for bad in [cases[:-1], cases+[cases[0]], [dict(cases[0], queries=[]), *cases[1:]]]:
            with self.assertRaises(ValueError):
                list(select_screen(bad, models))

    def test_version_and_frame_changes_are_rejected(self):
        cases, models = self.fixture()
        for name in ['key', 'frame_id', 'rhs_revision', 'samples', 'matrix_sha256', 'spec']:
            changed = dict(cases[0], **{name: None})
            with self.assertRaises(ValueError):
                same_model(changed, models[SELECTED[0]])

    def test_corrupt_compression_and_interrupt_keep_child_exit(self):
        for interrupted in (False, True):
            with self.subTest(interrupted=interrupted), tempfile.TemporaryDirectory() as temporary:
                run = Path(temporary)
                source = run/'broken.xz';source.write_bytes(b'not an xz stream')
                script = run/'child.py';script.write_text('import sys\nsys.stdin.buffer.read()\n')
                patches = [mock.patch.object(prepare_battery, 'EXPECTED', {}),
                           mock.patch.object(prepare_battery, 'CAPTURE', source),
                           mock.patch.object(prepare_battery, 'FRAMES', script)]
                with patches[0], patches[1], patches[2]:
                    if interrupted:
                        with mock.patch.object(prepare_battery.lzma, 'open', side_effect=KeyboardInterrupt):
                            with self.assertRaisesRegex(RuntimeError, 'prefixes retained'):
                                prepare_battery.prepare(run, Path(sys.executable))
                    else:
                        with self.assertRaisesRegex(RuntimeError, 'prefixes retained'):
                            prepare_battery.prepare(run, Path(sys.executable))
                receipt = json.loads((run/'preparation_child_exit.json').read_text())
                self.assertEqual(receipt['exit_code'], 0)
                self.assertIn('KeyboardInterrupt' if interrupted else 'LZMAError', receipt['failure'])
                self.assertTrue((run/'inputs/battery.jsonl').exists())
                self.assertFalse((run/'preparation_receipt.json').exists())


if __name__ == '__main__':
    unittest.main()

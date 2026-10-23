"""Strict overlays and synthetic C++ timer accounting; no actual251 source run."""
import json
import os
from pathlib import Path
import subprocess
import tempfile
import unittest
import prepare_source as generator

FILES = ['contact_persistent_forest_offline/export_stream.cpp',
    'contact_persistent_forest_offline/persistent_axis.cpp',
    'contact_persistent_forest_offline/continuous_snapshot.cpp',
    'contact_persistent_forest_offline/CMakeLists.txt', 'contact_native_forest_offline/forest.cpp',
    'contact_incremental_halfspace_offline/fixed_leaf.cpp', 'contact_query_slot_offline/query_slot.cpp',
    'contact_reoptimized_support_offline/reoptimized_support.cpp',
    'contact_native_support_offline/native_support.cpp', 'contact_prediction_journal_offline/journal.cpp']


class SourceOverlay(unittest.TestCase):
    def originals(self):
        return {name: (generator.FROZEN/name).read_text() for name in FILES}

    def test_exact_anchors_and_originals_unchanged(self):
        sources = self.originals()
        before = dict(sources)
        overlay = generator.instrument(sources)
        self.assertEqual(sources, before)
        self.assertEqual(len(overlay.changes), 90)
        self.assertTrue(all(x['exact_count'] in (1, 2) for x in overlay.changes))

    def test_missing_or_duplicated_anchor_rejected(self):
        p = 'contact_native_support_offline/native_support.cpp'
        for replace in (lambda s: s.replace('Result solve(', 'Result solve_changed('),
                        lambda s: s+'\n  validate(p,q,phase);\n  if(raw.size()'):
            sources = self.originals()
            sources[p] = replace(sources[p])
            with self.assertRaisesRegex(ValueError, 'anchor count'):
                generator.instrument(sources)

    def test_driver_retains_proof_schedule_and_exact_eof(self):
        sources = self.originals()
        old = sources['contact_persistent_forest_offline/export_stream.cpp']
        new = generator.instrument(sources).files['contact_persistent_forest_offline/export_stream.cpp']
        proof = 'const bool proof=tick==100 || tick==300 || tick==400 || tick==600;'
        self.assertIn(proof, old)
        self.assertIn(proof, new)
        self.assertNotIn('tick==193', new)
        self.assertIn('if(episode!=0 || tick!=250 || frames!=251)', new)
        self.assertIn('if(frames>=251)', new)
        self.assertIn('cost_frame.finish(ready,initialize_s>0.);', new)
        self.assertLess(new.index('"through_frame_json_flush_s"'), new.index('cost_frame.finish'))


PROGRAM = r'''
#include "profile.hpp"
#include <iostream>
int main()
{
  try {
    contact_cost::Frame first(0);first.identify(0,0,0,1000.);
    {COST_SCOPE("outer");contact_cost::count("calls",3);
      for(int i=0;i<2;++i) {COST_SCOPE("inner");contact_cost::count("inner_count");
        contact_cost::metric("old_s",.125);volatile int value=0;for(int j=0;j<1000;++j) {value+=j;}}
    }
    first.finish(true,false);
    contact_cost::Frame second(1);second.identify(1,0,1,1000.05);second.finish(false,true);
    contact_cost::ledger().summary={{"frames",2},{"ready_frames",1},{"axis_bootstraps",1},{"yaw_recaptures",0}};
    contact_cost::save(true);
  }catch(const std::exception & e) {std::cerr<<e.what()<<'\n';return 17;}
}
'''


class TimerLedger(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temporary = tempfile.TemporaryDirectory()
        cls.base = Path(cls.temporary.name)
        source = cls.base/'timer.cpp'
        source.write_text(PROGRAM)
        cls.binaries = {}
        for enabled in (0, 1):
            binary = cls.base/('timer'+str(enabled))
            subprocess.run(['g++', '-std=c++17', '-O2', '-DCOST_ENABLED='+str(enabled),
                '-I'+str(generator.HERE), str(source), '-o', str(binary)], check=True, capture_output=True)
            cls.binaries[enabled] = binary

    @classmethod
    def tearDownClass(cls):
        cls.temporary.cleanup()

    def run_timer(self, enabled, target):
        return subprocess.run([str(self.binaries[enabled])], env={**os.environ, 'CONTACT_COST_PROFILE': str(target)},
                              capture_output=True, text=True)

    def check_tree(self, frame):
        nodes = frame['nodes']
        self.assertEqual(nodes[0]['name'], 'frame')
        self.assertEqual(nodes[0]['parent'], -1)
        self.assertEqual(nodes[0]['inclusive_ns'], frame['whole_ns'])
        for i, node in enumerate(nodes):
            self.assertEqual(node['id'], i)
            children = sum(c['inclusive_ns'] for c in nodes if c['parent'] == i)
            self.assertEqual(node['children_ns'], children)
            self.assertGreaterEqual(node['exclusive_ns'], 0)
            self.assertEqual(node['exclusive_ns']+children, node['inclusive_ns'])

    def test_nested_aggregation_and_legacy_not_added(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'profile.json'
            result = self.run_timer(1, target)
            self.assertEqual(result.returncode, 0, result.stderr)
            data = json.loads(target.read_text())
            self.assertTrue(data['enabled'])
            self.assertEqual(len(data['frames']), 2)
            for frame in data['frames']:
                self.check_tree(frame)
            nodes = data['frames'][0]['nodes']
            self.assertEqual(len(nodes), 3)
            self.assertEqual(nodes[1]['counters']['calls'], 3)
            self.assertEqual(nodes[2]['calls'], 2)
            self.assertEqual(nodes[2]['counters']['inner_count'], 2)
            self.assertEqual(nodes[2]['legacy_metrics']['old_s'],
                             dict(calls=2, total_s=.25, label='nested_legacy_not_additive'))
            receipt = json.loads(Path(str(target)+'.io.json').read_text())
            self.assertEqual(receipt['profile_bytes'], target.stat().st_size)
            fields = ('encode_ns', 'open_ns', 'write_ns', 'fsync_ns', 'close_ns')
            self.assertTrue(all(type(receipt[k]) is int and receipt[k] >= 0 for k in fields))
            self.assertEqual(receipt['through_profile_close_ns'], sum(receipt[k] for k in fields))

    def test_disabled_has_only_root_and_same_identity(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'control.json'
            result = self.run_timer(0, target)
            self.assertEqual(result.returncode, 0, result.stderr)
            data = json.loads(target.read_text())
            self.assertFalse(data['enabled'])
            for i, frame in enumerate(data['frames']):
                self.assertEqual((frame['id'], frame['episode'], frame['tick']), (i, 0, i))
                self.assertEqual(len(frame['nodes']), 1)
                self.assertEqual(frame['nodes'][0]['counters'], {})
                self.assertEqual(frame['nodes'][0]['legacy_metrics'], {})
                self.check_tree(frame)

    def test_exclusive_output_is_never_overwritten(self):
        with tempfile.TemporaryDirectory() as directory:
            target = Path(directory)/'retained.json'
            target.write_bytes(b'preserved')
            result = self.run_timer(1, target)
            self.assertEqual(result.returncode, 17)
            self.assertEqual(target.read_bytes(), b'preserved')


if __name__ == '__main__':
    unittest.main()

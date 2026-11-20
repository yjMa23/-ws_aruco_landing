"""Synthetic release authorization and encoded-directory durability regressions."""
import json
from pathlib import Path
import unittest
from unittest.mock import patch

import source_archive as archive
import test_source_archive as fixtures


def save(path, value):
    path.write_text(json.dumps(value) + "\n")


class ReleaseAuthorizationRaces(unittest.TestCase):
    def fresh(self):
        return fixtures.ArchiveTest().fresh()

    def test_observation_change_during_archive_must_retain_raw(self):
        capability, frame, observed = self.fresh()
        original = archive.roundtrip
        mutated = []

        def roundtrip_then_change_observation(*args):
            original(*args)
            if not mutated:
                value = json.loads(observed.read_text())
                value.update(exit_code=1, natural_exit_observed=False)
                save(observed, value)
                mutated.append(True)

        error = None
        with patch.object(archive, "roundtrip", roundtrip_then_change_observation):
            try:
                capability.archive(observed)
                capability.release_working_raw()
            except (ValueError, OSError) as caught:
                error = caught
        self.assertTrue((frame / "source.cpj").exists(), "changed producer authority released raw")
        self.assertFalse((capability.case / archive.READY).exists())
        self.assertIsNotNone(error)

    def test_receipt_created_during_release_must_retain_raw(self):
        capability, frame, observed = self.fresh()
        capability.archive(observed)
        original = archive.roundtrip
        mutated = []

        def roundtrip_then_add_receipt(*args):
            original(*args)
            if not mutated:
                save(frame / "receipt.json", dict(verified=False, synthetic_test=True))
                mutated.append(True)

        error = None
        with patch.object(archive, "roundtrip", roundtrip_then_add_receipt):
            try:
                capability.release_working_raw()
            except (ValueError, OSError) as caught:
                error = caught
        self.assertTrue((frame / "source.cpj").exists(), "receipted case released raw")
        self.assertFalse((capability.case / archive.READY).exists())
        self.assertIsNotNone(error)


class ArchiveDurabilityOrder(unittest.TestCase):
    def test_all_encoded_frame_parents_synced_before_first_raw_unlink(self):
        capability, frame, observed = fixtures.ArchiveTest().fresh()
        second = frame.with_name('frame_1'); second.mkdir()
        (second / 'source.cpj').write_bytes(fixtures.wire())
        fixtures.save(second / 'result.json', dict(tick=1, ready=False, failed=False))
        command = capability.case / 'command.json'
        value = json.loads(command.read_text()); value['source_prefix_last_tick'] = 1
        command.write_text(json.dumps(value) + '\n')
        frames = capability.case / 'source_frames.jsonl'
        rows = [dict(tick=0, ready=True, failed=False, full_functional_attempt=False),
                dict(tick=1, ready=False, failed=False, full_functional_attempt=False)]
        frames.write_text(''.join(json.dumps(row)+'\n' for row in rows))
        observation = json.loads(observed.read_text())
        observation.update(command=archive.fingerprint(command), source_frames=archive.fingerprint(frames))
        observed.write_text(json.dumps(observation) + '\n')
        events = []
        original_sync, original_unlink = archive.sync_directory, Path.unlink

        def sync_parent(path):
            original_sync(path)
            events.append(('sync', Path(path)))

        def unlink_raw(path, *args, **kwargs):
            if path.suffix == '.cpj' or path.name == 'input.json':
                self.assertTrue(all(('sync', parent) in events for parent in (frame, second)),
                                'permanent encoded frame directory not durable before raw unlink')
                events.append(('unlink', path))
            return original_unlink(path, *args, **kwargs)

        with patch.object(archive, 'sync_directory', sync_parent), patch.object(Path, 'unlink', unlink_raw):
            capability.archive(observed)
            capability.release_working_raw()
        first = next(i for i, event in enumerate(events) if event[0] == 'unlink')
        self.assertTrue(all(events.index(('sync', parent)) < first for parent in (frame, second)))
        self.assertTrue((capability.case / archive.READY).is_file())


if __name__ == '__main__': unittest.main(verbosity=2)

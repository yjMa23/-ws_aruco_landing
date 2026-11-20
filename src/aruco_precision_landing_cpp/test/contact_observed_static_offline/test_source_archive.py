import hashlib
import gzip
import json
import os
from pathlib import Path
import struct
import tempfile
import unittest

try:
    import source_archive as archive
except ModuleNotFoundError:
    archive = None

SAMPLES = Path(tempfile.gettempdir())


def wire():
    # Golden CBOR: preserve -0 float bits, signed integer, bool, null and array order.
    payload = (b"\xa5\x66record\x6carchive_test\x65float\xfb" + struct.pack(">d", -0.) +
               b"\x63int\x20\x64bool\xf5\x65array\x83\xf6\x01\xfb" + struct.pack(">d", 1.))
    return b"CPJCB001\x00" + len(payload).to_bytes(4, "little") + payload


def sparse_wire():
    payload = (b'\xa2\x66record\x65upper\x67weights\xa4\x68encoding\x6dsparse_f64_v1'
               b'\x66length\x03\x67indices\x82\x01\x02\x66values\x82\xfb' + struct.pack('>d', -0.) +
               b'\xfb' + struct.pack('>d', 1.25))
    return b'CPJCB001\x00' + len(payload).to_bytes(4, 'little') + payload


def save(path, value):
    with path.open("x") as stream:
        json.dump(value, stream, allow_nan=False); stream.write("\n")


class ArchiveTest(unittest.TestCase):
    def completed(self):
        session, frame, observed = self.fresh()
        session.archive(observed); session.release_working_raw()
        return session, frame

    def rewrite(self, path, value):
        path.write_text(json.dumps(value) + "\n")

    def alter_manifest(self, session, change):
        path = session.case / "source_archive_manifest.json"
        value = json.loads(path.read_text()); change(value)
        self.rewrite(path, value)
        ready_path = session.case / "source_archive_ready.json"
        ready = json.loads(ready_path.read_text()); ready['manifest'] = archive.fingerprint(path)
        self.rewrite(ready_path, ready)

    def fresh(self):
        self.assertIsNotNone(archive, "future Source-only lossless archive is not implemented")
        parent = Path(tempfile.mkdtemp(prefix="test_", dir=SAMPLES))
        session = archive.FreshQualification(parent, "qualification")
        case = session.case
        save(case / "command.json", dict(mode="SOURCE_ONLY", cwd=str(case), full_functional_attempt=False,
             source_prefix_first_tick=0, source_prefix_last_tick=0))
        frame = case / "source" / "frame_0"; frame.mkdir(parents=True)
        save(frame / "result.json", dict(tick=0, failed=False, ready=True))
        paths = [frame / "source.cpj"] + [frame / f"owner_{i}.cpj" for i in range(12)] + [frame / f"axis_{i}.cpj" for i in range(6)]
        for path in paths: path.write_bytes(wire())
        save(frame / "input.json", dict(float=-0., integer=1, array=[True, None, 1.]))
        save(case / "source_frames.jsonl", dict(tick=0, failed=False, ready=True, full_functional_attempt=False))
        observed = case / "producer_observed.json"
        save(observed, dict(schema="source_only_producer_observation_v1", case=str(case),
             natural_exit_observed=True, exit_code=0, creation_marker=archive.fingerprint(session.marker),
             command=archive.fingerprint(case / "command.json"),
             source_frames=archive.fingerprint(case / "source_frames.jsonl"), synthetic_test=True))
        return session, frame, observed

    def test_fresh_roundtrip_release_and_read_preserves_exact_bytes(self):
        session, frame, observed = self.fresh()
        original = {p.name: p.read_bytes() for p in frame.iterdir() if p.name != "result.json"}
        manifest = session.archive(observed)
        self.assertTrue((session.case / "source_archive_manifest.json").is_file())
        for name, raw in original.items(): self.assertEqual((frame / name).read_bytes(), raw)
        session.release_working_raw()
        self.assertTrue((session.case / "source_archive_ready.json").is_file())
        for name, raw in original.items():
            self.assertFalse((frame / name).exists())
            with archive.open_binary(frame / name) as stream: self.assertEqual(stream.read(), raw)
            identity = archive.input_fingerprint(frame / name)
            decoded = next(e['decoded'] for e in manifest['entries'] if e['decoded']['path'] == str(frame / name))
            self.assertEqual(decoded, dict(path=str(frame / name), bytes=len(raw), sha256=hashlib.sha256(raw).hexdigest()))
            self.assertEqual(set(identity), {'path', 'bytes', 'sha256'})
            self.assertEqual(Path(identity["path"]), frame / (name + ".gz"))
        self.assertEqual(len(manifest["entries"]), 20)

    def test_existing_case_is_never_adopted_or_modified(self):
        self.assertIsNotNone(archive)
        parent = Path(tempfile.mkdtemp(prefix="old_", dir=SAMPLES))
        case = parent / "old_case"; case.mkdir(); (case / "old_failed.cpj").write_bytes(wire())
        with self.assertRaises(FileExistsError): archive.FreshQualification(parent, "old_case")
        self.assertEqual(list(case.iterdir()), [case / "old_failed.cpj"])
        self.assertEqual((case / "old_failed.cpj").read_bytes(), wire())

    def test_failed_or_interrupted_producer_retains_all_raw(self):
        for field, value in [('exit_code', 1), ('natural_exit_observed', False), ('exit_code', False)]:
            session, frame, observed = self.fresh()
            data = json.loads(observed.read_text()); data[field] = value; self.rewrite(observed, data)
            with self.assertRaises(ValueError): session.archive(observed)
            self.assertFalse(list(frame.glob('*.gz')))
            self.assertEqual((frame / 'source.cpj').read_bytes(), wire())

    def test_wrong_scope_binding_or_prior_receipt_cannot_archive(self):
        for field, value in [('mode', 'diagnostic'), ('full_functional_attempt', True), ('cwd', '/tmp')]:
            session, frame, observed = self.fresh()
            path = session.case / 'command.json'; data = json.loads(path.read_text()); data[field] = value; self.rewrite(path, data)
            with self.assertRaises(ValueError): session.archive(observed)
            self.assertFalse(list(frame.glob('*.gz')))
        session, frame, observed = self.fresh(); save(frame / 'local_receipt.json', {'verified': True})
        with self.assertRaises(ValueError): session.archive(observed)
        self.assertFalse(list(frame.glob('*.gz')))

    def test_incomplete_duplicate_or_stray_frame_parts_cannot_archive(self):
        for change in ('missing', 'stray', 'duplicate_json'):
            session, frame, observed = self.fresh()
            if change == 'missing': (frame / 'axis_0.cpj').unlink()
            elif change == 'stray': (frame / 'unknown.cpj').write_bytes(wire())
            else: (frame / 'result.json').write_text('{"tick":0,"tick":0,"ready":true,"failed":false}')
            with self.assertRaises(ValueError): session.archive(observed)
            self.assertFalse(list(frame.glob('*.gz')))

    def test_symlink_raw_or_parent_cannot_archive(self):
        session, frame, observed = self.fresh()
        target = session.case / 'outside.cpj'; target.write_bytes(wire())
        raw = frame / 'source.cpj'; raw.unlink(); raw.symlink_to(target)
        with self.assertRaises(ValueError): session.archive(observed)
        self.assertFalse(list(frame.glob('*.gz')))
        alias = session.case.parent / 'alias'; alias.symlink_to(session.case.parent, target_is_directory=True)
        with self.assertRaises(ValueError): archive.FreshQualification(alias, 'other')

    def test_existing_gzip_is_not_overwritten(self):
        session, frame, observed = self.fresh()
        # Strict enumeration rejects this before any archive is created.
        encoded = frame / 'source.cpj.gz'; encoded.write_bytes(b'old sample')
        with self.assertRaises(ValueError): session.archive(observed)
        self.assertEqual(encoded.read_bytes(), b'old sample')
        self.assertTrue((frame / 'source.cpj').exists())

    def test_raw_or_archive_change_blocks_every_release(self):
        for kind in ('raw', 'encoded', 'receipt'):
            session, frame, observed = self.fresh(); session.archive(observed)
            if kind == 'raw': (frame / 'source.cpj').write_bytes(wire() + b'x')
            elif kind == 'encoded': (frame / 'source.cpj.gz').write_bytes(b'bad gzip')
            else: save(frame / 'receipt.json', {'verified': True})
            with self.assertRaises((ValueError, OSError, EOFError)): session.release_working_raw()
            self.assertEqual(len(list(frame.glob('*.cpj'))), 19)
            self.assertTrue((frame / 'input.json').exists())
            self.assertFalse((session.case / 'source_archive_ready.json').exists())

    def test_reader_requires_committed_release(self):
        session, frame, observed = self.fresh(); session.archive(observed)
        with self.assertRaises((ValueError, OSError)):
            with archive.open_binary(frame / 'source.cpj') as stream: stream.read()
        self.assertEqual((frame / 'source.cpj').read_bytes(), wire())

    def test_no_repeated_archive_or_release(self):
        session, frame, observed = self.fresh(); session.archive(observed)
        with self.assertRaises(ValueError): session.archive(observed)
        session.release_working_raw()
        with self.assertRaises(ValueError): session.release_working_raw()

    def test_encoded_hash_replacement_and_symlink_are_rejected(self):
        for kind in ('bytes', 'symlink'):
            session, frame = self.completed(); encoded = frame / 'source.cpj.gz'
            if kind == 'bytes': encoded.write_bytes(gzip.compress(wire() + b'x', mtime=0))
            else:
                target = session.case / 'replacement.gz'; target.write_bytes(encoded.read_bytes())
                encoded.unlink(); encoded.symlink_to(target)
            with self.assertRaises((ValueError, OSError)):
                with archive.open_binary(frame / 'source.cpj') as stream: stream.read()

    def test_self_rebound_truncation_crc_and_decoded_hash_are_rejected(self):
        for kind in ('truncation', 'crc', 'decoded_sha', 'decoded_size'):
            session, frame = self.completed(); encoded = frame / 'source.cpj.gz'
            if kind in ('truncation', 'crc'):
                data = bytearray(encoded.read_bytes())
                if kind == 'truncation': data = data[:-4]
                else: data[-8] ^= 1
                encoded.write_bytes(data)
            def change(manifest):
                entry = next(e for e in manifest['entries'] if e['decoded']['path'] == str(frame / 'source.cpj'))
                if kind == 'decoded_sha': entry['decoded']['sha256'] = '0' * 64
                elif kind == 'decoded_size': entry['decoded']['bytes'] = 1
                else: entry['encoded'] = archive.fingerprint(encoded)
            self.alter_manifest(session, change)
            with self.assertRaises((ValueError, OSError, EOFError)):
                with archive.open_binary(frame / 'source.cpj') as stream: stream.read()

    def test_duplicate_traversal_third_root_and_json_duplicate_manifest_rejected(self):
        for kind in ('duplicate', 'traversal', 'third_root', 'duplicate_json'):
            session, frame = self.completed()
            if kind == 'duplicate_json':
                path = session.case / 'source_archive_manifest.json'
                path.write_text('{"schema":0,"schema":0}')
                ready_path = session.case / 'source_archive_ready.json'; ready = json.loads(ready_path.read_text())
                ready['manifest'] = archive.fingerprint(path); self.rewrite(ready_path, ready)
            else:
                def change(manifest):
                    if kind == 'duplicate': manifest['entries'].append(manifest['entries'][0])
                    elif kind == 'traversal': manifest['entries'][0]['decoded']['path'] = str(frame / '..' / 'frame_0' / 'source.cpj')
                    else: manifest['entries'][0]['encoded']['path'] = str(session.case.parent / 'third.gz')
                self.alter_manifest(session, change)
            with self.assertRaises((ValueError, OSError, KeyError)):
                with archive.open_binary(frame / 'source.cpj') as stream: stream.read()

    def test_cached_manifest_and_provenance_replacement_rejected(self):
        for kind in ('manifest', 'command', 'encoded'):
            session, frame = self.completed()
            archive.input_fingerprint(frame / 'source.cpj')
            target = session.case / ('source_archive_manifest.json' if kind == 'manifest' else 'command.json')
            if kind == 'encoded': target = frame / 'source.cpj.gz'
            data = target.read_bytes(); replacement = target.with_name(target.name + '.replacement')
            replacement.write_bytes(data); os.replace(replacement, target)
            with self.assertRaises(ValueError): archive.input_fingerprint(frame / 'source.cpj')

    def test_consumer_partial_read_still_checks_full_gzip(self):
        session, frame = self.completed()
        with archive.open_binary(frame / 'source.cpj') as stream: self.assertEqual(stream.read(8), b'CPJCB001')
        self.assertEqual(archive.view(frame / 'source.cpj')[0]['decoded']['bytes'], len(wire()))

    def test_independent_decoders_keep_float_bits_types_and_sparse_expansion(self):
        import verify_source as reader
        self.assertEqual(Path(reader.__file__).resolve(), Path(__file__).with_name('verify_source.py'))
        session, frame, observed = self.fresh()
        (frame / 'axis_0.cpj').write_bytes(sparse_wire())
        with (frame / 'source.cpj').open('rb') as raw:
            old_records = [value for _, _, value in reader.journal.records(raw)]
        old_publication, old_error = reader.position_math.old.load(frame / 'axis_0.cpj')
        old_json = json.loads((frame / 'input.json').read_bytes())
        session.archive(observed); session.release_working_raw()
        decoded_records = list(reader.records(frame / 'source.cpj'))
        reader.journal.exact(old_records, decoded_records)
        new_publication, new_error = reader.load_publication_journal(frame / 'axis_0.cpj')
        reader.journal.exact(old_publication, new_publication)
        reader.journal.exact(new_publication[0]['weights'], [0., -0., 1.25])
        self.assertIs(old_error, new_error)
        with archive.open_binary(frame / 'input.json') as stream: new_json = json.load(stream)
        reader.journal.exact(old_json, new_json)
        identity = reader.fingerprint(frame / 'source.cpj')
        self.assertEqual(identity['path'], str(frame / 'source.cpj.gz'))
        self.assertEqual(archive.view(frame / 'source.cpj')[0]['decoded']['path'], str(frame / 'source.cpj'))
        metadata = archive.archive_metadata(frame / 'source.cpj')
        self.assertTrue(all(Path(r['path']).is_relative_to(session.case) for r in metadata))
        self.assertIn(str(session.case / 'source_archive_manifest.json'), [r['path'] for r in metadata])
        self.assertIn(str(session.case / 'source_archive_ready.json'), [r['path'] for r in metadata])

    def test_old_raw_relative_and_alias_paths_keep_original_read_semantics(self):
        import verify_source as reader
        parent = Path(tempfile.mkdtemp(prefix='legacy_', dir=SAMPLES))
        frame = parent / 'source' / 'frame_0'; frame.mkdir(parents=True)
        raw = frame / 'source.cpj'; raw.write_bytes(wire())
        alias = frame / 'axis_0.cpj'; alias.symlink_to(raw)
        relative = Path(os.path.relpath(raw, Path.cwd()))
        expected = dict(path=str(raw.resolve()), bytes=len(wire()), sha256=hashlib.sha256(wire()).hexdigest())
        for path in (raw, alias, relative):
            self.assertEqual(reader.fingerprint(path), expected)
            with raw.open('rb') as stream: baseline = [v for _, _, v in reader.journal.records(stream)]
            reader.journal.exact(baseline, list(reader.records(path)))

    def test_gzip_header_and_content_are_deterministic(self):
        first, a, oa = self.fresh(); second, b, ob = self.fresh()
        first.archive(oa); second.archive(ob)
        for path in a.glob('*.gz'):
            self.assertEqual(path.read_bytes(), (b / path.name).read_bytes())
            self.assertEqual(path.read_bytes()[4:8], b'\0' * 4)

    def test_warmup_and_publication_frames_keep_complete_prefix(self):
        session, frame, observed = self.fresh()
        next_frame = frame.with_name('frame_1'); next_frame.mkdir()
        for path in list(frame.iterdir()):
            if path.name != 'result.json': (next_frame / path.name).write_bytes(path.read_bytes())
            if path.name not in ('source.cpj', 'result.json'): path.unlink()
        self.rewrite(frame / 'result.json', dict(tick=0, failed=False, ready=False))
        save(next_frame / 'result.json', dict(tick=1, failed=False, ready=True))
        command = json.loads((session.case / 'command.json').read_text()); command['source_prefix_last_tick'] = 1
        self.rewrite(session.case / 'command.json', command)
        rows = [dict(tick=i, ready=bool(i), failed=False, full_functional_attempt=False) for i in range(2)]
        (session.case / 'source_frames.jsonl').write_text(''.join(json.dumps(r)+'\n' for r in rows))
        observation = json.loads(observed.read_text())
        observation['command'] = archive.fingerprint(session.case / 'command.json')
        observation['source_frames'] = archive.fingerprint(session.case / 'source_frames.jsonl'); self.rewrite(observed, observation)
        manifest = session.archive(observed); self.assertEqual(len(manifest['entries']), 21)
        session.release_working_raw()
        for path in (frame / 'source.cpj', next_frame / 'source.cpj'):
            with archive.open_binary(path) as stream: self.assertEqual(stream.read(), wire())

    def test_partial_consumer_cannot_skip_bad_gzip_trailer(self):
        session, frame = self.completed(); encoded = frame / 'source.cpj.gz'
        data = bytearray(encoded.read_bytes()); data[-8] ^= 1; encoded.write_bytes(data)
        def change(manifest):
            entry = next(e for e in manifest['entries'] if e['decoded']['path'] == str(frame / 'source.cpj'))
            entry['encoded'] = archive.fingerprint(encoded)
        self.alter_manifest(session, change)
        with self.assertRaises((ValueError, OSError, EOFError)):
            with archive.open_binary(frame / 'source.cpj') as stream: stream.read(1)

    def test_self_rebound_provenance_cannot_reference_a_third_root(self):
        session, frame = self.completed()
        outside = session.case.parent / 'outside_observer.json'
        outside.write_bytes((session.case / 'producer_observed.json').read_bytes())
        self.alter_manifest(session, lambda m: m['provenance'].__setitem__(2, archive.fingerprint(outside)))
        with self.assertRaises(ValueError):
            with archive.open_binary(frame / 'source.cpj') as stream: stream.read()


    def test_receipt_physical_input_keeps_original_strict_member_schema(self):
        import acceptance_admission as admission
        session, frame = self.completed()
        identity = archive.input_fingerprint(frame / 'source.cpj')
        self.assertEqual(admission.check_member(identity, session.case), frame / 'source.cpj.gz')


if __name__ == "__main__": unittest.main()

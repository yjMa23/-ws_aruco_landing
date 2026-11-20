"""Future unverified Source-only working bytes: exclusive lossless storage, no math authority."""
from contextlib import contextmanager
import gzip
import hashlib
import json
import os
from pathlib import Path
import uuid
import zlib

CHUNK = 1024 * 1024
MARKER = 'source_working_raw.json'
MANIFEST = 'source_archive_manifest.json'
READY = 'source_archive_ready.json'
PARTS = {'source.cpj', 'input.json'} | {f'axis_{i}.cpj' for i in range(6)} | {f'owner_{i}.cpj' for i in range(12)}
_VIEWS = {}
RUNTIME_PROFILE = 'closed_frame_gzip_v1'
RUNTIME_MARKER = 'source_runtime_archive_authorization.json'
RUNTIME_WORKER = 'source_runtime_archive_worker.json'
MAX_FRAME_METADATA_BYTES = 64 * 1024
_RUNTIME_CASES, _RUNTIME_FRAMES, _RUNTIME_OWNERS = {}, {}, {}
_LEGACY_ENCODER = (17684, 'c41c7d46a03674b2b02bf754991906cf55596c0f9560d4e929d7182b2ade4714')


def need(condition, reason):
    if not condition:
        raise ValueError(reason)


def stamp(path):
    path = Path(path)
    need(path.is_absolute() and path.resolve(strict=True) == path and path.is_file(), 'CANONICAL_REGULAR_FILE_REQUIRED')
    s = path.stat()
    return s.st_dev, s.st_ino, s.st_mode, s.st_size, s.st_mtime_ns, s.st_ctime_ns


def fingerprint(path):
    path = Path(path); before = stamp(path); digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(CHUNK), b''):
            digest.update(block)
    need(stamp(path) == before, 'FILE_CHANGED_DURING_READ')
    return dict(path=str(path), bytes=before[3], sha256=digest.hexdigest())


def pairs(items):
    result = {}
    for key, value in items:
        need(key not in result, 'DUPLICATE_JSON_KEY')
        result[key] = value
    return result


def read_json(path):
    stamp(path)
    with Path(path).open() as stream:
        return json.load(stream, object_pairs_hook=pairs)


def sync_directory(path):
    fd = os.open(path, os.O_RDONLY | os.O_DIRECTORY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def save(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, sort_keys=True, allow_nan=False)
        stream.write('\n'); stream.flush(); os.fsync(stream.fileno())
    sync_directory(path.parent)
    return fingerprint(path)


def same(reference):
    need(fingerprint(Path(reference['path'])) == reference, 'PHYSICAL_EVIDENCE_IDENTITY_CHANGED')


def roundtrip(raw, encoded, expected):
    before = stamp(raw); digest = hashlib.sha256(); count = 0
    with raw.open('rb') as original, gzip.open(encoded, 'rb') as decoded:
        while True:
            a, b = original.read(CHUNK), decoded.read(CHUNK)
            need(a == b, 'GZIP_ROUNDTRIP_BYTES_DIFFER')
            if not a:
                break
            count += len(a); digest.update(a)
    need(stamp(raw) == before and dict(path=str(raw), bytes=count, sha256=digest.hexdigest()) == expected,
         'RAW_CHANGED_OR_DECODED_IDENTITY_DIFFERS')


def no_receipts(case):
    need(not any('receipt' in p.name.lower() and p.suffix == '.json' for p in case.rglob('*')), 'ALREADY_VERIFIED_OR_RECEIPTED_CASE')


class FreshQualification:
    """Own only a newly created unverified case; existing cases have no adoption path."""
    def __init__(self, parent, name):
        parent = Path(parent)
        need(parent.is_absolute() and parent.resolve(strict=True) == parent and parent.is_dir(), 'CANONICAL_PARENT_REQUIRED')
        need(type(name) is str and name not in ('', '.', '..') and Path(name).name == name, 'SINGLE_NEW_CASE_NAME')
        self.case = parent / name
        self.case.mkdir(exist_ok=False)
        self.marker = self.case / MARKER
        self.marker_ref = save(self.marker, dict(schema='future_source_only_temporary_raw_v1', case=str(self.case),
            creation_nonce=uuid.uuid4().hex, raw_is_temporary_representation=True,
            unverified_future_qualification=True, historical_case=False, mathematical_authority=False))
        self.manifest = None
        self.raw_stamps = {}
        self.observation_ref, self.observation_stamp = None, None

    def archive(self, producer_observation):
        need(self.manifest is None, 'NO_REPEATED_ARCHIVE')
        same(self.marker_ref); no_receipts(self.case)
        command_path = self.case / 'command.json'; command = read_json(command_path)
        need(command['mode'] == 'SOURCE_ONLY' and command['cwd'] == str(self.case) and
             command['full_functional_attempt'] is False and type(command['source_prefix_first_tick']) is int
             and command['source_prefix_first_tick'] == 0,
             'FUTURE_SOURCE_ONLY_COMMAND_REQUIRED')
        last = command['source_prefix_last_tick']
        need(type(last) is int and last >= 0, 'COMPLETE_PREFIX_RANGE')
        producer_observation = Path(producer_observation)
        need(producer_observation.parent == self.case, 'PRODUCER_OBSERVATION_IN_THIS_CASE')
        self.observation_stamp = stamp(producer_observation)
        self.observation_ref = fingerprint(producer_observation)
        need(stamp(producer_observation) == self.observation_stamp, 'PRODUCER_OBSERVATION_CHANGED_BEFORE_PARSE')
        observation = read_json(producer_observation)
        same(self.observation_ref)
        need(stamp(producer_observation) == self.observation_stamp, 'PRODUCER_OBSERVATION_CHANGED_DURING_PARSE')
        frames_path = self.case / 'source_frames.jsonl'
        command_ref, frames_ref = fingerprint(command_path), fingerprint(frames_path)
        need(observation['schema'] == 'source_only_producer_observation_v1' and observation['case'] == str(self.case)
             and observation['natural_exit_observed'] is True and type(observation['exit_code']) is int
             and observation['exit_code'] == 0 and observation['creation_marker'] == self.marker_ref
             and observation['command'] == command_ref and observation['source_frames'] == frames_ref,
             'ACTUAL_NATURAL_PRODUCER_ZERO_BINDING_REQUIRED')
        with frames_path.open('rb') as stream:
            rows = []
            for line in stream:
                need(line.endswith(b'\n'), 'COMPLETE_SOURCE_FRAMES_LINES')
                rows.append(json.loads(line, object_pairs_hook=pairs))
        need(len(rows) == last + 1, 'COMPLETE_SOURCE_PREFIX')
        source = self.case / 'source'
        need(source.resolve(strict=True) == source and source.is_dir() and
             {p.name for p in source.iterdir()} == {f'frame_{i}' for i in range(last+1)}, 'EXACT_CONTIGUOUS_FRAME_SET')
        originals, results = [], []
        for tick, row in enumerate(rows):
            directory = source / f'frame_{tick}'
            need(directory.resolve(strict=True) == directory and directory.is_dir(), 'CANONICAL_FRAME_DIRECTORY')
            result_path = directory / 'result.json'; result = read_json(result_path)
            need(type(row['tick']) is int and row['tick'] == tick and type(result['tick']) is int and
                 result['tick'] == tick and row['failed'] is result['failed'] is False and
                 type(row['ready']) is bool and row['ready'] is result['ready'] and row['full_functional_attempt'] is False,
                 'COMPLETE_NONFAILED_SEALED_FRAME')
            names = PARTS if result['ready'] else {'source.cpj'}
            need({p.name for p in directory.iterdir()} == names | {'result.json'}, 'EXACT_UNVERIFIED_FRAME_PARTS')
            originals.extend(directory / name for name in sorted(names))
            results.append(fingerprint(result_path))
        # Validate every raw identity before creating any archive; never adopt historical raw.
        raw_refs = [fingerprint(path) for path in originals]
        entries = []
        for raw, decoded in zip(originals, raw_refs):
            self.raw_stamps[str(raw)] = stamp(raw)
            encoded = raw.with_name(raw.name + '.gz')
            with raw.open('rb') as original, encoded.open('xb') as output:
                with gzip.GzipFile(filename='', fileobj=output, mode='wb', compresslevel=6, mtime=0) as compressed:
                    for block in iter(lambda: original.read(CHUNK), b''):
                        compressed.write(block)
                output.flush(); os.fsync(output.fileno())
            roundtrip(raw, encoded, decoded)
            need(stamp(raw) == self.raw_stamps[str(raw)], 'RAW_CHANGED_WHILE_ARCHIVING')
            entries.append(dict(decoded=decoded, encoded=fingerprint(encoded)))
            sync_directory(encoded.parent)
        for ref in [self.marker_ref, command_ref, frames_ref, self.observation_ref] + results:
            same(ref)
        need(stamp(producer_observation) == self.observation_stamp, 'PRODUCER_OBSERVATION_CHANGED_DURING_ARCHIVE')
        value = dict(schema='future_source_only_gzip_manifest_v1', case=str(self.case),
            status='ARCHIVED_UNVERIFIED_SOURCE_ONLY', mathematical_authority=False,
            implementation=fingerprint(Path(__file__).resolve()),
            provenance=[self.marker_ref, command_ref, self.observation_ref, frames_ref] + results,
            entries=entries)
        self.manifest = save(self.case / MANIFEST, value)
        return value

    def release_working_raw(self):
        """Release only this capability's byte-checked temporary representation, before any receipt."""
        need(self.manifest is not None and not (self.case / READY).exists(), 'NEW_ARCHIVE_BEFORE_RELEASE')
        same(self.manifest); same(self.marker_ref); no_receipts(self.case)
        same(self.observation_ref)
        need(stamp(self.observation_ref['path']) == self.observation_stamp, 'PRODUCER_OBSERVATION_CHANGED_BEFORE_RELEASE')
        manifest = read_json(self.case / MANIFEST)
        for ref in manifest['provenance']:
            same(ref)
        for entry in manifest['entries']:
            raw = Path(entry['decoded']['path'])
            need(stamp(raw) == self.raw_stamps[str(raw)], 'RAW_CHANGED_BEFORE_RELEASE')
            same(entry['encoded'])
            roundtrip(raw, Path(entry['encoded']['path']), entry['decoded'])
        # No unlink occurs until every permanent byte string and every raw work copy has passed.
        no_receipts(self.case); same(self.manifest)
        for ref in manifest['provenance']:
            same(ref)
        need(stamp(self.observation_ref['path']) == self.observation_stamp, 'PRODUCER_OBSERVATION_CHANGED_DURING_RELEASE')
        for entry in manifest['entries']:
            no_receipts(self.case); same(self.observation_ref)
            need(stamp(self.observation_ref['path']) == self.observation_stamp, 'PRODUCER_OBSERVATION_CHANGED_BEFORE_UNLINK')
            raw = Path(entry['decoded']['path'])
            need(stamp(raw) == self.raw_stamps[str(raw)], 'RAW_CHANGED_DURING_RELEASE')
            raw.unlink(); sync_directory(raw.parent)
        no_receipts(self.case); same(self.observation_ref)
        need(stamp(self.observation_ref['path']) == self.observation_stamp, 'PRODUCER_OBSERVATION_CHANGED_BEFORE_READY')
        save(self.case / READY, dict(schema='future_source_only_archive_ready_v1', manifest=self.manifest,
             temporary_raw_release_complete=True, mathematical_authority=False))


def logical_case(path):
    path = Path(path)
    if path.name in PARTS and path.parent.name.startswith('frame_') and path.parent.parent.name == 'source':
        return path.parent.parent.parent
    return None


def view(path):
    case = logical_case(path)
    if case is not None and (case / RUNTIME_MARKER).exists():
        if not (Path(path).parent / READY).exists() and Path(path).exists():
            # A final H0 tail may have no later proof request; keep and read its original bytes.
            _runtime_context(case)
            result = read_json(Path(path).parent / 'result.json')
            need(Path(path).name == 'source.cpj' and result['ready'] is False and result['failed'] is False,
                 'UNARCHIVED_RUNTIME_INPUT_MUST_BE_UNPUBLISHED_H0')
            stamp(path)
            return None
        return _runtime_view(Path(path))
    if case is None or not (str(case) in _VIEWS or any((case / name).exists() for name in (MARKER, MANIFEST, READY))):
        return None
    path = Path(path)
    need(path.is_absolute() and path.parent.resolve(strict=True) == path.parent, 'CANONICAL_LOGICAL_INPUT')
    if str(case) not in _VIEWS:
        ready_ref = fingerprint(case / READY); ready = read_json(case / READY)
        need(ready['schema'] == 'future_source_only_archive_ready_v1' and ready['temporary_raw_release_complete'] is True
             and ready['mathematical_authority'] is False,
             'COMPLETE_ARCHIVE_RELEASE_REQUIRED')
        need(ready['manifest']['path'] == str(case / MANIFEST), 'MANIFEST_IN_THIS_CASE')
        same(ready['manifest']); manifest = read_json(case / MANIFEST)
        need(manifest['schema'] == 'future_source_only_gzip_manifest_v1' and manifest['case'] == str(case)
             and manifest['status'] == 'ARCHIVED_UNVERIFIED_SOURCE_ONLY' and manifest['mathematical_authority'] is False,
             'EXACT_ARCHIVE_MANIFEST_SCOPE')
        provenance = manifest['provenance']
        need(len(provenance) >= 5 and provenance[0]['path'] == str(case / MARKER) and
             provenance[1]['path'] == str(case / 'command.json') and provenance[3]['path'] == str(case / 'source_frames.jsonl'),
             'EXACT_ARCHIVE_PROVENANCE')
        decoder = _supported_implementation(manifest['implementation'])
        refs = [ready_ref, ready['manifest']] + provenance
        checked_refs = refs + [decoder]
        for ref in checked_refs:
            same(ref)
        marker = read_json(case / MARKER); command = read_json(case / 'command.json')
        observed = read_json(Path(provenance[2]['path']))
        last = command['source_prefix_last_tick']
        need(type(last) is int and last >= 0 and type(command['source_prefix_first_tick']) is int
             and command['source_prefix_first_tick'] == 0 and len(provenance) == last + 5
             and Path(provenance[2]['path']).parent == case and
             [r['path'] for r in provenance[4:]] == [str(case / 'source' / f'frame_{i}' / 'result.json') for i in range(last+1)],
             'EXACT_THIS_CASE_PRODUCER_AND_RESULT_PROVENANCE')
        need(marker['schema'] == 'future_source_only_temporary_raw_v1' and marker['case'] == str(case) and
             marker['raw_is_temporary_representation'] is marker['unverified_future_qualification'] is True and
             marker['historical_case'] is marker['mathematical_authority'] is False and command['mode'] == 'SOURCE_ONLY'
             and command['cwd'] == str(case) and command['full_functional_attempt'] is False and
             observed['schema'] == 'source_only_producer_observation_v1' and observed['natural_exit_observed'] is True
             and type(observed['exit_code']) is int and observed['exit_code'] == 0
             and observed['case'] == str(case) and observed['creation_marker'] == provenance[0]
             and observed['command'] == provenance[1] and observed['source_frames'] == provenance[3], 'UNCHANGED_FUTURE_PRODUCER_PROVENANCE')
        entries = {}
        for entry in manifest['entries']:
            logical = Path(entry['decoded']['path']); encoded = Path(entry['encoded']['path'])
            need(logical.is_absolute() and logical.parent.resolve(strict=True) == logical.parent and
                 logical_case(logical) == case and str(logical) not in entries and
                 encoded == logical.with_name(logical.name + '.gz') and not logical.exists(), 'UNIQUE_RELEASED_LOGICAL_INPUT')
            for ref in (entry['decoded'], entry['encoded']):
                need(type(ref['bytes']) is int and ref['bytes'] >= 0 and type(ref['sha256']) is str and
                     len(ref['sha256']) == 64 and all(c in '0123456789abcdef' for c in ref['sha256']), 'EXACT_FILE_IDENTITY_SHAPE')
            stamp(encoded)
            entries[str(logical)] = entry
        need(entries and {str(p) for p in (case / 'source').rglob('*.gz')} ==
             {e['encoded']['path'] for e in entries.values()}, 'EXACT_ENCODED_FILE_SET')
        # Implementation is a verifier dependency, while receipt inputs stay inside the evidence case.
        _VIEWS[str(case)] = (entries, refs, {ref['path']: stamp(ref['path']) for ref in checked_refs},
                             {name: stamp(entry['encoded']['path']) for name, entry in entries.items()})
    entries, refs, stamps, encoded_stamps = _VIEWS[str(case)]
    for name, old in stamps.items():
        need(stamp(name) == old, 'ARCHIVE_MANIFEST_OR_PROVENANCE_CHANGED')
    need(str(path) in entries and not Path(path).exists(), 'LISTED_RELEASED_INPUT_REQUIRED')
    need(stamp(entries[str(path)]['encoded']['path']) == encoded_stamps[str(path)], 'PINNED_ENCODED_FILE_REPLACED')
    return entries[str(path)], refs


def archive_metadata(path):
    found = view(path)
    return found[1].copy() if found else []


def input_fingerprint(path):
    path = Path(path); found = view(path)
    if not found:
        return fingerprint(path)
    entry, _ = found
    same(entry['encoded'])
    return entry['encoded'].copy()


class DecodedInput:
    """Hash all returned decoded bytes; bounded reads also force a full gzip trailer check."""
    def __init__(self, stream, expected):
        self.stream, self.expected = stream, expected
        self.count, self.digest = 0, hashlib.sha256()

    def read(self, size=-1):
        if size < 0:
            return b''.join(iter(lambda: self.read(CHUNK), b''))
        value = self.stream.read(min(size, self.expected['bytes'] - self.count + 1))
        self.count += len(value); self.digest.update(value)
        need(self.count <= self.expected['bytes'], 'DECODED_SIZE_EXCEEDED')
        return value


@contextmanager
def open_binary(path):
    path = Path(path); found = view(path)
    if not found:
        with path.open('rb') as stream:
            yield stream
        return
    entry, _ = found; encoded = Path(entry['encoded']['path'])
    same(entry['encoded']); before = stamp(encoded)
    with gzip.open(encoded, 'rb') as stream:
        decoded = DecodedInput(stream, entry['decoded'])
        try:
            yield decoded
        finally:
            for _ in iter(lambda: decoded.read(CHUNK), b''):
                pass
            need(decoded.count == entry['decoded']['bytes'] and decoded.digest.hexdigest() == entry['decoded']['sha256'],
                 'DECODED_IDENTITY_DIFFERS')
            need(stamp(encoded) == before, 'ENCODED_CHANGED_DURING_DECODE')
            view(path)


def _supported_implementation(reference):
    """Recognize the exact original encoder version, retaining every provenance/data check."""
    current = fingerprint(Path(__file__).resolve())
    legacy = dict(path=current['path'], bytes=_LEGACY_ENCODER[0], sha256=_LEGACY_ENCODER[1])
    need(reference == current or reference == legacy, 'EXACT_ARCHIVE_IMPLEMENTATION')
    return current


def _process_start(pid):
    need(type(pid) is int and pid > 0, 'EXACT_RUNTIME_PROCESS_ID')
    return Path('/proc', str(pid), 'stat').read_text().rsplit(')', 1)[1].split()[19]


def _runtime_save(path, value, budget=None):
    encoded = (json.dumps(value, indent=2, sort_keys=True, allow_nan=False) + '\n').encode()
    need(len(encoded) <= MAX_FRAME_METADATA_BYTES, 'RUNTIME_ARCHIVE_METADATA_LIMIT')
    if budget is not None:
        budget.check(next_bytes=len(encoded), inflight_bytes=96*1024**2, sink=path.parent)
    return save(path, value)


def _runtime_json(path):
    before = stamp(path); reference = fingerprint(path); value = read_json(path)
    need(stamp(path) == before, 'RUNTIME_METADATA_CHANGED_DURING_PARSE')
    return reference, value, before


def _runtime_stamps(refs, originals=None):
    pinned = {}
    for ref in refs:
        before = stamp(ref['path'])
        if originals and ref['path'] in originals:
            need(before == originals[ref['path']], 'RUNTIME_METADATA_CHANGED_BEFORE_CACHE')
        same(ref)
        need(stamp(ref['path']) == before, 'RUNTIME_INPUT_CHANGED_DURING_PIN')
        pinned[ref['path']] = before
    return pinned


def authorize_runtime_case(case, mode):
    """Declare temporary raw only in a new empty case, before command/producer creation."""
    case = Path(case)
    need(case.is_absolute() and case.resolve(strict=True) == case and case.is_dir() and
         not any(case.iterdir()) and mode in ('diagnostic', 'strict'), 'NEW_EMPTY_RUNTIME_CASE_REQUIRED')
    return _runtime_save(case / RUNTIME_MARKER, dict(schema='closed_frame_source_authorization_v1',
        profile=RUNTIME_PROFILE, case=str(case), mode=mode, nonce=uuid.uuid4().hex,
        runner_pid=os.getpid(), runner_start_tick=_process_start(os.getpid()),
        raw_is_temporary_representation=True, historical_case=False, mathematical_authority=False))


def _runtime_context(case, run_root=None, evidence_root=None):
    case = Path(case)
    need(case.is_absolute() and case.resolve(strict=True) == case and case.is_dir(), 'CANONICAL_RUNTIME_CASE')
    if not (case / RUNTIME_MARKER).exists():
        command = read_json(case / 'command.json') if (case / 'command.json').exists() else {}
        need('source_archive_profile' not in command, 'RUNTIME_ARCHIVE_AUTHORIZATION_MISSING')
        return None
    key = str(case)
    if key not in _RUNTIME_CASES:
        from storage_budget import budget_for_case
        marker_ref, marker, marker_stamp = _runtime_json(case / RUNTIME_MARKER)
        command_ref, command, command_stamp = _runtime_json(case / 'command.json')
        need(marker['schema'] == 'closed_frame_source_authorization_v1' and marker['profile'] == RUNTIME_PROFILE
             and marker['case'] == str(case) and marker['mode'] in ('diagnostic', 'strict')
             and marker['raw_is_temporary_representation'] is True and marker['historical_case'] is False
             and marker['mathematical_authority'] is False and type(marker['nonce']) is str
             and len(marker['nonce']) == 32 and all(c in '0123456789abcdef' for c in marker['nonce']),
             'EXACT_RUNTIME_ARCHIVE_AUTHORIZATION')
        need(marker_ref['bytes'] <= MAX_FRAME_METADATA_BYTES and type(marker['runner_pid']) is int
             and marker['runner_pid'] > 0 and type(marker['runner_start_tick']) is str
             and marker['runner_start_tick'].isdecimal(), 'EXACT_RUNTIME_MARKER_SHAPE')
        need(command['cwd'] == str(case) and command['mode'] == marker['mode'] and
             command['full_functional_attempt'] is True and command['source_archive_profile'] == RUNTIME_PROFILE
             and command['source_archive_authorization'] == marker_ref, 'RUNTIME_ARCHIVE_COMMAND_BINDING')
        reference = command['authorization_preflight']; preflight = Path(reference['path'])
        actual, authorization, preflight_stamp = _runtime_json(preflight)
        need(actual['sha256'] == reference['sha256'] and authorization.get('source_archive_profile') == RUNTIME_PROFILE,
             'HASHED_RUNTIME_ARCHIVE_PREFLIGHT_REQUIRED')
        for name in ('status', 'scope', 'start_utc', 'deadline_utc'):
            need(reference.get(name) == authorization.get(name), 'RUNTIME_PREFLIGHT_FIELD_'+name)
        # Existing admission verifies the real hashed preflight, mode/root/caps and same-case command.
        budget = budget_for_case(case, run_root=run_root, evidence_root=evidence_root)
        refs = [marker_ref, command_ref]
        _RUNTIME_CASES[key] = dict(case=case, marker=marker, command=command, refs=refs, budget=budget,
            stamps=_runtime_stamps(refs+[actual], {marker_ref['path']: marker_stamp,
                command_ref['path']: command_stamp, actual['path']: preflight_stamp}))
    context = _RUNTIME_CASES[key]
    for path, old in context['stamps'].items():
        need(stamp(path) == old, 'RUNTIME_CASE_AUTHORITY_CHANGED')
    if run_root is not None:
        need(Path(run_root).resolve(strict=True) == Path(context['command']['run_root']), 'RUNTIME_LEDGER_ROOT_CHANGED')
    if evidence_root is not None:
        need(Path(evidence_root).resolve(strict=True) == Path(context['command']['evidence_root']), 'RUNTIME_EVIDENCE_ROOT_CHANGED')
    return context


def _runtime_worker(context, writing=False):
    case = context['case']; key = str(case); marker = context['marker']; path = case / RUNTIME_WORKER
    if writing:
        identity = (os.getpid(), _process_start(os.getpid()))
        if key not in _RUNTIME_OWNERS:
            need(not path.exists(), 'RUNTIME_ARCHIVE_WORKER_ALREADY_CLAIMED')
            need(os.getppid() == marker['runner_pid'] and
                 _process_start(marker['runner_pid']) == marker['runner_start_tick'], 'ORIGINAL_LIVE_RUNNER_CHILD_REQUIRED')
            need(not any((case / name).exists() for name in ('process_result.json', 'run_summary.json')),
                 'UNCOMPLETED_RUNTIME_CASE_REQUIRED')
            no_receipts(case)
            value = dict(schema='closed_frame_source_worker_v1', profile=RUNTIME_PROFILE, case=key,
                authorization=context['refs'][0], command=context['refs'][1],
                runner_pid=marker['runner_pid'], runner_start_tick=marker['runner_start_tick'],
                worker_pid=identity[0], worker_start_tick=identity[1], mathematical_authority=False)
            ref = _runtime_save(path, value, context['budget'])
            _RUNTIME_OWNERS[key] = (identity, ref)
        old, ref = _RUNTIME_OWNERS[key]
        need(old == identity, 'SAME_RUNTIME_ARCHIVE_WORKER_REQUIRED'); same(ref)
    reference, worker, before = _runtime_json(path)
    need(reference['bytes'] <= MAX_FRAME_METADATA_BYTES, 'RUNTIME_WORKER_METADATA_LIMIT')
    need(worker['schema'] == 'closed_frame_source_worker_v1' and worker['profile'] == RUNTIME_PROFILE
         and worker['case'] == key and worker['authorization'] == context['refs'][0]
         and worker['command'] == context['refs'][1] and worker['runner_pid'] == marker['runner_pid']
         and worker['runner_start_tick'] == marker['runner_start_tick'] and
         type(worker['worker_pid']) is int and worker['worker_pid'] > 0 and
         type(worker['worker_start_tick']) is str and worker['worker_start_tick'].isdecimal()
         and worker['mathematical_authority'] is False, 'EXACT_RUNTIME_WORKER_BINDING')
    _runtime_stamps([reference], {reference['path']: before})
    return reference


def _runtime_row(case, descriptor):
    path = case / 'source_frames.jsonl'
    need(descriptor['path'] == str(path) and type(descriptor['offset']) is int and descriptor['offset'] >= 0
         and type(descriptor['bytes']) is int and descriptor['bytes'] > 0, 'EXACT_RUNTIME_ROW_SLICE')
    stamp(path)  # Canonical file, deliberately not its growing stat identity.
    with path.open('rb') as stream:
        stream.seek(descriptor['offset']); line = stream.read(descriptor['bytes'])
    need(line.endswith(b'\n') and len(line) == descriptor['bytes'] and
         hashlib.sha256(line).hexdigest() == descriptor['sha256'], 'SEALED_RUNTIME_ROW_CHANGED')
    return json.loads(line, object_pairs_hook=pairs)


def _runtime_view(path):
    case = logical_case(path); context = _runtime_context(case)
    need(context is not None, 'RUNTIME_ARCHIVE_AUTHORITY_REQUIRED')
    directory = path.parent; key = str(directory)
    if key not in _RUNTIME_FRAMES:
        worker_ref = _runtime_worker(context); ready_ref, ready, ready_stamp = _runtime_json(directory / READY)
        need(ready['schema'] == 'closed_frame_source_ready_v1' and ready['profile'] == RUNTIME_PROFILE
             and ready_ref['bytes'] <= MAX_FRAME_METADATA_BYTES
             and ready['encoded_bytes_durable'] is True and ready['temporary_raw_release_authorized'] is True
             and ready['mathematical_authority'] is False and ready['manifest']['path'] == str(directory / MANIFEST),
             'EXACT_CLOSED_FRAME_READY')
        need(ready['manifest']['bytes'] <= MAX_FRAME_METADATA_BYTES, 'RUNTIME_FRAME_METADATA_LIMIT')
        manifest_ref, manifest, manifest_stamp = _runtime_json(directory / MANIFEST)
        need(manifest_ref == ready['manifest'], 'RUNTIME_MANIFEST_IDENTITY_DIFFERS')
        need(manifest['schema'] == 'closed_frame_source_manifest_v1' and manifest['profile'] == RUNTIME_PROFILE
             and manifest['case'] == str(case) and type(manifest['tick']) is int and manifest['tick'] >= 0
             and directory.name == 'frame_'+str(manifest['tick']) and directory.resolve(strict=True) == directory
             and manifest['authorization'] == context['refs'][0] and manifest['command'] == context['refs'][1]
             and manifest['worker'] == worker_ref and manifest['implementation'] == fingerprint(Path(__file__).resolve())
             and manifest['mathematical_authority'] is False, 'EXACT_CLOSED_FRAME_MANIFEST')
        result_ref, result, result_stamp = _runtime_json(directory / 'result.json')
        need(result_ref == manifest['result'], 'RUNTIME_RESULT_IDENTITY_DIFFERS')
        need(manifest['result']['path'] == str(directory/'result.json') and type(result['ready']) is bool
             and result['failed'] is False and type(result['tick']) is int and result['tick'] == manifest['tick'],
             'EXACT_CLOSED_FRAME_RESULT')
        names = PARTS if result['ready'] else {'source.cpj'}; entries = {}; encoded_stamps = {}
        for entry in manifest['entries']:
            raw = Path(entry['decoded']['path']); encoded = Path(entry['encoded']['path'])
            need(raw.parent == directory and raw.name in names and str(raw) not in entries
                 and encoded == raw.with_name(raw.name+'.gz'), 'EXACT_CLOSED_FRAME_PARTS')
            for ref in (entry['decoded'], entry['encoded']):
                need(type(ref['bytes']) is int and 0 <= ref['bytes'] < 2**64 and type(ref['sha256']) is str
                     and len(ref['sha256']) == 64 and all(c in '0123456789abcdef' for c in ref['sha256']),
                     'EXACT_RUNTIME_INPUT_IDENTITY')
            encoded_stamps.update(_runtime_stamps([entry['encoded']]))
            if raw.exists(): same(entry['decoded'])
            entries[str(raw)] = entry
        need({Path(p).name for p in entries} == names, 'COMPLETE_CLOSED_FRAME_PARTS')
        refs = context['refs'] + [worker_ref, ready['manifest'], ready_ref, manifest['result']]
        originals = dict(context['stamps'], **{ready_ref['path']: ready_stamp,
            manifest_ref['path']: manifest_stamp, result_ref['path']: result_stamp})
        stamps = _runtime_stamps(refs, originals)
        stamps.update(encoded_stamps)
        _RUNTIME_FRAMES[key] = entries, refs, stamps, manifest['source_row'], result
    entries, refs, stamps, descriptor, result = _RUNTIME_FRAMES[key]
    for name, old in stamps.items(): need(stamp(name) == old, 'RUNTIME_ARCHIVE_EVIDENCE_CHANGED')
    row = _runtime_row(case, descriptor)
    need(type(row['tick']) is int and row['tick'] == result['tick'] and row['ready'] is result['ready']
         and row['failed'] is False, 'RUNTIME_ROW_RESULT_BINDING')
    need(str(path) in entries, 'LISTED_CLOSED_FRAME_INPUT_REQUIRED')
    return entries[str(path)], refs.copy()


def gzip_size_upper(size):
    """Validated zlib1.2.11 default raw-DEFLATE bound plus fixed gzip wrapper."""
    need(type(size) is int and 0 <= size < 2**64, 'EXACT_GZIP_INPUT_SIZE')
    need(zlib.ZLIB_VERSION == zlib.ZLIB_RUNTIME_VERSION == '1.2.11' and
         zlib.MAX_WBITS == 15 and zlib.DEF_MEM_LEVEL == 8, 'VALIDATED_GZIP_ENCODER_REQUIRED')
    return size + (size+7)//8 + (size+63)//64 + 31


class _CheckedOutput:
    """Count every header/data/trailer byte against the authorized whole-frame bound."""
    def __init__(self, stream, remaining):
        self.stream, self.remaining = stream, remaining

    def write(self, data):
        need(len(data) <= self.remaining[0], 'ENCODED_FRAME_BOUND_EXCEEDED')
        result = self.stream.write(data); self.remaining[0] -= len(data); return result

    def flush(self):
        self.stream.flush()


def _archive_runtime_frame(context, directory, tick, descriptor, worker_ref):
    case = context['case']; budget = context['budget']; result_path = directory/'result.json'
    result_ref, result, result_stamp = _runtime_json(result_path); row = _runtime_row(case, descriptor)
    need(type(result['tick']) is int and result['tick'] == tick and type(result['ready']) is bool
         and result['failed'] is False and type(row['tick']) is int and row['tick'] == tick
         and row['ready'] is result['ready'] and row['failed'] is False, 'NONFAILED_CLOSED_RUNTIME_FRAME_REQUIRED')
    no_receipts(directory); names = PARTS if result['ready'] else {'source.cpj'}
    need({p.name for p in directory.iterdir()} <= names | {'result.json', 'receipt_verifier.log'} and
         all((directory/name).is_file() for name in names), 'EXACT_UNVERIFIED_RUNTIME_PARTS')
    raw_refs = [fingerprint(directory/name) for name in sorted(names)]
    raw_stamps = _runtime_stamps(raw_refs); entries = []
    remaining = [sum(gzip_size_upper(ref['bytes']) for ref in raw_refs)]
    budget.check(next_bytes=remaining[0]+2*MAX_FRAME_METADATA_BYTES, inflight_bytes=96*1024**2, sink=case)
    for decoded in raw_refs:
        raw = Path(decoded['path']); encoded = raw.with_name(raw.name+'.gz')
        with raw.open('rb') as original, encoded.open('xb') as output:
            with gzip.GzipFile(filename='', fileobj=_CheckedOutput(output, remaining), mode='wb',
                               compresslevel=6, mtime=0) as compressed:
                for block in iter(lambda: original.read(CHUNK), b''): compressed.write(block)
            output.flush(); os.fsync(output.fileno())
        roundtrip(raw, encoded, decoded); need(stamp(raw) == raw_stamps[str(raw)], 'RAW_CHANGED_DURING_RUNTIME_ARCHIVE')
        entries.append(dict(decoded=decoded, encoded=fingerprint(encoded))); sync_directory(directory)
    manifest = dict(schema='closed_frame_source_manifest_v1', profile=RUNTIME_PROFILE, case=str(case), tick=tick,
        authorization=context['refs'][0], command=context['refs'][1], worker=worker_ref,
        result=result_ref, source_row=descriptor, entries=entries, implementation=fingerprint(Path(__file__).resolve()),
        mathematical_authority=False)
    # All byte strings and encoded directories pass before any temporary raw unlink.
    for entry in entries:
        roundtrip(Path(entry['decoded']['path']), Path(entry['encoded']['path']), entry['decoded'])
        need(stamp(entry['decoded']['path']) == raw_stamps[entry['decoded']['path']], 'RAW_CHANGED_BEFORE_RUNTIME_RELEASE')
    _runtime_stamps([result_ref], {result_ref['path']: result_stamp})
    _runtime_row(case, descriptor); _runtime_context(case); no_receipts(directory)
    manifest_ref = _runtime_save(directory/MANIFEST, manifest, budget)
    _runtime_save(directory/READY, dict(schema='closed_frame_source_ready_v1', profile=RUNTIME_PROFILE,
        manifest=manifest_ref, encoded_bytes_durable=True, temporary_raw_release_authorized=True,
        mathematical_authority=False), budget)
    for entry in entries:
        no_receipts(directory); same(result_ref); _runtime_row(case, descriptor)
        need(stamp(entry['decoded']['path']) == raw_stamps[entry['decoded']['path']], 'RAW_CHANGED_DURING_RUNTIME_RELEASE')
        Path(entry['decoded']['path']).unlink(); sync_directory(directory)


def prepare_runtime_prefix(case, tick, run_root=None, evidence_root=None):
    """Archive all unverified closed frames before the original reader can stat-lock inputs."""
    context = _runtime_context(Path(case), run_root, evidence_root)
    if context is None: return []
    need(type(tick) is int and tick >= 0, 'EXACT_RUNTIME_PREFIX_TICK')
    worker_ref = _runtime_worker(context, writing=True); refs = context['refs'] + [worker_ref]
    case = context['case']; global_path = case/'source_frames.jsonl'; offset = 0
    with global_path.open('rb') as stream:
        for index in range(tick+1):
            line = stream.readline()
            need(line.endswith(b'\n') and line, 'COMPLETE_CLOSED_RUNTIME_PREFIX')
            descriptor = dict(path=str(global_path), offset=offset, bytes=len(line), sha256=hashlib.sha256(line).hexdigest())
            offset += len(line); directory = case/'source'/('frame_'+str(index))
            need(directory.resolve(strict=True) == directory, 'CANONICAL_RUNTIME_FRAME')
            if not (directory/READY).exists():
                _archive_runtime_frame(context, directory, index, descriptor, worker_ref)
            refs.extend(_runtime_view(directory/'source.cpj')[1])
    return list({ref['path']: ref for ref in refs}.values())

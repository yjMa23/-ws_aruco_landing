"""Future-only IO fixtures; synthetic math stubs never qualify Source or a controller."""
import hashlib
import gzip
import io
import random
import json
import multiprocessing
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

import acceptance_admission as admission
import source_archive as archive
import storage_budget
import test_source_archive as golden


def write_json(path, value):
    path.write_text(json.dumps(value, allow_nan=False) + "\n")


class SyntheticVerifier:
    def __init__(self, epoch):
        self.runtime_epoch, self.tick, self.inputs, self.counts = epoch, -1, [], {}
        self.prefix = hashlib.sha256()

    def verify_frame(self, directory, row):
        self.tick = row['tick']
        with archive.open_binary(directory/'source.cpj') as stream:
            if stream.read() != golden.wire(): raise ValueError('SYNTHETIC_FIXTURE_BYTES_CHANGED')
        identity=archive.input_fingerprint(directory/'source.cpj')
        self.prefix.update(json.dumps(identity,sort_keys=True).encode())
        self.inputs.extend([identity,
                            archive.fingerprint(directory/'result.json')])
        return dict(epoch=self.runtime_epoch,sequence=self.tick,origin_s=row['origin'],
                    proof_prefix_sha256=self.prefix.hexdigest(),verified=True,validated=True,deterministic_source_verified=True,
                    inputs=self.inputs.copy(), counts={}, known_synthetic=True,
                    source_gate_pass=False, qualified_adoption=False, full_offline_goal_pass=False)


def worker(connection, case):
    import verify_source
    with patch.object(storage_budget.StorageBudget, 'check', return_value={}), \
         patch.object(verify_source, 'SourceVerifier', SyntheticVerifier):
        session = verify_source.ReceiptSession()
        while True:
            request = connection.recv()
            if request is None: break
            try:
                kind, tick = request
                if kind == 'prepare': answer = archive.prepare_runtime_prefix(case, tick)
                elif kind in ('budget_count','reject_frame'):
                    calls=[]
                    def checked(**kw):
                        calls.append(kw)
                        if kind=='reject_frame' and len(calls)==2: raise ValueError('FIXTURE_FRAME_GUARD_REJECTED')
                        return {}
                    try:
                        with patch.object(storage_budget.StorageBudget,'check',side_effect=checked):
                            archive.prepare_runtime_prefix(case,tick)
                        answer=dict(calls=calls)
                    except ValueError as error:
                        answer=dict(calls=calls,rejected=str(error))
                elif kind == 'metadata_race':
                    target=tick
                    archive.prepare_runtime_prefix(case,0)
                    archive._RUNTIME_CASES.clear(); archive._RUNTIME_FRAMES.clear()
                    original_read=archive.read_json; changed=[]
                    def racing_read(path):
                        value=original_read(path)
                        if Path(path).name==target and not changed:
                            write_json(Path(path),dict(value,race_changed_after_parse=True)); changed.append(str(path))
                        return value
                    with patch.object(archive,'read_json',side_effect=racing_read):
                        frame=Path(case)/'source/frame_0'
                        answer=session.request(dict(frame_directory=str(frame),output=str(frame/'receipt.json'),runtime_epoch=123))
                    answer=dict(receipt=answer,changed=changed)
                else:
                    frame = Path(case)/'source'/('frame_'+str(tick))
                    answer = session.request(dict(frame_directory=str(frame), output=str(frame/'receipt.json'), runtime_epoch=123))
                connection.send(dict(ok=True, answer=answer))
            except Exception as error:
                connection.send(dict(ok=False, error=type(error).__name__+': '+str(error)))


class RuntimeArchiveTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(dir='/dev/shm'); self.addCleanup(self.temp.cleanup)
        self.base = Path(self.temp.name); self.root=self.base/'R'; self.ext=self.base/'EXT'
        self.root.mkdir(); self.ext.mkdir(); self.processes=[]
        self.addCleanup(self.close_workers)

    def close_workers(self):
        for connection, process in self.processes:
            if process.is_alive(): connection.send(None)
            process.join(5)
            self.assertFalse(process.is_alive(), 'finite fixture worker leaked')
            connection.close()

    def require_api(self):
        self.assertTrue(callable(getattr(archive, 'authorize_runtime_case', None)), 'runtime archive authorization missing')
        self.assertTrue(callable(getattr(archive, 'prepare_runtime_prefix', None)), 'runtime prefix archive missing')

    def fresh(self, mode='diagnostic'):
        self.require_api(); parent=self.root if mode=='diagnostic'else self.ext
        case=parent/('case_'+str(len(list(parent.iterdir()))));case.mkdir()
        marker=archive.authorize_runtime_case(case,mode)
        auth=dict(status='PASS',scope=admission.RECOVERY_SCOPE,run_root=str(self.root),evidence_root=str(self.ext),
            authorization_initial_attempts_used=7,original_seven_ledger_sha256=admission.SEVEN_ATTEMPT_LEDGER_SHA256,
            full_functional_attempts_used=8,full_functional_attempts_limit=9,prior_ledger_sha256='a'*64,
            source_prefix_sequence=390,persistent_cap_bytes=112*1024**3,scratch_cap_bytes=2*1024**3,free_floor_bytes=2*1024**3,
            storage_purpose='STATIC_ACCEPTANCE',storage_routing=dict(schema='observed_static_recovery_storage_routing_v1',
                output_roots={'diagnostic':str(self.root),'strict':str(self.ext),'SOURCE_ONLY':str(self.ext)}),
            source_archive_profile=archive.RUNTIME_PROFILE,start_utc='2026-11-09T00:00:00+00:00',deadline_utc='2026-11-14T00:00:00+00:00')
        preflight=self.root/(case.name+'_'+mode+'_preflight.json');write_json(preflight,auth)
        reference=dict(path=str(preflight),sha256=hashlib.sha256(preflight.read_bytes()).hexdigest(),status='PASS',
                       scope=auth['scope'],evidence_root=str(self.ext),start_utc=auth['start_utc'],deadline_utc=auth['deadline_utc'])
        command=dict(cwd=str(case),run_root=str(self.root),evidence_root=str(self.ext),mode=mode,full_functional_attempt=True,
            authorization_preflight=reference,source_archive_profile=archive.RUNTIME_PROFILE,source_archive_authorization=marker,
            environment=dict(CONTACT_OBSERVED_STATIC_RUN_ROOT=str(self.root),CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT=str(self.ext),
                             CONTACT_OBSERVED_STATIC_MODE=mode,CONTACT_OBSERVED_STATIC_SOURCE_ARCHIVE_PROFILE=archive.RUNTIME_PROFILE))
        write_json(case/'command.json',command);(case/'source').mkdir()
        return case,preflight

    def frame(self, case, tick, ready=True, failed=False):
        directory=case/'source'/('frame_'+str(tick));directory.mkdir()
        write_json(directory/'result.json',dict(tick=tick,ready=ready,failed=failed))
        names=archive.PARTS if ready else {'source.cpj'}
        original={}
        for name in names:
            value=b'{"number":-0.0}\n'if name=='input.json'else golden.wire()
            (directory/name).write_bytes(value);original[name]=value
        row=dict(tick=tick,ready=ready,failed=failed,origin=1000.+.05*tick)
        with(case/'source_frames.jsonl').open('a')as stream:stream.write(json.dumps(row)+'\n')
        return directory,original

    def start_worker(self,case):
        parent,child=multiprocessing.Pipe();p=multiprocessing.get_context('fork').Process(target=worker,args=(child,str(case)))
        p.start();child.close();self.processes.append((parent,p));return parent

    def ask(self,connection,kind,tick):
        connection.send((kind,tick));self.assertTrue(connection.poll(10),'finite worker timed out');return connection.recv()

    def test_frame_budget_scan_count_is_constant_and_authorizes_whole_bound(self):
        case,_=self.fresh();frame,raw=self.frame(case,0)
        answer=self.ask(self.start_worker(case),'budget_count',0)
        self.assertTrue(answer['ok'],answer);calls=answer['answer']['calls']
        self.assertLessEqual(len(calls),4,'one frame check, worker claim, two metadata checks')
        bound=sum(len(v)+(len(v)+7)//8+(len(v)+63)//64+31 for v in raw.values())+2*archive.MAX_FRAME_METADATA_BYTES
        self.assertEqual(calls[1]['next_bytes'],bound)
        self.assertEqual(calls[1]['inflight_bytes'],96*1024**2)
        self.assertFalse((frame/'source.cpj').exists())

    def test_guard_rejection_precedes_encoded_creation_and_raw_release(self):
        case,_=self.fresh();frame,raw=self.frame(case,0)
        answer=self.ask(self.start_worker(case),'reject_frame',0)
        self.assertTrue(answer['ok'],answer);self.assertIn('rejected',answer['answer'])
        self.assertEqual(list(frame.glob('*.gz')),[],'rejected whole-frame guard created gzip')
        for name,value in raw.items():self.assertEqual((frame/name).read_bytes(),value)
        self.assertFalse((frame/archive.READY).exists())

    def test_gzip_bound_and_shared_counter_cover_incompressible_empty_and_boundaries(self):
        self.assertTrue(callable(getattr(archive,'gzip_size_upper',None)),'proven gzip bound missing')
        rng=random.Random(123)
        for n in [0,1,7,8,63,64,4095,4096,16383,16384,65535,65536,1048576]:
            value=rng.randbytes(n)
            target=io.BytesIO()
            with gzip.GzipFile(filename='',fileobj=target,mode='wb',compresslevel=6,mtime=0)as stream:stream.write(value)
            self.assertLessEqual(len(target.getvalue()),archive.gzip_size_upper(n))
            self.assertEqual(gzip.decompress(target.getvalue()),value)
        for n in [True,-1,1.,'1']:
            with self.assertRaises((ValueError,TypeError)):archive.gzip_size_upper(n)
        target=io.BytesIO();remaining=[3];stream=archive._CheckedOutput(target,remaining)
        self.assertEqual(stream.write(b'abc'),3);self.assertEqual(remaining,[0])
        with self.assertRaises(ValueError):stream.write(b'x')
        self.assertEqual(target.getvalue(),b'abc')

    def test_metadata_parse_to_stamp_changes_never_issue_verified_receipt(self):
        for target in [archive.RUNTIME_MARKER,'command.json','case_0_diagnostic_preflight.json',
                       archive.RUNTIME_WORKER,archive.READY,archive.MANIFEST,'result.json']:
            with self.subTest(target=target):
                case,preflight=self.fresh();self.frame(case,0)
                if target.endswith('_preflight.json'):target=preflight.name
                answer=self.ask(self.start_worker(case),'metadata_race',target)
                issued=answer.get('answer',{}).get('receipt',{}).get('verified')is True
                self.assertFalse(issued,answer)

    def test_new_profile_api_and_empty_case_only(self):
        self.require_api();case=self.root/'old';case.mkdir();(case/'history').write_bytes(b'preserve')
        with self.assertRaises((ValueError,OSError)):archive.authorize_runtime_case(case,'diagnostic')
        self.assertEqual((case/'history').read_bytes(),b'preserve')

    def test_unmarked_standalone_legacy_case_needs_no_command(self):
        case=self.root/'standalone';case.mkdir()
        try: observed=archive.prepare_runtime_prefix(case,0)
        except OSError: observed='unexpected command requirement'
        self.assertEqual(observed,[], 'new IO profile changed old standalone behavior')

    def test_cold_reader_checks_ready_flags_and_metadata_limit(self):
        for change in ['durability_flag','release_flag','oversized_ready']:
            case,_=self.fresh();frame,_=self.frame(case,0)
            answer=self.ask(self.start_worker(case),'prepare',0);self.assertTrue(answer['ok'],answer)
            path=frame/'source_archive_ready.json';value=json.loads(path.read_text())
            if change=='durability_flag':value['encoded_bytes_durable']=False
            elif change=='release_flag':value['temporary_raw_release_authorized']=False
            else:value['unexpected_padding']='x'*(64*1024)
            write_json(path,value)
            rejected=False
            try:
                with archive.open_binary(frame/'source.cpj')as stream:stream.read()
            except (ValueError,OSError):rejected=True
            with self.subTest(change=change):self.assertTrue(rejected,change)

    def test_both_modes_roundtrip_then_two_receipts_allow_global_append(self):
        for mode in ['diagnostic','strict']:
            with self.subTest(mode=mode):
                case,_=self.fresh(mode);frame,raw=self.frame(case,0);connection=self.start_worker(case)
                first=self.ask(connection,'receipt',0);self.assertTrue(first['ok'],first);self.assertTrue(first['answer']['verified'],first)
                saved=json.loads((frame/'receipt.json').read_text());self.assertTrue(saved['known_synthetic'])
                paths={Path(v['path']).name for v in saved['inputs']}
                self.assertIn('source_archive_manifest.json',paths);self.assertIn('source_archive_ready.json',paths)
                self.assertIn(archive.RUNTIME_MARKER,paths);self.assertIn(archive.RUNTIME_WORKER,paths)
                for name,value in raw.items():
                    self.assertFalse((frame/name).exists())
                    with archive.open_binary(frame/name)as stream:self.assertEqual(stream.read(),value)
                second,_=self.frame(case,1);answer=self.ask(connection,'receipt',1)
                self.assertTrue(answer['ok'],answer);self.assertTrue(answer['answer']['verified'],answer)
                saved=json.loads((second/'receipt.json').read_text());self.assertEqual(saved['sequence'],1)
                for folder in [frame,second]:
                    for name in ['source_archive_manifest.json','source_archive_ready.json']:
                        self.assertIn(str(folder/name),[r['path']for r in saved['inputs']])
                # Rebuild the same fixture's mathematical keys without Session's metadata injection.
                rebuilt=SyntheticVerifier(123)
                for row in map(json.loads,(case/'source_frames.jsonl').read_text().splitlines()):
                    mathematical=rebuilt.verify_frame(case/'source'/('frame_'+str(row['tick'])),row)
                for key in ['epoch','sequence','origin_s','proof_prefix_sha256','counts']:
                    self.assertEqual(saved[key],mathematical[key])
                self.assertNotIn(str(case/'source_frames.jsonl'),[r['path']for r in saved['inputs']])

    def test_h0_prefix_is_archived_before_first_publication(self):
        case,_=self.fresh();first,_=self.frame(case,0,False);second,_=self.frame(case,1)
        answer=self.ask(self.start_worker(case),'receipt',1);self.assertTrue(answer['ok'],answer);self.assertTrue(answer['answer']['verified'],answer)
        self.assertFalse((first/'source.cpj').exists());self.assertTrue((first/'source.cpj.gz').is_file())
        self.assertTrue((second/'input.json.gz').is_file())

    def test_unpublished_trailing_h0_can_be_read_raw_without_releasing_it(self):
        case,_=self.fresh();self.frame(case,0)
        answer=self.ask(self.start_worker(case),'receipt',0);self.assertTrue(answer['answer']['verified'],answer)
        frame,raw=self.frame(case,1,False)
        try:
            with archive.open_binary(frame/'source.cpj')as stream:observed=stream.read()
        except OSError:observed=None
        self.assertEqual(observed,raw['source.cpj'])
        self.assertTrue((frame/'source.cpj').exists())
        self.assertFalse((frame/'source_archive_manifest.json').exists())

    def test_failed_and_partial_frames_keep_raw(self):
        for partial in [False,True]:
            case,_=self.fresh();frame,_=self.frame(case,0,failed=not partial)
            if partial:(frame/'owner_0.cpj').unlink()
            answer=self.ask(self.start_worker(case),'prepare',0);self.assertFalse(answer['ok'],answer)
            self.assertTrue((frame/'source.cpj').exists());self.assertFalse((frame/'source_archive_ready.json').exists())

    def test_preflight_hash_and_profile_are_not_self_authorized(self):
        for change in ['changed_hash','profile']:
            case,preflight=self.fresh();frame,_=self.frame(case,0)
            data=json.loads(preflight.read_text());data['source_archive_profile']='wrong';write_json(preflight,data)
            if change=='profile':
                command=json.loads((case/'command.json').read_text());command['authorization_preflight']['sha256']=hashlib.sha256(preflight.read_bytes()).hexdigest();write_json(case/'command.json',command)
            answer=self.ask(self.start_worker(case),'prepare',0);self.assertFalse(answer['ok'],answer);self.assertTrue((frame/'source.cpj').exists())

    def test_encoded_result_and_sealed_row_mutations_fail(self):
        for target in ['encoded','result','row']:
            case,_=self.fresh();frame,_=self.frame(case,0);connection=self.start_worker(case)
            answer=self.ask(connection,'receipt',0);self.assertTrue(answer['answer']['verified'],answer)
            if target=='encoded':
                with(frame/'source.cpj.gz').open('ab')as stream:stream.write(b'x')
            elif target=='result':write_json(frame/'result.json',dict(tick=0,ready=True,failed=False,changed=True))
            else:
                path=case/'source_frames.jsonl';path.write_text(path.read_text().replace('1000.0','1001.0'))
            self.frame(case,1);answer=self.ask(connection,'receipt',1)
            self.assertTrue(answer['ok'],answer);self.assertFalse(answer['answer']['verified'],answer)

    def test_another_worker_cannot_release_an_existing_claim(self):
        case,_=self.fresh();frame,_=self.frame(case,0);first=self.start_worker(case)
        answer=self.ask(first,'prepare',0);self.assertTrue(answer['ok'],answer)
        self.frame(case,1);answer=self.ask(self.start_worker(case),'prepare',1)
        self.assertFalse(answer['ok'],answer);self.assertTrue((case/'source/frame_1/source.cpj').exists())


if __name__=='__main__':unittest.main()

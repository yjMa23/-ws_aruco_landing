"""Real prerequisite boundary with tiny external Source receipt members; no math run."""
import copy
import hashlib
import json
from pathlib import Path
import unittest
import tempfile
import test_recovery_storage_routing as routing_fixture
import test_acceptance_admission as legacy


a=routing_fixture.a


class ExternalSourcePrerequisiteTest(unittest.TestCase):
    def fixture(self):
        unit=legacy.AdmissionTest();unit.setUp();self.addCleanup(unit.doCleanups);unit.recovery_fixture(9)
        import tempfile
        extwork=tempfile.TemporaryDirectory();self.addCleanup(extwork.cleanup);ext=Path(extwork.name)
        case=ext/'source_prefix_point390';(case/'source/frame_390').mkdir(parents=True)
        source_input=case/'source/frame_390/input.json';source_input.write_text('{"original":true}')
        auth=dict(unit.authorization,status='PASS',run_root=str(unit.root),evidence_root=str(ext),
            source_prefix_sequence=390,persistent_cap_bytes=112*routing_fixture.GIB,
            scratch_cap_bytes=2*routing_fixture.GIB,free_floor_bytes=2*routing_fixture.GIB,
            storage_purpose='STATIC_ACCEPTANCE',storage_routing=dict(schema='observed_static_recovery_storage_routing_v1',
                output_roots={'diagnostic':str(unit.root),'strict':str(ext),'SOURCE_ONLY':str(ext)}))
        sourceauth=dict(auth,status='PASS_STORAGE_PREFLIGHT_ONLY',storage_purpose='SOURCE_ONLY',full_functional_attempt=False)
        preflight=unit.root/'source_only_preflight.json';preflight.write_text(json.dumps(sourceauth))
        cmd=dict(mode='SOURCE_ONLY',cwd=str(case),run_root=str(unit.root),evidence_root=str(ext),full_functional_attempt=False,
            authorization_preflight=dict(path=str(preflight),sha256=a.sha256(preflight),scope=a.RECOVERY_SCOPE,
                status=sourceauth['status'],evidence_root=str(ext)),environment={
                'CONTACT_OBSERVED_STATIC_MODE':'SOURCE_ONLY','CONTACT_OBSERVED_STATIC_RUN_ROOT':str(unit.root),
                'CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT':str(ext)})
        (case/'command.json').write_text(json.dumps(cmd))
        receipt=json.loads((unit.root/'source_receipt.json').read_text());receipt.pop('artifact_sha256')
        receipt.update(sequence=390,counts=dict(observations=391,publications=216,continuous_cells=43200,full_current_problems=59400),
                       inputs=[a.member(source_input)])
        self.refresh(unit,auth,case,receipt)
        return unit,auth,case,preflight,cmd

    def refresh(self,unit,auth,case,receipt):
        receipt.pop('artifact_sha256',None);receipt['artifact_sha256']=a.canonical_digest(receipt)
        target=case/'source/frame_390/local_receipt.json';target.write_text(json.dumps(receipt))
        ref=a.member(target);unit.manifest['evidence']['source_receipt']=ref;auth['source_receipt']=ref
        unit.update_report('source_checks',lambda row:row.update(requests=391,ready_frames=216,reader_counts=receipt['counts'],
            receipt_sha256=ref['sha256'],receipt_artifact_sha256=receipt['artifact_sha256']))
        index=dict(file_count=2,files=[dict(ref) for ref in [receipt['inputs'][0],a.member(target)]])
        unit.manifest['evidence']['source_manifest']=unit.save('source_manifest.json',index)
        unit.path.write_text(json.dumps(unit.manifest))

    def verify(self,unit,auth):
        return a.verify_prerequisites(unit.path,unit.root,unit.binary,'b'*64,'e'*64,attempt=9,authorization=auth)

    def test_real_prerequisite_accepts_only_declared_source_only_external_case(self):
        unit,auth,case,_,_=self.fixture()
        result=self.verify(unit,auth);self.assertEqual(result['binary_sha256'],a.sha256(unit.binary))

    def test_self_rehashed_third_root_and_symlink_receipt_inputs_are_rejected(self):
        for kind in ['third','sibling','symlink']:
            with self.subTest(kind=kind):
                unit,auth,case,_,_=self.fixture();receipt=json.loads((case/'source/frame_390/local_receipt.json').read_text())
                original=Path(receipt['inputs'][0]['path'])
                if kind=='third':
                    target=unit.root.parent/(unit.root.name+'_third_source_input');target.write_bytes(original.read_bytes());self.addCleanup(target.unlink)
                elif kind=='sibling':
                    target=case.parent/'other_prefix_input.json';target.write_bytes(original.read_bytes())
                else:
                    target=case/'alias_input.json';target.symlink_to(original)
                receipt['inputs'][0]=dict(path=str(target),bytes=target.stat().st_size,sha256=a.sha256(target))
                self.refresh(unit,auth,case,receipt)
                with self.assertRaises(a.Rejected):self.verify(unit,auth)

    def test_wrong_prefix_scope_ledger_case_or_unbound_receipt_is_rejected(self):
        for kind in ['scope','ledger','case','receipt','old_scope','preflight_third']:
            with self.subTest(kind=kind):
                unit,auth,case,p,cmd=self.fixture()
                if kind in ['scope','ledger']:
                    sourceauth=json.loads(p.read_text());sourceauth['scope' if kind=='scope' else 'prior_ledger_sha256']='OLD_SCOPE' if kind=='scope' else 'f'*64
                    p.write_text(json.dumps(sourceauth));cmd['authorization_preflight']['sha256']=a.sha256(p)
                    if kind=='scope':cmd['authorization_preflight']['scope']='OLD_SCOPE'
                    (case/'command.json').write_text(json.dumps(cmd))
                elif kind=='case':cmd['cwd']=str(case.parent);(case/'command.json').write_text(json.dumps(cmd))
                elif kind=='receipt':auth['source_receipt']=dict(auth['source_receipt'],sha256='0'*64)
                elif kind=='preflight_third':
                    q=case/'unauthorized_preflight.json';q.write_bytes(p.read_bytes());cmd['authorization_preflight']['path']=str(q)
                    (case/'command.json').write_text(json.dumps(cmd))
                else:auth['scope']='OLD_SCOPE'
                with self.assertRaises(a.Rejected):self.verify(unit,auth)


class LocalSourcePrerequisiteTest(unittest.TestCase):
    def fixture(self):
        unit=legacy.AdmissionTest();unit.setUp();self.addCleanup(unit.doCleanups);unit.recovery_fixture(10)
        work=tempfile.TemporaryDirectory();self.addCleanup(work.cleanup);ext=Path(work.name)
        auth=dict(unit.authorization,status='PASS',run_root=str(unit.root),evidence_root=str(ext),
            source_prefix_sequence=410,persistent_cap_bytes=112*1024**3,
            scratch_cap_bytes=2*1024**3,free_floor_bytes=2*1024**3,
            storage_purpose='STATIC_ACCEPTANCE',storage_routing=dict(schema='observed_static_recovery_storage_routing_v1',
                output_roots={'diagnostic':str(unit.root),'strict':str(ext),'SOURCE_ONLY':str(ext)}))
        receipt=json.loads((unit.root/'source_receipt.json').read_text())
        receipt.update(sequence=410,counts=dict(observations=411,publications=234,continuous_cells=46800,full_current_problems=64350))
        self.refresh(unit,auth,receipt)
        return unit,auth

    def refresh(self,unit,auth,receipt):
        receipt.pop('artifact_sha256',None);receipt['artifact_sha256']=a.canonical_digest(receipt)
        target=unit.root/'previous_case/source/frame_410/receipt.json';target.parent.mkdir(parents=True,exist_ok=True)
        target.write_text(json.dumps(receipt));ref=a.member(target)
        auth['source_receipt']=ref;unit.manifest['evidence']['source_receipt']=ref
        unit.update_report('source_checks',lambda row:row.update(requests=receipt['counts']['observations'],
            ready_frames=receipt['counts']['publications'],reader_counts=receipt['counts'],receipt_sha256=ref['sha256'],
            receipt_artifact_sha256=receipt['artifact_sha256']))
        index=dict(file_count=2,files=[dict(x) for x in [receipt['inputs'][0],ref]])
        unit.manifest['evidence']['source_manifest']=unit.save('source_manifest.json',index)
        unit.path.write_text(json.dumps(unit.manifest))

    def verify(self,unit,auth):
        return a.verify_prerequisites(unit.path,unit.root,unit.binary,'b'*64,'e'*64,attempt=10,authorization=auth)

    def test_routed_recovery_accepts_exact_bound_root_source_receipt(self):
        unit,auth=self.fixture();before={p:p.read_bytes() for p in unit.root.rglob('*') if p.is_file()}
        result=self.verify(unit,auth);self.assertEqual(result['binary_sha256'],a.sha256(unit.binary))
        self.assertEqual(before,{p:p.read_bytes() for p in before})

    def test_unbound_root_receipt_and_member_corruption_are_rejected(self):
        for mode in ['unbound','tampered','symlink','noncanonical']:
            with self.subTest(mode=mode):
                unit,auth=self.fixture();ref=unit.manifest['evidence']['source_receipt'];target=Path(ref['path'])
                if mode=='unbound':auth['source_receipt']=dict(ref,sha256='0'*64)
                elif mode=='tampered':target.write_text(target.read_text()+' ')
                elif mode=='symlink':
                    alias=target.parent/'alias.json';alias.symlink_to(target);ref=dict(ref,path=str(alias));unit.manifest['evidence']['source_receipt']=ref;auth['source_receipt']=ref
                else:
                    ref=dict(ref,path=str(target.parent/'..'/target.parent.name/target.name));unit.manifest['evidence']['source_receipt']=ref;auth['source_receipt']=ref
                unit.path.write_text(json.dumps(unit.manifest))
                with self.assertRaises(a.Rejected):self.verify(unit,auth)

    def test_root_source_keeps_original_numerical_and_count_gates(self):
        for mode in ['gate','counter','unverified','short']:
            with self.subTest(mode=mode):
                unit,auth=self.fixture()
                if mode=='gate':unit.update_report('source_checks',lambda row:row.update(tick359_green_gap=1.1e-9))
                elif mode=='counter':unit.update_report('source_checks',lambda row:row.update(requests=410))
                else:
                    receipt=json.loads(Path(auth['source_receipt']['path']).read_text())
                    if mode=='unverified':receipt['verified']=False
                    else:receipt['sequence']=409
                    self.refresh(unit,auth,receipt)
                with self.assertRaises(a.Rejected):self.verify(unit,auth)

    def test_self_rehashed_third_root_or_symlink_input_is_still_rejected(self):
        for mode in ['third','symlink']:
            with self.subTest(mode=mode):
                unit,auth=self.fixture();receipt=json.loads(Path(auth['source_receipt']['path']).read_text());old=Path(receipt['inputs'][0]['path'])
                if mode=='third':
                    work=tempfile.TemporaryDirectory();self.addCleanup(work.cleanup);target=Path(work.name)/'input.json';target.write_bytes(old.read_bytes())
                else:target=unit.root/'alias_input.json';target.symlink_to(old)
                receipt['inputs'][0]=dict(path=str(target),bytes=target.stat().st_size,sha256=a.sha256(target));self.refresh(unit,auth,receipt)
                with self.assertRaises(a.Rejected):self.verify(unit,auth)


if __name__=='__main__':unittest.main(verbosity=2)

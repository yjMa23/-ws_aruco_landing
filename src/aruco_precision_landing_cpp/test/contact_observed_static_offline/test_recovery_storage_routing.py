"""Build-only routing contract tests; no Source/reader/mission is executed."""
import copy
import hashlib
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
STAGED = False
IMPLEMENTATION = RESOURCE = HERE
sys.path.insert(0, str(HERE))
import acceptance_admission as a
import storage_budget as storage
GIB = 1024**3


class RecoveryRoutingTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.base = Path(self.temp.name)
        self.root, self.ext = self.base/'R', self.base/'EXT'
        self.root.mkdir(); self.ext.mkdir()
        self.auth = dict(status='PASS', scope=a.RECOVERY_SCOPE, run_root=str(self.root),
            evidence_root=str(self.ext), authorization_initial_attempts_used=7,
            original_seven_ledger_sha256=a.SEVEN_ATTEMPT_LEDGER_SHA256,
            full_functional_attempts_used=8, full_functional_attempts_limit=9,
            prior_ledger_sha256='a'*64, source_prefix_sequence=390,
            persistent_cap_bytes=112*GIB, scratch_cap_bytes=2*GIB, free_floor_bytes=2*GIB,
            storage_purpose='STATIC_ACCEPTANCE', storage_routing=dict(
                schema='observed_static_recovery_storage_routing_v1',
                output_roots={'diagnostic':str(self.root), 'strict':str(self.ext), 'SOURCE_ONLY':str(self.ext)}))

    def settings(self, value=None):
        return a.recovery_storage_configuration(self.root, self.auth if value is None else value)

    def command(self, mode='diagnostic', auth=None):
        auth = self.auth if auth is None else auth
        parent = a.authorized_mode_output_root(self.root, auth, mode)
        case = parent/('source_prefix' if mode=='SOURCE_ONLY' else mode+'_9')
        case.mkdir(exist_ok=True)
        preflight=self.root/('prefix_preflight.json' if mode=='SOURCE_ONLY' else 'preflight.json')
        preflight.write_text(json.dumps(auth))
        reference=dict(path=str(preflight), sha256=hashlib.sha256(preflight.read_bytes()).hexdigest(),
                       scope=auth['scope'], status=auth['status'], evidence_root=str(self.ext))
        command=dict(cwd=str(case),run_root=str(self.root),evidence_root=str(self.ext),mode=mode,
            full_functional_attempt=mode!='SOURCE_ONLY',authorization_preflight=reference,
            environment={'CONTACT_OBSERVED_STATIC_RUN_ROOT':str(self.root),
                         'CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT':str(self.ext),
                         'CONTACT_OBSERVED_STATIC_MODE':mode})
        (case/'command.json').write_text(json.dumps(command))
        return case, command, preflight

    def test_explicit_qualification_reuse_requires_exact_append_only_ledger(self):
        lines=[(json.dumps(dict(attempt=i+1,mode='diagnostic',event='registered'))+'\n').encode() for i in range(9)]
        first7=hashlib.sha256(b''.join(lines[:7])).hexdigest()
        old=copy.deepcopy(self.auth);old['original_seven_ledger_sha256']=first7
        old['prior_ledger_sha256']=hashlib.sha256(b''.join(lines[:8])).hexdigest()
        old.update(status='PASS_STORAGE_PREFLIGHT_ONLY',storage_purpose='SOURCE_ONLY',full_functional_attempt=False)
        with patch.object(a,'SEVEN_ATTEMPT_LEDGER_SHA256',first7):
            case,command,preflight=self.command('SOURCE_ONLY',old)
            directory=case/'source/frame_390';directory.mkdir(parents=True)
            receipt=directory/'local_receipt.json';receipt.write_text('EXPLICIT_UNIT_IO_FIXTURE_NOT_MATH')
            ref=a.member(receipt)
            current=copy.deepcopy(self.auth);current.update(original_seven_ledger_sha256=first7,
                full_functional_attempts_used=9,full_functional_attempts_limit=10,
                prior_ledger_sha256=hashlib.sha256(b''.join(lines)).hexdigest(),source_receipt=ref,
                source_qualification_reuse=dict(schema='append_only_source_qualification_reuse_v1',original_authorization=a.member(preflight)))
            ledger=self.root/'attempts.jsonl';ledger.write_bytes(b''.join(lines))
            self.assertEqual(a.routed_source_evidence_case(self.root,current,ref),case)
            # The same original qualification remains valid after the authorized current full registration.
            ledger.write_bytes(b''.join(lines)+(json.dumps(dict(attempt=10,mode='diagnostic',event='registered'))+'\n').encode())
            self.assertEqual(a.routed_source_evidence_case(self.root,current,ref),case)
            ledger.write_bytes(b''.join(lines))
            for malformed in [None,[],True,'invalid']:
                wrong=copy.deepcopy(current)
                wrong['source_qualification_reuse']['original_authorization']=malformed
                with self.assertRaises(a.Rejected):a.routed_source_evidence_case(self.root,wrong,ref)
            for mutate in [lambda x:x.pop('source_qualification_reuse'),
                           lambda x:x['source_qualification_reuse']['original_authorization'].update(sha256='f'*64),
                           lambda x:x.update(prior_ledger_sha256='a'*64)]:
                wrong=copy.deepcopy(current);mutate(wrong)
                with self.assertRaises(a.Rejected):a.routed_source_evidence_case(self.root,wrong,ref)
            ledger.write_bytes(b'changed'+b''.join(lines))
            with self.assertRaises(a.Rejected):a.routed_source_evidence_case(self.root,current,ref)

    def test_default_cap_and_old_mode_roots_stay_unchanged(self):
        old=dict(self.auth);old.pop('storage_routing');old['persistent_cap_bytes']=96*GIB
        cfg=self.settings(old)
        self.assertEqual(cfg['persistent_cap_bytes'],96*GIB)
        self.assertEqual(a.authorized_mode_output_root(self.root,old,'diagnostic'),self.ext)
        self.assertEqual(a.authorized_mode_output_root(self.root,old,'strict'),self.root)
        self.assertEqual(storage.StorageBudget(self.root).persistent_cap_bytes,96*GIB)

    def test_new_exact_plan_routes_all_three_truthful_modes(self):
        self.assertEqual(self.settings()['persistent_cap_bytes'],112*GIB)
        self.assertEqual(a.authorized_mode_output_root(self.root,self.auth,'diagnostic'),self.root)
        self.assertEqual(a.authorized_mode_output_root(self.root,self.auth,'strict'),self.ext)
        with self.assertRaises(a.Rejected): a.authorized_mode_output_root(self.root,self.auth,'SOURCE_ONLY')
        p=copy.deepcopy(self.auth);p.update(status='PASS_STORAGE_PREFLIGHT_ONLY',storage_purpose='SOURCE_ONLY',full_functional_attempt=False)
        self.assertEqual(a.authorized_mode_output_root(self.root,p,'SOURCE_ONLY'),self.ext)
        for mode in ['diagnostic','strict']:
            with self.assertRaises(a.Rejected): a.authorized_mode_output_root(self.root,p,mode)

    def test_old_scope_and_eighth_attempt_cannot_gain_new_cap_or_route(self):
        for changes in [dict(scope='USER_APPROVED_SEVENTH_NUMERICAL_REPAIR'),
                        dict(full_functional_attempts_used=7,full_functional_attempts_limit=8)]:
            v=copy.deepcopy(self.auth);v.update(changes)
            with self.subTest(changes=changes), self.assertRaises(a.Rejected): self.settings(v)

    def test_cap_scratch_floor_and_root_pollution_rejected(self):
        cases=[]
        for key,value in [('persistent_cap_bytes',113*GIB),('persistent_cap_bytes',True),
                          ('scratch_cap_bytes',3*GIB),('free_floor_bytes',GIB),('run_root',str(self.ext))]:
            v=copy.deepcopy(self.auth);v[key]=value;cases.append(v)
        for mode,root in [('diagnostic',str(self.ext)),('strict',str(self.root)),('SOURCE_ONLY',str(self.root))]:
            v=copy.deepcopy(self.auth);v['storage_routing']['output_roots'][mode]=root;cases.append(v)
        v=copy.deepcopy(self.auth);v['storage_routing']['output_roots']['other']=str(self.ext);cases.append(v)
        for v in cases:
            with self.subTest(value=v),self.assertRaises(a.Rejected):self.settings(v)

    def test_missing_plan_cannot_silently_turn_112_into_96(self):
        v=copy.deepcopy(self.auth);v.pop('storage_routing')
        with self.assertRaises(a.Rejected):self.settings(v)

    def test_ledger_and_prefix_scope_binding_are_not_optional(self):
        for key,value in [('original_seven_ledger_sha256','b'*64),('prior_ledger_sha256','x'),
                          ('authorization_initial_attempts_used',8),('full_functional_attempts_used',7),('source_prefix_sequence',359)]:
            v=copy.deepcopy(self.auth);v[key]=value
            with self.subTest(key=key),self.assertRaises(a.Rejected):self.settings(v)

    def test_third_root_symlink_and_scratch_sinks_rejected(self):
        third=self.base/'third';third.mkdir(); link=self.base/'link';link.symlink_to(self.ext,target_is_directory=True)
        for bad in [str(third),str(link),str(self.root/'scratch')]:
            v=copy.deepcopy(self.auth);v['storage_routing']['output_roots']['strict']=bad
            with self.subTest(path=bad),self.assertRaises(a.Rejected):self.settings(v)

    def test_actual_case_budget_consumes_authenticated_new_cap(self):
        for mode in ['diagnostic','strict']:
            case,_,_=self.command(mode)
            b=storage.budget_for_case(case)
            self.assertEqual((b.persistent_cap_bytes,b.scratch_cap_bytes,b.free_floor_bytes),(112*GIB,2*GIB,2*GIB))
            self.assertEqual(b.run_root,self.root);self.assertEqual(b.evidence_root,self.ext)

    def test_source_only_case_is_truthful_and_not_a_full_registration(self):
        p=copy.deepcopy(self.auth);p.update(status='PASS_STORAGE_PREFLIGHT_ONLY',storage_purpose='SOURCE_ONLY',full_functional_attempt=False)
        case,cmd,_=self.command('SOURCE_ONLY',p)
        self.assertEqual(storage.budget_for_case(case).persistent_cap_bytes,112*GIB)
        cmd['full_functional_attempt']=True;(case/'command.json').write_text(json.dumps(cmd))
        with self.assertRaises((ValueError,a.Rejected)):storage.budget_for_case(case)
        self.assertFalse((self.root/'attempts.jsonl').exists())

    def test_samecase_preflight_hash_and_actual_mode_remain_bound(self):
        case,cmd,p=self.command()
        changed=json.loads(p.read_text());changed['persistent_cap_bytes']=96*GIB;p.write_text(json.dumps(changed))
        with self.assertRaises((ValueError,a.Rejected)):storage.budget_for_case(case)
        p.write_text(json.dumps(self.auth));cmd['mode']='strict';cmd['environment']['CONTACT_OBSERVED_STATIC_MODE']='strict';(case/'command.json').write_text(json.dumps(cmd))
        with self.assertRaises((ValueError,a.Rejected)):storage.budget_for_case(case)

    def test_registered_routed_functional_case_at_R_can_reach_real_strict_boundary(self):
        case,cmd,_=self.command()
        binary=Path('/usr/bin/true');frozen=dict(version_digest='b'*64,binary_sha256=a.sha256(binary))
        cmd.update(attempt=9,prerequisites=frozen,binary_sha256=a.sha256(binary))
        (case/'command.json').write_text(json.dumps(cmd));(case/'functional_acceptance.json').write_text('{}')
        rows=[dict(attempt=t) for t in range(1,9)]+[dict(attempt=9,output=str(case),prerequisites=frozen,
            evidence_root=str(self.ext),authorization_preflight=cmd['authorization_preflight'])]
        # Original stage/report gates have their own complete legacy tests; isolate only this real registration/route boundary.
        with patch.object(a,'verify_functional_report',return_value=dict(case_identity='c'*64)) as report:
            result=a.verify_functional_case(case,self.root,binary,frozen,rows,attempt=9,authorization=self.auth)
        self.assertEqual(result['functional_evidence_root'],str(self.root))
        report.assert_called_once_with(case,a.sha256(binary),require_proposed=True)
        corruptions=[('mode','strict'),('full_functional_attempt',False),('cwd',str(self.ext)),
                     ('prerequisites',dict(frozen,version_digest='d'*64))]
        for key,value in corruptions:
            changed=copy.deepcopy(cmd);changed[key]=value;(case/'command.json').write_text(json.dumps(changed))
            with self.subTest(key=key),patch.object(a,'verify_functional_report',return_value=dict(case_identity='c'*64)),self.assertRaises(a.Rejected):
                a.verify_functional_case(case,self.root,binary,frozen,rows,attempt=9,authorization=self.auth)
        (case/'command.json').write_text(json.dumps(cmd))
        for bad_rows in [rows[:-1],rows+[dict(attempt=10)],copy.deepcopy(rows)]:
            if len(bad_rows)==9:bad_rows[-1]['prerequisites']=dict(frozen,version_digest='e'*64)
            with self.subTest(rows=bad_rows),patch.object(a,'verify_functional_report',return_value=dict(case_identity='c'*64)),self.assertRaises(a.Rejected):
                a.verify_functional_case(case,self.root,binary,frozen,bad_rows,attempt=9,authorization=self.auth)

    def test_authenticated_reference_scope_is_not_optional(self):
        case,cmd,_=self.command()
        cmd['authorization_preflight']['scope']='OLD_SCOPE'
        (case/'command.json').write_text(json.dumps(cmd))
        with self.assertRaises((ValueError,a.Rejected)):storage.budget_for_case(case)

    def test_prefix_status_purpose_and_full_flag_pollution_rejected(self):
        p=copy.deepcopy(self.auth);p.update(status='PASS_STORAGE_PREFLIGHT_ONLY',storage_purpose='SOURCE_ONLY',full_functional_attempt=False)
        for changes in [dict(status='PASS'),dict(full_functional_attempt=True),dict(storage_purpose='STATIC_ACCEPTANCE')]:
            v=copy.deepcopy(p);v.update(changes)
            with self.subTest(changes=changes),self.assertRaises(a.Rejected):self.settings(v)



class RecoveryScratchAuthorizationTest(unittest.TestCase):
    setUp=RecoveryRoutingTest.setUp
    settings=RecoveryRoutingTest.settings
    command=RecoveryRoutingTest.command
    def external_scratch(self):
        path=self.ext/'scratch';path.mkdir(exist_ok=True);self.auth['scratch_root']=str(path);return path

    def test_only_new_routed_authority_exposes_selected_scratch(self):
        path=self.external_scratch();self.assertEqual(self.settings().get('scratch_root'),str(path))
        invalid=dict(self.auth);invalid.pop('storage_routing')
        with self.assertRaises(a.Rejected):self.settings(invalid)
        for value in [str(self.ext),str(self.base),'relative',str(self.ext/'missing')]:
            with self.subTest(value=value),self.assertRaises(a.Rejected):self.settings(dict(self.auth,scratch_root=value))
        alias=self.ext/'alias';alias.symlink_to(path,target_is_directory=True)
        with self.assertRaises(a.Rejected):self.settings(dict(self.auth,scratch_root=str(alias)))

    def test_new_scratch_authority_cannot_hide_old_scratch_under_nested_evidence_root(self):
        nested=self.root/'evidence';nested.mkdir();selected=nested/'scratch';selected.mkdir()
        auth=copy.deepcopy(self.auth);auth.update(evidence_root=str(nested),scratch_root=str(selected))
        auth['storage_routing']['output_roots'].update(strict=str(nested),SOURCE_ONLY=str(nested))
        with self.assertRaises(a.Rejected):self.settings(auth)
        # Missing the new field retains the old nested-evidence authorization.
        auth.pop('scratch_root');self.assertTrue(self.settings(auth)['routed'])

    def test_hashed_same_case_command_propagates_exact_scratch_to_receipt_budget(self):
        path=self.external_scratch();case,command,_=self.command()
        command['scratch_root']=str(path)
        command['environment'].update({key:str(path) for key in ['TMPDIR','TMP','TEMP','CONTACT_OBSERVED_STATIC_SCRATCH_ROOT']})
        command['environment']['CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET']=str(path/'proof.sock')
        (case/'command.json').write_text(json.dumps(command))
        budget=storage.budget_for_case(case)
        self.assertEqual(budget.scratch_root,path)
        for key in ['TMPDIR','TMP','TEMP','CONTACT_OBSERVED_STATIC_SCRATCH_ROOT','CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET']:
            bad=copy.deepcopy(command);bad['environment'][key]=str(self.root/'scratch'/'wrong')
            with self.subTest(key=key),self.assertRaises(a.Rejected):a.validate_recovery_storage_command(self.root,self.auth,bad,case)
        bad=copy.deepcopy(command);bad.pop('scratch_root')
        with self.assertRaises(a.Rejected):a.validate_recovery_storage_command(self.root,self.auth,bad,case)

    def test_command_cannot_enable_scratch_without_explicit_preflight_field(self):
        case,command,_=self.command();command['scratch_root']=str(self.ext/'scratch')
        for routed in [True,False]:
            auth=copy.deepcopy(self.auth)
            if not routed:auth.pop('storage_routing');auth['persistent_cap_bytes']=96*GIB
            with self.subTest(routed=routed),self.assertRaises(a.Rejected):
                a.validate_recovery_storage_command(self.root,auth,command,case)

    def test_persistent_case_inside_selected_scratch_is_rejected(self):
        path=self.external_scratch();case=path/'case';case.mkdir()
        _,command,_=self.command();command['cwd']=str(case);command['scratch_root']=str(path)
        command['environment'].update({key:str(path) for key in ['TMPDIR','TMP','TEMP','CONTACT_OBSERVED_STATIC_SCRATCH_ROOT']})
        command['environment']['CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET']=str(path/'proof.sock')
        with self.assertRaises(a.Rejected):a.validate_recovery_storage_command(self.root,self.auth,command,case)

if __name__=='__main__': unittest.main(verbosity=2)

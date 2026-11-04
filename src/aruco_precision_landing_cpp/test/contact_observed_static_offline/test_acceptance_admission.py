"""准入只用临时成员和小进程验证边界，不运行任何着陆任务。"""
import copy
from datetime import datetime, timedelta, timezone
import hashlib
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

from dyadic_interval import make_interval

try:
    import acceptance_admission as admission
except ModuleNotFoundError:
    admission = None


class AdmissionTest(unittest.TestCase):
    def setUp(self):
        self.assertIsNotNone(admission, 'the evidence admission implementation is missing')
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        self.binary = self.root/'binary'
        self.binary.write_bytes(b'\x7fELFfixture')
        self.versions = [self.binary]
        self.patch = patch.object(admission, 'version_paths', return_value=self.versions)
        self.patch.start(); self.addCleanup(self.patch.stop)
        reviewed = patch.object(admission, 'review_paths', return_value=self.versions)
        reviewed.start(); self.addCleanup(reviewed.stop)

    def save(self, name, value):
        path = self.root/name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(json.dumps(value, allow_nan=False))
        return admission.member(path)

    def fixture(self):
        versions = admission.version_members(self.binary)
        identity = admission.canonical_digest(versions)
        binary_sha = admission.sha256(self.binary)
        def report(schema, **items):
            return dict(schema=schema, binary_sha256=binary_sha, version_digest=identity, **items)
        self.root.joinpath('test.log').write_text('Ran 52 tests\nOK\n')
        log = admission.member(self.root/'test.log')
        source_input = self.save('source_input.json', dict(original=True))
        receipt = dict(schema='observed_static_source_receipt_v1', sequence=131,
                       verified=True, validated=True, deterministic_source_verified=True,
                       counts=dict(observations=132, publications=21, continuous_cells=4200,
                                   full_current_problems=5775), inputs=[source_input])
        receipt['artifact_sha256'] = admission.canonical_digest(receipt)
        source_receipt = self.save('source_receipt.json', receipt)
        checks = dict(status='PASS_LOCAL_NUMERICAL_AND_FULL_CAUSAL_PREFIX_MATH', requests=132,
                      ready_frames=21, reader_exit_code=0, reader_counts=receipt['counts'],
                      tick114_original_gap=1.25e-9, tick131_original_gap=3.5e-9,
                      tick114_green_gap=3.5e-14, tick131_green_gap=3.4e-14,
                      all132_observation_body_inputs_exact_bits_types=True,
                      all5775_semantic_physical_models_exact_bits_types=True,
                      source_files_immutable_during_reader=True,
                      receipt_sha256=source_receipt['sha256'], receipt_artifact_sha256=receipt['artifact_sha256'])
        source_checks = self.save('source_checks.json', checks)
        source_manifest = self.save('source_manifest.json', dict(file_count=2, files=[
            dict(path=Path(v['path']).name, bytes=v['bytes'], sha256=v['sha256'])
            for v in [source_input, source_receipt]]))
        names = ['OnlyExplicitDiagnosticCanBypassOriginalDeadlines',
                 'DoesNotAdvanceBeforeStartAndKeepsExactHistoricalGrid',
                 'DelayedSixtyMillisecondResultCannotResetActualCache',
                 'CannotAdoptBeforeActualWallStateIsProven',
                 'TerminalRequiresCurrentStateInsideOriginalExecutionBall',
                 'CaptureFixesOneSecondEndAndCannotBeChanged',
                 'ActualHoldBoundaryRefreshesOldBeforeHistoricalSample',
                 'TraceExceptionStopsThreadAndPreservesFailureWithoutReset']
        xml = '<testsuites tests="52" failures="0" errors="0"><testsuite>' + ''.join(
            '<testcase classname="ObservedStrictPlant" name="'+name+'"/>' for name in names) + ''.join(
            '<testcase classname="Affected" name="T'+str(i)+'"/>' for i in range(44)) + '</testsuite></testsuites>'
        self.root.joinpath('tests.xml').write_text(xml)
        xml_ref = admission.member(self.root/'tests.xml')
        packet = dict(schema='observed_static_continuous_input_v1', case_identity='a'*64, origin=0, end=1)
        if not hasattr(self, 'packet_pin'):
            self.packet_pin = patch.object(admission,'ORIGINAL_CONTINUOUS_PACKET_SHA256',
                                          admission.canonical_digest(packet))
            self.packet_pin.start(); self.addCleanup(self.packet_pin.stop)
        packet_ref = self.save('packet.json', packet)
        proof = dict(schema='observed_static_full_trajectory_proof_v1', case_identity='a'*64,
                     packet_sha256=admission.canonical_digest(packet),
                     full_model_trajectory_enclosure_proven=True,
                     proven_through=make_interval(112)(packet['end']).exact(), segments=[dict(a=0,b=1)])
        proof['proof_sha256'] = admission.canonical_digest(proof)
        proof_ref = self.save('proof.json', proof)
        inputs = [self.save(name+'.json', dict(name=name)) for name in ['static_ack','moving_ack','receding_0']]
        control_result = self.save('controller_result.json', dict(pass_=True, reports=[
            dict(path=v['path'], pass_=True, source_nodes=201, matrices=17, intervals=1153) for v in inputs],
            rejected_corruptions=list(admission.CONTROLLER_CORRUPTIONS),
            rejected_preload_corruptions=['wrong_preload_with_matching_command']))
        evidence = dict(source_checks=source_checks, source_manifest=source_manifest,
            source_receipt=source_receipt, gtest_xml=xml_ref,
            gtest_process=self.save('gtest.json', report('observed_static_gtest_prerequisites_v1',runs=[
                dict(argv=[str(self.binary)],binary=admission.member(self.binary),exit_code=0,xml=xml_ref,log=log)])),
            python_tests=self.save('python.json', report('observed_static_python_prerequisites_v1', commands=[
                dict(argv=['python3','-m','unittest'], exit_code=0, tests=52, failures=0, errors=0, log=log)])),
            continuous=self.save('continuous.json', report('observed_static_continuous_prerequisites_v1',
                fixture_kind='ORIGINAL_COMPLETE_FROZEN_TRAJECTORY', case_identity='a'*64, packet=packet_ref,
                proof=proof_ref, replay=dict(exit_code=0, log=log, proof_sha256=proof_ref['sha256']))),
            controller=self.save('controller.json', report('observed_static_controller_prerequisites_v1',
                result=control_result, inputs=inputs)),
            strict_local=self.save('strict.json', report('observed_static_strict_local_checks_v1', gtest_xml=xml_ref)),
            review=self.save('review.json', report('observed_static_prerequisite_review_v1',
                status='PASS', findings=[], reviewed_members=versions)))
        self.manifest = dict(schema='observed_static_fourth_prerequisites_v1', run_root=str(self.root),
            authorization_preflight_sha256='b'*64, original_ledger_sha256=admission.ORIGINAL_LEDGER_SHA256,
            binary=admission.member(self.binary), version_members=versions, evidence=evidence)
        self.path = self.root/'prerequisites.json'
        self.path.write_text(json.dumps(self.manifest))
        return self.path

    def verify(self, attempt=4):
        ledger = admission.ORIGINAL_LEDGER_SHA256 if attempt == 4 else '0c24f3522a3416ea62369d09992674a8520e90cb5c50ea26642903b3e695a5e6'
        return admission.verify_prerequisites(self.path, self.root, self.binary, 'b'*64, ledger, attempt=attempt)

    def update_report(self, name, change):
        ref = self.manifest['evidence'][name]
        value = json.loads(Path(ref['path']).read_text())
        change(value)
        self.manifest['evidence'][name] = self.save(Path(ref['path']).name, value)
        self.path.write_text(json.dumps(self.manifest))

    def test_structural_complete_evidence_is_read_without_mutating_files(self):
        self.fixture()
        before = {p: p.read_bytes() for p in self.root.iterdir() if p.is_file()}
        result = self.verify()
        self.assertEqual(result['version_digest'], admission.canonical_digest(self.manifest['version_members']))
        self.assertEqual(before, {p:p.read_bytes() for p in before})

    def test_two_actual_filtered_xml_runs_aggregate_to_fifty_two(self):
        self.fixture()
        original=json.loads((self.root/'gtest.json').read_text())['runs'][0]
        cases=list(ET.parse(self.root/'tests.xml').getroot().iter('testcase'))
        runs=[]
        for index,subset in enumerate([cases[:26],cases[26:]]):
            tree=ET.Element('testsuites',tests='26',failures='0',errors='0')
            suite=ET.SubElement(tree,'testsuite')
            suite.extend(copy.deepcopy(subset))
            path=self.root/('filtered_'+str(index)+'.xml'); ET.ElementTree(tree).write(path)
            runs.append(dict(original,argv=[str(self.binary),'--gtest_filter=part'+str(index)],xml=admission.member(path)))
        self.manifest['evidence']['gtest_xml']=runs[0]['xml']
        self.update_report('gtest_process',lambda value:value.update(runs=runs))
        self.update_report('strict_local',lambda value:value.update(gtest_xml=runs[0]['xml']))
        self.verify()
        # 原52项数值门保持：26+26可过，原始第二份少1项后合计51必须拒绝。
        path=Path(runs[1]['xml']['path']); tree=ET.parse(path)
        suite=tree.getroot().find('testsuite'); suite.remove(list(suite)[-1])
        tree.getroot().set('tests','25'); tree.write(path)
        runs[1]['xml']=admission.member(path)
        self.update_report('gtest_process',lambda value:value.update(runs=runs))
        with self.assertRaises(admission.Rejected): self.verify()

    def test_duplicate_run_xml_or_case_cannot_inflate_gtest_count(self):
        for kind in ['same_run','same_xml_other_binary','same_case_other_xml','same_case_inside_xml']:
            with self.subTest(kind=kind):
                self.fixture()
                original=json.loads((self.root/'gtest.json').read_text())['runs'][0]
                if kind=='same_case_inside_xml':
                    path=self.root/'tests.xml'; tree=ET.parse(path); cases=list(tree.getroot().iter('testcase'))
                    cases[-1].attrib.update(cases[0].attrib); tree.write(path)
                    original['xml']=admission.member(path)
                    self.manifest['evidence']['gtest_xml']=original['xml']
                    self.update_report('strict_local',lambda value:value.update(gtest_xml=original['xml']))
                    runs=[original]
                else:
                    duplicate=copy.deepcopy(original)
                    if kind=='same_case_other_xml':
                        path=self.root/'copied.xml'; path.write_bytes((self.root/'tests.xml').read_bytes())
                        duplicate['xml']=admission.member(path)
                        duplicate['argv']=[str(self.binary),'--gtest_filter=another_filter']
                    elif kind=='same_xml_other_binary':
                        binary=self.root/'other_binary'; binary.write_bytes(b'\x7fELFdifferent test binary')
                        duplicate.update(binary=admission.member(binary),argv=[str(binary)])
                    runs=[original,duplicate]
                self.update_report('gtest_process',lambda value:value.update(runs=runs))
                with self.assertRaises(admission.Rejected): self.verify()

    def test_lossless_complete_proof_compression_and_truncation(self):
        import proof_io
        self.fixture()
        proof = admission.read_json(self.root/'proof.json')
        path = self.root/'proof.json.gz'
        member = proof_io.write_json(path, proof)
        self.update_report('continuous', lambda row: row.update(
            proof=member, replay=dict(row['replay'], proof_sha256=member['sha256'])))
        self.verify()
        path.write_bytes(path.read_bytes()[:-5])
        member = admission.member(path)
        self.update_report('continuous', lambda row: row.update(
            proof=member, replay=dict(row['replay'], proof_sha256=member['sha256'])))
        with self.assertRaises(admission.Rejected): self.verify()

    def test_original_four_hex_endpoint_requires_both_exact_bounds_at_packet_end(self):
        interval=make_interval(112)
        for endpoint in [interval(0,1).exact(),interval(1,2).exact(),['1','1'],
                         ['not-hex','0x1','0x1','0x1'],['0x1','0x0','0x1','0x1']]:
            with self.subTest(endpoint=endpoint):
                self.fixture()
                proof=admission.read_json(self.root/'proof.json')
                proof.pop('proof_sha256'); proof['proven_through']=endpoint
                proof['proof_sha256']=admission.canonical_digest(proof)
                member=self.save('proof.json',proof)
                self.update_report('continuous',lambda row:row.update(
                    proof=member,replay=dict(row['replay'],proof_sha256=member['sha256'])))
                with self.assertRaises(admission.Rejected): self.verify()

    def test_version_or_source_member_change_invalidates_evidence(self):
        for kind in ['binary', 'source_input.json']:
            with self.subTest(kind=kind):
                self.fixture()
                path = self.binary if kind == 'binary' else self.root/kind
                original = path.read_bytes()
                path.write_bytes(original+b'changed')
                with self.assertRaises(admission.Rejected): self.verify()
                path.write_bytes(original)

    def test_config_generator_and_symbolic_runtime_member_changes_are_rejected(self):
        for name in ['canonical_config.json','landing_generator.py','model_generator.py','casadi_runtime.so']:
            with self.subTest(name=name):
                path=self.root/name; path.write_bytes(b'original canonical dependency')
                self.versions[:]=sorted([self.binary,path],key=str)
                self.fixture()
                self.verify()
                path.write_bytes(b'changed canonical dependency')
                with self.assertRaises(admission.Rejected): self.verify()

    def test_raw_request_omitted_from_report_is_detected_by_actual_member_reconstruction(self):
        case,frozen,ledger=self.functional_case()
        (case/'method_3_scene_0_tick_999_request.json').write_text('{}\n')
        with self.assertRaises(admission.Rejected):
            admission.verify_functional_case(case,self.root,self.binary,frozen,ledger)

    def test_pass_boolean_cannot_replace_complete_continuous_proof(self):
        self.fixture()
        self.update_report('continuous', lambda value:value.update(proof=self.save('bool.json', dict(pass_=True))))
        with self.assertRaises(admission.Rejected): self.verify()

    def test_unrelated_short_positive_fixture_cannot_replace_fixed_original_packet(self):
        self.fixture()
        with patch.object(admission,'ORIGINAL_CONTINUOUS_PACKET_SHA256','0'*64):
            with self.assertRaises(admission.Rejected): self.verify()

    def test_source_original_counterexample_and_original_threshold_are_required(self):
        for mutation in [dict(tick114_original_gap=1e-10), dict(tick131_green_gap=1.1e-9),
                         dict(requests=131), dict(reader_counts=dict(observations=132, publications=20))]:
            with self.subTest(mutation=mutation):
                self.fixture(); self.update_report('source_checks', lambda value:value.update(mutation))
                with self.assertRaises(admission.Rejected): self.verify()

    def test_failure_skipped_and_missing_strict_test_cannot_pass_xml(self):
        for replacement in ['<failure/>', '<skipped/>', '<error/>']:
            with self.subTest(replacement=replacement):
                self.fixture()
                path = self.root/'tests.xml'
                path.write_text(path.read_text().replace('</testsuite>',replacement+'</testsuite>'))
                self.manifest['evidence']['gtest_xml'] = admission.member(path)
                self.path.write_text(json.dumps(self.manifest))
                with self.assertRaises(admission.Rejected): self.verify()

    def test_wrong_root_ledger_freeze_or_preflight_is_rejected(self):
        for key, value in [('run_root', str(self.root.parent)), ('original_ledger_sha256','0'*64),
                           ('authorization_preflight_sha256','0'*64), ('schema','pass')]:
            with self.subTest(key=key):
                self.fixture(); self.manifest[key]=value; self.path.write_text(json.dumps(self.manifest))
                with self.assertRaises(admission.Rejected): self.verify()

    def test_review_must_cover_frozen_version_and_python_exit_must_be_zero(self):
        for role, change in [('review', lambda value:value.update(reviewed_members=[])),
                             ('gtest_process', lambda value:value['runs'][0].update(exit_code=1)),
                             ('python_tests', lambda value:value['commands'][0].update(exit_code=7)),
                             ('controller', lambda value:value.update(inputs=[]))]:
            with self.subTest(role=role):
                self.fixture(); self.update_report(role, change)
                with self.assertRaises(admission.Rejected): self.verify()

    def test_reference_escape_symlink_and_nonfinite_json_are_rejected(self):
        self.fixture()
        original = self.root/'test.log'
        link = self.root/'log_link'; link.symlink_to(original)
        self.update_report('python_tests', lambda value:value['commands'][0].update(log=dict(
            path=str(link), bytes=original.stat().st_size, sha256=admission.sha256(original))))
        with self.assertRaises(admission.Rejected): self.verify()
        self.path.write_text('{"value":NaN}')
        with self.assertRaises(admission.Rejected): self.verify()

    def functional_case(self, attempt=4):
        self.fifth_fixture() if attempt == 5 else self.fixture()
        frozen = self.verify(attempt=attempt)
        case = self.root/'case'; case.mkdir(exist_ok=True)
        for path in case.iterdir(): path.unlink()
        command = dict(mode='diagnostic', cwd=str(case), attempt=attempt,
                       deadline_utc=(datetime.now(timezone.utc)+timedelta(hours=1)).isoformat(),
                       binary_sha256=admission.sha256(self.binary), prerequisites=frozen)
        (case/'command.json').write_text(json.dumps(command))
        (case/'actual.log').write_text('original process\n')
        (case/'actual.gtest.xml').write_text('<testsuites><testsuite><testcase name="CausalDiagnostic"/></testsuite></testsuites>')
        for name in ['runner_result.json','source_frames.jsonl','source_timing.jsonl','proof_results.jsonl']:
            (case/name).write_text('{}\n')
        for suffix in ['_contact_input.json','_contact_summary.json','_contact_steps.jsonl','_events.jsonl',
                       '_summary.json','_contact_cycle_timing.csv','_dwell_points.csv','_native.csv','_steps.jsonl']:
            (case/('method_3_scene_0'+suffix)).write_text('{}\n')
        process = dict(schema='observed_static_process_result_v1',mode='diagnostic',
            frozen_version_unchanged=True,exit_code=0, proof_worker_exit_code=0, process_terminated=False,
            proof_worker_terminated=False, binary_sha256=command['binary_sha256'],
            started_utc=datetime.now(timezone.utc).isoformat(),finished_utc=datetime.now(timezone.utc).isoformat(),
            deadline_utc=command['deadline_utc'],stop_reason=None,
            log_sha256=admission.sha256(case/'actual.log'), evidence_status='COMPLETE_PREFIX')
        (case/'process_result.json').write_text(json.dumps(process))
        members = [dict(name=p.name,bytes=p.stat().st_size,sha256=admission.sha256(p)) for p in sorted(case.iterdir())]
        raw = dict(schema='observed_static_raw_case_identity_v1',case_identity=admission.canonical_digest(members),
            provenance='ORIGINAL_SIMULTANEOUS_RAW_CASE_FILES',members=members,bytes=sum(v['bytes'] for v in members))
        (case/'acceptance_case_identity.json').write_text(json.dumps(raw))
        report = dict(schema='observed_static_full_functional_acceptance_v1',case_identity=raw['case_identity'],
            raw_case_identity_manifest=raw,offline_static_functional_pass=True,
            stages={name:dict(status='PASS',case_identity=raw['case_identity']) for name in
                    ['source','nmpc','capture','physical','continuous','upstream']},
            first_contact_window_pass=True,continuous_dwell_pass=True,
            reader_sha256=admission.sha256(admission.HERE/'evaluate_full_static.py'))
        report['stages']['upstream']['original_exit_code']=0
        self.unit_sidecar(case,report)
        (case/'functional_acceptance.json').write_text(json.dumps(report))
        (case/'functional_evaluation.log').write_text('independent reader\n')
        (case/'functional_evaluation_process.json').write_text(json.dumps(dict(
            schema='observed_static_evaluation_process_v1',exit_code=0,process_terminated=False,stop_reason=None,
            mode='diagnostic',reader_version_unchanged=True,
            started_utc=datetime.now(timezone.utc).isoformat(),finished_utc=datetime.now(timezone.utc).isoformat(),
            deadline_utc=command['deadline_utc'],
            argv=[str(Path(admission.sys.executable)),'-B',str(admission.HERE/'evaluate_full_static.py'),
                  '--case',str(case),'--output',str(case/'functional_acceptance.json')],
            reader_sha256=report['reader_sha256'],output_sha256=admission.sha256(case/'functional_acceptance.json'),
            log_sha256=admission.sha256(case/'functional_evaluation.log'))))
        registrations = [dict(attempt=i) for i in range(1,attempt)] + [dict(attempt=attempt,output=str(case),prerequisites=frozen)]
        return case, frozen, registrations

    def unit_sidecar(self,case,report,proof=None):
        """只有同形身份的微型unit证明；不运行或声称实际轨迹数学通过。"""
        import proof_io
        if proof is None:
            proof=dict(schema='observed_static_full_trajectory_proof_v1',case_identity=report['case_identity'],
                packet_sha256='d'*64,full_model_trajectory_enclosure_proven=True,segments=[dict(a=0,b=1)])
        proof=dict(proof); proof.pop('proof_sha256',None)
        proof['proof_sha256']=admission.canonical_digest(proof)
        path=case/'functional_acceptance.trajectory.json.gz'
        if path.exists(): path.unlink()
        stored=proof_io.write_json(path,proof)
        report['stages']['continuous'].update(continuous_packet_sha256=proof['packet_sha256'],
            continuous_proof_sha256=admission.canonical_digest(proof),
            trajectory_proof_reference=dict(stored,case_identity=proof['case_identity'],
                proof_sha256=proof['proof_sha256'],complete_lossless_evidence=True))
        return proof

    def seal_functional_report(self,case,report):
        (case/'functional_acceptance.json').write_text(json.dumps(report))
        path=case/'functional_evaluation_process.json'; value=json.loads(path.read_text())
        value['output_sha256']=admission.sha256(case/'functional_acceptance.json')
        path.write_text(json.dumps(value))

    def test_complete_lossless_continuous_sidecar_is_bound_without_math_reexecution(self):
        case,frozen,ledger=self.functional_case()
        self.assertTrue(hasattr(admission,'verify_continuous_reference'),'continuous sidecar verifier is missing')
        report=admission.read_json(case/'functional_acceptance.json')
        proof=admission.verify_continuous_reference(case,report)
        self.assertEqual(proof,admission.read_json(case/'functional_acceptance.trajectory.json.gz'))
        admission.verify_functional_case(case,self.root,self.binary,frozen,ledger)

    def test_missing_truncated_or_self_rehashed_continuous_sidecar_cannot_grant_functional_pass(self):
        import proof_io
        for kind in ['missing_reference','missing_file','truncated','changed_payload','rehashed_payload',
                     'wrong_case','wrong_proof_hash','wrong_packet_hash','wrong_stage_proof_hash',
                     'empty_segments','incomplete','outside_case','symlink']:
            with self.subTest(kind=kind):
                case,frozen,ledger=self.functional_case()
                report=admission.read_json(case/'functional_acceptance.json')
                stage=report['stages']['continuous']; ref=stage['trajectory_proof_reference']
                path=Path(ref['path']); proof=admission.read_json(path)
                if kind=='missing_reference': stage.pop('trajectory_proof_reference')
                elif kind=='missing_file': path.unlink()
                elif kind=='truncated':
                    path.write_bytes(path.read_bytes()[:-5]); ref.update(admission.member(path))
                elif kind=='changed_payload':
                    proof['segments'][0]['b']=2; path.unlink(); ref.update(proof_io.write_json(path,proof))
                elif kind=='rehashed_payload':
                    original=stage['continuous_proof_sha256']; proof['segments'][0]['b']=2
                    self.unit_sidecar(case,report,proof); stage['continuous_proof_sha256']=original
                elif kind=='wrong_case':
                    proof['case_identity']='0'*64; self.unit_sidecar(case,report,proof)
                elif kind=='wrong_proof_hash': ref['proof_sha256']='0'*64
                elif kind=='wrong_packet_hash': stage['continuous_packet_sha256']='0'*64
                elif kind=='wrong_stage_proof_hash': stage['continuous_proof_sha256']='0'*64
                elif kind=='empty_segments':
                    proof['segments']=[]; self.unit_sidecar(case,report,proof)
                elif kind=='incomplete':
                    proof['full_model_trajectory_enclosure_proven']=False; self.unit_sidecar(case,report,proof)
                elif kind=='outside_case':
                    outside=self.root/'outside_trajectory.json.gz'; outside.write_bytes(path.read_bytes())
                    ref.update(admission.member(outside))
                else:
                    link=case/'trajectory_link.json.gz'; link.symlink_to(path)
                    ref['path']=str(link)
                self.seal_functional_report(case,report)
                with self.assertRaises(admission.Rejected):
                    admission.verify_functional_case(case,self.root,self.binary,frozen,ledger)

    def reseal_raw(self,case):
        excluded={'acceptance_case_identity.json','functional_acceptance.json','functional_evaluation.log',
                  'functional_evaluation_process.json','functional_acceptance.trajectory.json.gz'}
        members=[dict(name=p.name,bytes=p.stat().st_size,sha256=admission.sha256(p))
                 for p in sorted(case.iterdir()) if p.name not in excluded]
        raw=dict(schema='observed_static_raw_case_identity_v1',case_identity=admission.canonical_digest(members),
            provenance='ORIGINAL_SIMULTANEOUS_RAW_CASE_FILES',members=members,bytes=sum(v['bytes'] for v in members))
        (case/'acceptance_case_identity.json').write_text(json.dumps(raw))
        path=case/'functional_acceptance.json'; report=json.loads(path.read_text())
        report.update(raw_case_identity_manifest=raw,case_identity=raw['case_identity'])
        for stage in report['stages'].values(): stage['case_identity']=raw['case_identity']
        self.unit_sidecar(case,report)
        path.write_text(json.dumps(report))
        path=case/'functional_evaluation_process.json'; evaluation=json.loads(path.read_text())
        evaluation['output_sha256']=admission.sha256(case/'functional_acceptance.json')
        path.write_text(json.dumps(evaluation))

    def test_missing_full_raw_member_cannot_be_hidden_by_resealed_pass_manifest(self):
        for suffix in ['_contact_input.json','_contact_summary.json','_contact_steps.jsonl','_events.jsonl',
                       '_summary.json','_contact_cycle_timing.csv','_dwell_points.csv','_native.csv','_steps.jsonl']:
            with self.subTest(suffix=suffix):
                case,frozen,ledger=self.functional_case()
                (case/('method_3_scene_0'+suffix)).unlink()
                self.reseal_raw(case)
                with self.assertRaises(admission.Rejected):
                    admission.verify_functional_case(case,self.root,self.binary,frozen,ledger)

    def test_successful_process_and_reader_seals_must_be_inside_original_deadline(self):
        for role in ['process','evaluation','process_stop','evaluation_stop','deadline']:
            with self.subTest(role=role):
                case,frozen,ledger=self.functional_case()
                path=case/('process_result.json' if role.startswith('process') else 'functional_evaluation_process.json')
                value=json.loads(path.read_text())
                if role.endswith('_stop'): value['stop_reason']='BLOCKED_BUDGET'
                elif role=='deadline': value['deadline_utc']=(datetime.now(timezone.utc)+timedelta(hours=2)).isoformat()
                else: value['finished_utc']=(datetime.fromisoformat(value['deadline_utc'])+timedelta(seconds=1)).isoformat()
                path.write_text(json.dumps(value))
                if role.startswith('process'): self.reseal_raw(case)
                with self.assertRaises(admission.Rejected):
                    admission.verify_functional_case(case,self.root,self.binary,frozen,ledger)

    def test_strict_gate_accepts_only_same_registered_case_and_sealed_independent_reader(self):
        case, frozen, ledger = self.functional_case()
        result = admission.verify_functional_case(case,self.root,self.binary,frozen,ledger)
        self.assertEqual(result['functional_binary_sha256'],admission.sha256(self.binary))
        self.assertEqual(result['functional_acceptance_sha256'],admission.sha256(case/'functional_acceptance.json'))
        for kind in ['reader_exit','reader_version','fourth_case','raw_log','source_stage','process_exit']:
            with self.subTest(kind=kind):
                case, frozen, ledger = self.functional_case()
                if kind == 'fourth_case': ledger[-1]['output']=str(self.root/'other')
                elif kind == 'raw_log': (case/'actual.log').write_text('changed')
                else:
                    path = case/({'reader_exit':'functional_evaluation_process.json',
                        'reader_version':'functional_evaluation_process.json',
                        'source_stage':'functional_acceptance.json','process_exit':'process_result.json'}[kind])
                    value = json.loads(path.read_text())
                    if kind == 'reader_exit': value['exit_code']=7
                    elif kind == 'reader_version': value['reader_version_unchanged']=False
                    elif kind == 'source_stage': value['stages']['source']['status']='FAIL'
                    else: value['exit_code']=1
                    path.write_text(json.dumps(value))
                with self.assertRaises(admission.Rejected):
                    admission.verify_functional_case(case,self.root,self.binary,frozen,ledger)
                for path in case.iterdir(): path.unlink()

    def test_strict_completion_and_realtime_pass_are_separate_validated_fields(self):
        self.assertTrue(hasattr(admission,'verify_strict_report'),'strict report validation is missing')
        with self.assertRaises(admission.Rejected):
            admission.verify_strict_report(self.root,admission.sha256(self.binary),dict(
                schema='observed_static_strict_acceptance_v1',strict_timing_run_complete=True,
                static_realtime_gate_pass=True))


    def fifth_fixture(self):
        self.fixture()
        self.manifest.update(schema='observed_static_fifth_prerequisites_v1',
            original_ledger_sha256='0c24f3522a3416ea62369d09992674a8520e90cb5c50ea26642903b3e695a5e6')
        receipt=admission.read_json(self.root/'source_receipt.json')
        receipt.pop('artifact_sha256')
        receipt.update(sequence=148,counts=dict(observations=149,publications=38,
                       continuous_cells=7600,full_current_problems=10450))
        receipt['artifact_sha256']=admission.canonical_digest(receipt)
        ref=self.save('source_receipt.json',receipt)
        self.manifest['evidence']['source_receipt']=ref
        source=admission.read_json(self.root/'source_checks.json')
        source.update(requests=149,ready_frames=38,reader_counts=receipt['counts'],
            all149_observation_body_inputs_exact_bits_types=True,
            all10450_current_problems_independently_rebuilt=True,
            tick148_original_gap=1.1801160907862207e-9,tick148_green_gap=2.6480987541654954e-14,
            receipt_artifact_sha256=receipt['artifact_sha256'],receipt_sha256=ref['sha256'])
        self.manifest['evidence']['source_checks']=self.save('source_checks.json',source)
        index=admission.read_json(self.root/'source_manifest.json')
        index['files'][-1]=dict(path='source_receipt.json',bytes=ref['bytes'],sha256=ref['sha256'])
        self.manifest['evidence']['source_manifest']=self.save('source_manifest.json',index)
        self.path.write_text(json.dumps(self.manifest))

    def test_fifth_requires_full_149_prefix_and_fixed_four_entry_ledger(self):
        self.fifth_fixture()
        self.verify(attempt=5)
        for change in [dict(requests=132),dict(ready_frames=21),dict(tick148_original_gap=1e-10),
                       dict(tick148_green_gap=1.1e-9),
                       dict(all10450_current_problems_independently_rebuilt=False)]:
            with self.subTest(change=change):
                self.fifth_fixture()
                self.update_report('source_checks',lambda row:row.update(change))
                with self.assertRaises(admission.Rejected): self.verify(attempt=5)
        self.fifth_fixture()
        with self.assertRaises(admission.Rejected):
            admission.verify_prerequisites(self.path,self.root,self.binary,'b'*64,
                admission.ORIGINAL_LEDGER_SHA256,attempt=5)

    def test_fourth_evidence_cannot_admit_fifth_or_sixth(self):
        self.fixture()
        with self.assertRaises(admission.Rejected): self.verify(attempt=5)
        self.fifth_fixture()
        with self.assertRaises(admission.Rejected): self.verify(attempt=4)
        with self.assertRaises(admission.Rejected): self.verify(attempt=6)

    def test_fifth_functional_case_is_bound_to_fifth_registration_and_version(self):
        case,frozen,ledger=self.functional_case(attempt=5)
        admission.verify_functional_case(case,self.root,self.binary,frozen,ledger,attempt=5)
        for rows,identity in [(ledger[:-1],frozen),(ledger+[dict(attempt=6)],frozen),
                              (ledger,dict(frozen,version_digest='0'*64))]:
            with self.subTest(rows=len(rows),identity=identity):
                with self.assertRaises(admission.Rejected):
                    admission.verify_functional_case(case,self.root,self.binary,identity,rows,attempt=5)
        with self.assertRaises(admission.Rejected):
            admission.verify_functional_case(case,self.root,self.binary,frozen,ledger,attempt=4)



class RuntimeFreezeTest(unittest.TestCase):
    def test_runtime_freeze_includes_stdlib_math_and_numerical_dynamic_dependencies(self):
        self.assertIsNotNone(admission)
        paths = admission.version_paths(Path('/usr/bin/true'))
        self.assertEqual(paths,sorted(set(paths),key=str))
        self.assertTrue(Path(json.__file__).resolve() in paths, 'the Python standard library is missing')
        self.assertTrue(any(path.name.startswith('_multiarray_umath') and '.so' in path.name for path in paths))
        self.assertTrue(any(path.name.startswith('libm.so') for path in paths))

    def test_canonical_math_config_scripts_and_pinned_symbolic_runtime_are_members(self):
        paths=set(admission.version_paths(Path('/usr/bin/true')))
        root=admission.HERE.parents[3]
        required=[root/'src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json',
            root/'scripts/generate_terminal_landing_ocp.py',root/'scripts/generate_terminal_nmpc_model.py',
            root/'build/terminal_nmpc_readiness_20260918/venv/lib/python3.10/site-packages/casadi/casadi.py',
            root/'build/terminal_nmpc_readiness_20260918/deps/acados/interfaces/acados_template/acados_template/acados_model.py']
        self.assertTrue(all(path.is_file() for path in required),'canonical runtime fixture paths are missing')
        self.assertTrue(all(path.resolve() in paths for path in required),'actual canonical math inputs are not frozen')
        self.assertTrue(any(path.name=='_casadi.so' for path in paths),'actual CasADi extension is missing')
        self.assertTrue(any(path.name=='libcasadi.so.3.7' for path in paths),'loaded CasADi core DSO is missing')
        self.assertTrue(any(path.name=='matplotlibrc' for path in paths),'actual Matplotlib read input is missing')



if __name__ == '__main__': unittest.main()

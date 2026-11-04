"""明确获准的第4/5次及唯一strict入口的只读证据门；不生成准入凭据或修改账本。"""
from fractions import Fraction
from datetime import datetime
import hashlib
import importlib.util
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import sysconfig
import xml.etree.ElementTree as ET

from dyadic_interval import make_interval

import proof_io

HERE = Path(__file__).resolve().parent
ORIGINAL_LEDGER_SHA256 = '03e563817d841ae92c0a7c8cede9151d787db6a92205df72d999df5f613065a7'
FOUR_ATTEMPT_LEDGER_SHA256 = '0c24f3522a3416ea62369d09992674a8520e90cb5c50ea26642903b3e695a5e6'
ORIGINAL_CONTINUOUS_PACKET_SHA256 = '57b84a49a1c07789048e77dca837eed8098fb3bda6d44229cdd521d3035ccc7e'
CONTROLLER_CORRUPTIONS = {'matrix', 'four_foot_constants', 'minimum_foot', 'source_model',
    'interval', 'missing_monotone_parent', 'wrong_actual_command', 'wrong_target', 'wrong_window',
    'wrong_primal', 'locked_foot', 'problem_foot', 'top_holds', 'continuous_holds', 'first_hold',
    'appended_preload', 'candidate_holds'}
STRICT_TESTS = {'OnlyExplicitDiagnosticCanBypassOriginalDeadlines',
    'DoesNotAdvanceBeforeStartAndKeepsExactHistoricalGrid',
    'DelayedSixtyMillisecondResultCannotResetActualCache',
    'CannotAdoptBeforeActualWallStateIsProven',
    'TerminalRequiresCurrentStateInsideOriginalExecutionBall', 'CaptureFixesOneSecondEndAndCannotBeChanged',
    'ActualHoldBoundaryRefreshesOldBeforeHistoricalSample',
    'TraceExceptionStopsThreadAndPreservesFailureWithoutReset'}


class Rejected(ValueError):
    pass


def need(condition, reason):
    if not condition: raise Rejected(reason)


def sha256(path):
    value = hashlib.sha256()
    with Path(path).open('rb') as stream:
        for block in iter(lambda: stream.read(1048576), b''): value.update(block)
    return value.hexdigest()


def canonical_digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, separators=(',', ':'),
                                     allow_nan=False).encode()).hexdigest()


def read_json(path):
    def invalid(value): raise Rejected('NONFINITE_JSON: '+value)
    def finite(value):
        if isinstance(value, float): need(math.isfinite(value), 'NONFINITE_JSON_NUMBER')
        elif isinstance(value, dict):
            for item in value.values(): finite(item)
        elif isinstance(value, list):
            for item in value: finite(item)
    try:
        value = proof_io.read_json(path, parse_constant=invalid)
        finite(value)
        return value
    except (OSError, json.JSONDecodeError) as error:
        raise Rejected('INVALID_JSON_MEMBER: '+str(path)) from error


def member(path):
    path = Path(path).resolve(strict=True)
    return dict(path=str(path), bytes=path.stat().st_size, sha256=sha256(path))


def check_member(value, root=None):
    need(isinstance(value, dict) and set(value) == {'path', 'bytes', 'sha256'}, 'INVALID_MEMBER_REFERENCE')
    path = Path(value['path'])
    need(path.is_absolute() and path.is_file() and not path.is_symlink() and path == path.resolve(),
         'NONREGULAR_OR_SYMLINK_MEMBER: '+str(path))
    need(root is None or path.is_relative_to(root), 'EVIDENCE_OUTSIDE_RUN_ROOT: '+str(path))
    need(type(value['bytes']) is int and value['bytes'] >= 0 and
         re.fullmatch('[0-9a-f]{64}', value['sha256']) is not None, 'INVALID_MEMBER_SIZE_OR_SHA256')
    need(path.stat().st_size == value['bytes'] and sha256(path) == value['sha256'],
         'MEMBER_IDENTITY_CHANGED: '+str(path))
    return path


def canonical_runtime_paths():
    """只读import原canonical依赖；不构造OCP或solver，收集真实Python/DSO闭包。"""
    probe = r'''
import importlib.util, json, os, sys
from pathlib import Path
reads = set()
def readonly(event, args):
    if event == 'open':
        path, mode, flags = args
        if ((isinstance(mode,str) and any(v in mode for v in 'wax+')) or
            (isinstance(flags,int) and flags & (os.O_WRONLY|os.O_RDWR|os.O_CREAT|os.O_TRUNC|os.O_APPEND))):
            raise RuntimeError('READONLY_RUNTIME_PROBE_OPEN: '+str(path))
        if isinstance(path,str): reads.add(path)
    if event in {'os.remove','os.rename','os.rmdir','os.chmod','os.chown','os.link','os.symlink',
                 'os.truncate','os.utime','os.setxattr','os.removexattr'}:
        raise RuntimeError('READONLY_RUNTIME_PROBE_MUTATION: '+event)
    if event == 'os.mkdir' and not Path(args[0]).is_dir():
        raise RuntimeError('READONLY_RUNTIME_PROBE_MKDIR: '+str(args[0]))
sys.addaudithook(readonly)
import numpy, mpmath
root = Path(sys.argv[1]); dependency = root/'build/terminal_nmpc_readiness_20260918'
for path in reversed([dependency/'venv/lib/python3.10/site-packages',
                     dependency/'deps/acados/interfaces/acados_template',root/'scripts']):
    sys.path.insert(0,str(path))
import casadi, generate_terminal_landing_ocp, matplotlib
if casadi.__version__ != '3.6.7': raise RuntimeError('ORIGINAL_CASADI_VERSION_CHANGED')
paths, loadables, packages = set(), set(), set()
for name, module in list(sys.modules.items()):
    filename = getattr(module,'__file__',None)
    if filename and Path(filename).is_file():
        path = Path(filename).resolve(); paths.add(path)
        if path.suffix == '.pyc': paths.add(Path(importlib.util.source_from_cache(str(path))).resolve(strict=True))
        if '.so' in path.name: loadables.add(path)
    if '.' not in name: packages.update(Path(path) for path in getattr(module,'__path__',[]))
for directory in packages:
    paths.update(path.resolve() for path in directory.rglob('*.py') if path.is_file())
for line in Path('/proc/self/maps').read_text().splitlines():
    if '.so' in line and line.endswith(' (deleted)'): raise RuntimeError('DELETED_LOADED_RUNTIME_DEPENDENCY')
    filename = line.split()[-1]
    if filename.startswith('/') and '.so' in Path(filename).name: paths.add(Path(filename).resolve(strict=True))
paths.add((Path(matplotlib.get_data_path())/'matplotlibrc').resolve(strict=True))
paths.add(Path(matplotlib.matplotlib_fname()).resolve(strict=True))
for filename in reads:
    path = Path(filename)
    if path.is_file() and not path.as_posix().startswith('/proc/'):
        paths.add(path.resolve())
        if path.suffix == '.pyc': paths.add(Path(importlib.util.source_from_cache(str(path))).resolve(strict=True))
print(json.dumps(dict(paths=sorted(map(str,paths)),loadables=sorted(map(str,loadables)))))
'''
    root = HERE.parents[3]
    result = subprocess.run([sys.executable,'-B','-c',probe,str(root)],capture_output=True,text=True,
                            env=dict(os.environ,PYTHONDONTWRITEBYTECODE='1'),timeout=30)
    need(result.returncode == 0, 'CANONICAL_RUNTIME_IMPORT_CLOSURE_FAILED: '+result.stderr[-2000:])
    try: value = json.loads(result.stdout)
    except ValueError as error: raise Rejected('INVALID_CANONICAL_RUNTIME_CLOSURE') from error
    paths = {Path(path).resolve(strict=True) for path in value['paths']}
    loadables = {Path(path).resolve(strict=True) for path in value['loadables']}
    for path in [root/'src/aruco_precision_landing_cpp/config/terminal_nmpc_synthetic_development.json',
                 root/'scripts/generate_terminal_landing_ocp.py',root/'scripts/generate_terminal_nmpc_model.py',
                 HERE.parent/'terminal_nmpc_offline/test_landing_contract.py']:
        need(path.is_file(), 'MISSING_CANONICAL_MATHEMATICAL_INPUT: '+str(path))
        paths.add(path.resolve())
    return paths, loadables


def version_paths(binary):
    """冻结包内数学/控制源、Python实现和两个ELF的实际动态依赖。"""
    paths = {Path(binary).resolve(), Path(sys.executable).resolve()}
    need(all((HERE/name).is_file() for name in ['run_static.py','acceptance_admission.py',
        'evaluate_full_static.py','evaluate_strict.py','verify_source.py','continuous_trajectory_reference.py',
        'verify_full_dwell.py','dyadic_interval.py','runtime_mode.hpp','strict_plant.hpp']),
        'MISSING_REQUIRED_ACCEPTANCE_OR_STRICT_RUNTIME_FILE')
    loadables = set(paths)
    canonical_paths, canonical_loadables = canonical_runtime_paths()
    paths.update(canonical_paths); loadables.update(canonical_loadables)
    for directory, children, files in os.walk(sysconfig.get_path('stdlib')):
        children[:] = [name for name in children if name not in {'site-packages','dist-packages','__pycache__'}]
        for name in files:
            path = Path(directory)/name
            if path.suffix == '.py' or '.so' in name:
                paths.add(path.resolve())
                if '.so' in name: loadables.add(path.resolve())
    for path in HERE.parents[1].rglob('*'):
        if path.is_file() and (path.suffix in {'.py', '.hpp', '.cpp', '.h', '.c', '.cmake'} or
                               path.name == 'CMakeLists.txt'):
            paths.add(path.resolve())
    for name in ('numpy', 'mpmath'):
        spec = importlib.util.find_spec(name)
        need(spec is not None and spec.origin is not None, 'MISSING_PYTHON_RUNTIME: '+name)
        package = Path(spec.origin).resolve().parent
        for directory in (package, package.parent/(name+'.libs')):
            if directory.exists():
                paths.update(p.resolve() for p in directory.rglob('*')
                             if p.is_file() and (p.suffix == '.py' or '.so' in p.name))
                loadables.update(p.resolve() for p in directory.rglob('*') if p.is_file() and '.so' in p.name)
    for executable in sorted(loadables,key=str):
        with executable.open('rb') as stream: need(stream.read(4) == b'\x7fELF', 'REAL_ELF_REQUIRED')
        result = subprocess.run(['ldd', str(executable)], capture_output=True, text=True, timeout=10)
        need(result.returncode == 0 and 'not found' not in result.stdout, 'UNRESOLVED_RUNTIME_DEPENDENCY')
        paths.update(Path(name).resolve(strict=True) for name in re.findall(r'(/[^\s()]+)', result.stdout))
    return sorted(paths, key=str)


def version_members(binary):
    return [member(path) for path in version_paths(binary)]


def review_paths():
    repository = HERE.parents[3]
    kernel = HERE.parent/'contact_reoptimized_support_offline'
    paths = {kernel/'reoptimized_support.cpp', kernel/'reoptimized_support_test.cpp'}
    for argv in [['git','diff','--name-only','--diff-filter=ACMRTUXB','HEAD','--',str(HERE)],
                 ['git','ls-files','--others','--exclude-standard','--',str(HERE)]]:
        result = subprocess.run(argv, cwd=repository, capture_output=True, text=True, timeout=10)
        need(result.returncode == 0, 'REVIEW_SOURCE_LIST_FAILED')
        paths.update((repository/name).resolve() for name in result.stdout.splitlines()
                     if Path(name).suffix in {'.py','.hpp','.cpp','.h','.c'})
    return sorted(paths, key=str)


def check_xml(path, minimum=1, strict=False):
    tree = ET.parse(path).getroot()
    cases = list(tree.iter('testcase'))
    need(len(cases) >= minimum and all(not list(tree.iter(tag)) for tag in ['failure', 'error', 'skipped']),
         'GTEST_FAILURE_SKIPPED_OR_INCOMPLETE')
    for node in tree.iter():
        need(all(int(node.attrib.get(key, 0)) == 0 for key in ['failures', 'errors', 'disabled', 'skipped']),
             'GTEST_NONZERO_FAILURE_OR_SKIPPED_COUNT')
    if strict:
        names = {case.attrib.get('name') for case in cases if case.attrib.get('classname') == 'ObservedStrictPlant'}
        need(STRICT_TESTS <= names, 'MISSING_REAL_STRICT_PLANT_LOCAL_CHECK')
    return len(cases)


def verify_prerequisites(path, root, binary, preflight_sha256, ledger_prefix_sha256, attempt=4):
    """全部成员先验身份与结构通过后才返回冻结身份；失败保持runner未登记。"""
    try:
        root, binary, path = Path(root).resolve(), Path(binary).resolve(), Path(path).resolve(strict=True)
        need(path.is_relative_to(root), 'PREREQUISITES_OUTSIDE_RUN_ROOT')
        value = read_json(path)
        need(attempt in (4,5), 'UNAUTHORIZED_PREREQUISITE_ATTEMPT')
        expected_schema = 'observed_static_fourth_prerequisites_v1' if attempt == 4 else 'observed_static_fifth_prerequisites_v1'
        expected_ledger = ORIGINAL_LEDGER_SHA256 if attempt == 4 else FOUR_ATTEMPT_LEDGER_SHA256
        need(value['schema'] == expected_schema and
             Path(value['run_root']).resolve() == root, 'WRONG_PREREQUISITES_SCHEMA_OR_ROOT')
        need(value['authorization_preflight_sha256'] == preflight_sha256 and
             value['original_ledger_sha256'] == ledger_prefix_sha256 == expected_ledger,
             'ORIGINAL_LEDGER_OR_AUTHORIZATION_CHANGED')
        need(check_member(value['binary']) == binary, 'FROZEN_BINARY_MISMATCH')
        versions = value['version_members']
        need([str(check_member(row)) for row in versions] == [str(p) for p in version_paths(binary)],
             'INCOMPLETE_OR_REORDERED_RUNTIME_VERSION_MEMBERS')
        version_digest = canonical_digest(versions)
        binary_sha = value['binary']['sha256']
        evidence = value['evidence']
        expected = {'source_checks', 'source_manifest', 'source_receipt', 'gtest_xml', 'gtest_process', 'python_tests',
                    'continuous', 'controller', 'strict_local', 'review'}
        need(set(evidence) == expected, 'INCOMPLETE_PREREQUISITE_EVIDENCE')
        paths = {name:check_member(row, root) for name,row in evidence.items()}
        reports = {name:read_json(p) for name,p in paths.items() if name != 'gtest_xml'}
        for name in ['gtest_process', 'python_tests', 'continuous', 'controller', 'strict_local', 'review']:
            report = reports[name]
            schema = {'gtest_process':'gtest','python_tests':'python', 'continuous':'continuous', 'controller':'controller',
                      'strict_local':'strict_local_checks', 'review':'prerequisite_review'}[name]
            suffix = '_prerequisites' if name in ['gtest_process','python_tests', 'continuous', 'controller'] else ''
            need(report['schema'] == 'observed_static_'+schema+suffix+'_v1' and
                 report['binary_sha256'] == binary_sha and report['version_digest'] == version_digest,
                 'PREREQUISITE_VERSION_OR_SCHEMA_MISMATCH: '+name)
        source, receipt, index = (reports[name] for name in ['source_checks','source_receipt','source_manifest'])
        # 两次授权绑定各自已独立重建的完整前缀；第五次不能借用旧131帧回执。
        counts = (dict(observations=132,publications=21,continuous_cells=4200,full_current_problems=5775)
                  if attempt == 4 else
                  dict(observations=149,publications=38,continuous_cells=7600,full_current_problems=10450))
        flags = (['all132_observation_body_inputs_exact_bits_types','all5775_semantic_physical_models_exact_bits_types']
                 if attempt == 4 else
                 ['all149_observation_body_inputs_exact_bits_types','all10450_current_problems_independently_rebuilt'])
        need(source['status'] == 'PASS_LOCAL_NUMERICAL_AND_FULL_CAUSAL_PREFIX_MATH' and
             source['requests'] == counts['observations'] and source['ready_frames'] == counts['publications'] and
             source['reader_exit_code'] == 0 and
             all(source[key] is True for key in flags+['source_files_immutable_during_reader']),
             'SOURCE_FULL_PREFIX_NOT_INDEPENDENTLY_VERIFIED')
        for tick in ([114,131] if attempt == 4 else [114,131,148]):
            need(source['tick'+str(tick)+'_original_gap'] > 1e-9 and
                 0 <= source['tick'+str(tick)+'_green_gap'] <= 1e-9, 'ORIGINAL_SOURCE_GAP_THRESHOLD_CHANGED')
        need(receipt['schema'] == 'observed_static_source_receipt_v1' and
             receipt['sequence'] == counts['observations']-1 and
             all(receipt[key] is True for key in ['verified','validated','deterministic_source_verified']),
             'SOURCE_RECEIPT_SCHEMA_OR_FINAL_SEQUENCE')
        for key, count in counts.items():
            need(source['reader_counts'][key] == receipt['counts'][key] == count, 'INCOMPLETE_SOURCE_READER_COUNTS')
        fingerprint = dict(receipt); recorded = fingerprint.pop('artifact_sha256')
        need(canonical_digest(fingerprint) == recorded == source['receipt_artifact_sha256'] and
             source['receipt_sha256'] == evidence['source_receipt']['sha256'], 'SOURCE_RECEIPT_ARTIFACT_MISMATCH')
        need(index['file_count'] == len(index['files']) > 0 and receipt['inputs'], 'EMPTY_SOURCE_IDENTITY')
        for row in index['files']:
            check_member(dict(row, path=str(paths['source_manifest'].parent/row['path'])), root)
        for row in receipt['inputs']: check_member(row, root)
        check_xml(paths['gtest_xml'])
        runs = reports['gtest_process']['runs']; executed_xml = []; total_tests = 0
        seen_xml, seen_cases = set(), set()
        need(runs, 'MISSING_AFFECTED_GTEST_PROCESSES')
        for run in runs:
            test_binary = check_member(run['binary'], root)
            need(run['exit_code'] == 0 and run['argv'] and Path(run['argv'][0]).resolve() == test_binary,
                 'AFFECTED_GTEST_PROCESS_FAILED_OR_WRONG_BINARY')
            check_member(run['log'], root)
            xml_path = check_member(run['xml'], root)
            need(xml_path not in seen_xml, 'DUPLICATE_GTEST_RUN_XML')
            seen_xml.add(xml_path)
            total_tests += check_xml(xml_path)
            for case in ET.parse(xml_path).getroot().iter('testcase'):
                classname, name = case.attrib.get('classname'), case.attrib.get('name')
                need(classname and name, 'MISSING_GTEST_CASE_IDENTITY')
                identity = (run['binary']['sha256'], classname, name)
                need(identity not in seen_cases, 'DUPLICATE_GTEST_CASE')
                seen_cases.add(identity)
            executed_xml.append(run['xml'])
        need(total_tests >= 52 and evidence['gtest_xml'] in executed_xml, 'AFFECTED_GTEST_XML_NOT_FROM_ACTUAL_PROCESS')
        python = reports['python_tests']
        need(python['commands'], 'MISSING_PYTHON_CAPABILITY_TESTS')
        for command in python['commands']:
            need(command['argv'] and command['exit_code'] == 0 and command['tests'] > 0 and
                 command['failures'] == command['errors'] == 0, 'PYTHON_CAPABILITY_TEST_FAILED')
            check_member(command['log'], root)
        strict = reports['strict_local']
        need(strict['gtest_xml'] in executed_xml, 'STRICT_LOCAL_XML_NOT_FROM_FINAL_TEST_PROCESS')
        check_xml(check_member(strict['gtest_xml'], root), minimum=8, strict=True)
        continuous = reports['continuous']
        packet = read_json(check_member(continuous['packet'], root))
        proof = read_json(check_member(continuous['proof'], root))
        try:
            proven_through = make_interval(112).read(proof['proven_through'])
        except (ValueError,TypeError,ZeroDivisionError) as error:
            raise Rejected('INVALID_FULL_TRAJECTORY_ENDPOINT') from error
        need(continuous['fixture_kind'] == 'ORIGINAL_COMPLETE_FROZEN_TRAJECTORY' and
             packet['schema'] == 'observed_static_continuous_input_v1' and
             canonical_digest(packet) == ORIGINAL_CONTINUOUS_PACKET_SHA256 and
             proof['schema'] == 'observed_static_full_trajectory_proof_v1' and
             continuous['case_identity'] == packet['case_identity'] == proof['case_identity'] and
             proof['packet_sha256'] == canonical_digest(packet) and
             proof['full_model_trajectory_enclosure_proven'] is True and proof['segments'] and
             proven_through.lo == proven_through.hi == Fraction(packet['end']),
             'COMPLETE_ORIGINAL_CONTINUOUS_FIXTURE_NOT_PROVEN')
        fingerprint = dict(proof); recorded = fingerprint.pop('proof_sha256')
        need(canonical_digest(fingerprint) == recorded, 'CONTINUOUS_PROOF_IDENTITY_MISMATCH')
        replay = continuous['replay']; check_member(replay['log'], root)
        need(replay['exit_code'] == 0 and replay['proof_sha256'] == continuous['proof']['sha256'],
             'CONTINUOUS_INDEPENDENT_REPLAY_FAILED')
        controller = reports['controller']
        result = read_json(check_member(controller['result'], root))
        inputs = {str(check_member(row, root)) for row in controller['inputs']}
        need(result['pass_'] is True and CONTROLLER_CORRUPTIONS <= set(result['rejected_corruptions']) and
             'wrong_preload_with_matching_command' in result['rejected_preload_corruptions'],
             'CONTROLLER_INDEPENDENT_CHECKS_INCOMPLETE')
        found = set()
        for report in result['reports']:
            need(report['pass_'] is True and str(Path(report['path']).resolve()) in inputs,
                 'CONTROLLER_INPUT_IDENTITY_OR_RESULT_MISMATCH')
            name = Path(report['path']).stem
            if name in ['static_ack','moving_ack']:
                need(report['source_nodes'] == 201 and report['matrices'] >= 17 and report['intervals'] >= 1153,
                     'CONTROLLER_APPLICABILITY_EVIDENCE_INCOMPLETE')
                found.add(name)
        need(found == {'static_ack','moving_ack'}, 'MISSING_CONTROLLER_APPLICABILITY_CASES')
        review = reports['review']
        frozen = {row['path']:row for row in versions}
        reviewed = {str(check_member(row)):row for row in review['reviewed_members']}
        need(review['status'] == 'PASS' and review['findings'] == [] and
             {str(p) for p in review_paths()} <= set(reviewed) and
             all(frozen.get(name) == row for name,row in reviewed.items()), 'UNRESOLVED_OR_WRONG_VERSION_REVIEW')
        return dict(path=str(path), sha256=sha256(path), version_digest=version_digest, binary_sha256=binary_sha)
    except (OSError, KeyError, TypeError, ValueError, ET.ParseError, subprocess.SubprocessError) as error:
        if isinstance(error, Rejected): raise
        raise Rejected('INVALID_PREREQUISITE_EVIDENCE: '+str(error)) from error


def verify_raw_identity(case, report, persisted=False):
    identity = report['case_identity']
    raw = report['raw_case_identity_manifest']
    need(raw['schema'] == 'observed_static_raw_case_identity_v1' and
         raw['provenance'] == 'ORIGINAL_SIMULTANEOUS_RAW_CASE_FILES' and
         raw['case_identity'] == identity == canonical_digest(raw['members']), 'RAW_CASE_IDENTITY_MISMATCH')
    if persisted: need(raw == read_json(case/'acceptance_case_identity.json'), 'PERSISTED_RAW_CASE_IDENTITY_CHANGED')
    names = [row['name'] for row in raw['members']]
    need(names == sorted(set(names)) and {'command.json','process_result.json','runner_result.json',
         'actual.log','actual.gtest.xml','source_frames.jsonl','source_timing.jsonl','proof_results.jsonl'} <= set(names),
         'FUNCTIONAL_RAW_MEMBERS_INCOMPLETE')
    required = {'method_3_scene_0'+suffix for suffix in ['_contact_input.json','_contact_summary.json',
        '_contact_steps.jsonl','_events.jsonl','_summary.json','_contact_cycle_timing.csv',
        '_dwell_points.csv','_native.csv','_steps.jsonl']}
    need(required <= set(names), 'COMPLETE_CONTACT_AND_CONTROL_RAW_MEMBERS_REQUIRED')
    import evaluate_full_static as full
    need(raw == full.case_identity(case), 'RAW_CASE_IDENTITY_DOES_NOT_MATCH_READONLY_RECONSTRUCTION')
    for row in raw['members']:
        check_member(dict(path=str(case/row['name']), bytes=row['bytes'], sha256=row['sha256']), case)
    need(raw['bytes'] == sum(row['bytes'] for row in raw['members']), 'FUNCTIONAL_RAW_SIZE_MISMATCH')
    return identity


def verify_seal_deadline(process, command):
    """原进程和独立reader的实际封口均必须处于同一个未延长的总期限内。"""
    deadline = datetime.fromisoformat(command['deadline_utc'].replace('Z','+00:00'))
    recorded = datetime.fromisoformat(process['deadline_utc'].replace('Z','+00:00'))
    started = datetime.fromisoformat(process['started_utc'].replace('Z','+00:00'))
    finished = datetime.fromisoformat(process['finished_utc'].replace('Z','+00:00'))
    need(all(value.tzinfo is not None for value in [deadline,recorded,started,finished]) and
         recorded == deadline and started <= finished < deadline and process['stop_reason'] is None,
         'PROCESS_OR_READER_SEAL_OUTSIDE_REGISTERED_DEADLINE')


def verify_evaluation_process(case, mode, command):
    name = 'functional' if mode == 'diagnostic' else 'strict'
    reader = HERE/('evaluate_full_static.py' if mode == 'diagnostic' else 'evaluate_strict.py')
    evaluation = read_json(case/(name+'_evaluation_process.json'))
    verify_seal_deadline(evaluation, command)
    need(evaluation['schema'] == 'observed_static_evaluation_process_v1' and evaluation['exit_code'] == 0 and
         evaluation['mode'] == mode and evaluation['reader_version_unchanged'] is True and
         evaluation['argv'] == [sys.executable,'-B',str(reader),'--case',str(case),
                               '--output',str(case/(name+'_acceptance.json'))] and
         evaluation['process_terminated'] is False and evaluation['reader_sha256'] == sha256(reader) and
         evaluation['output_sha256'] == sha256(case/(name+'_acceptance.json')) and
         evaluation['log_sha256'] == sha256(case/(name+'_evaluation.log')),
         'INDEPENDENT_READER_PROCESS_OR_SEAL_FAILED')


def verify_continuous_reference(case, report):
    """完整读取既有外置证明并核身份；仅保存证据绑定，不重新计算轨迹数学。"""
    try:
        case = Path(case).resolve(strict=True)
        stage = report['stages']['continuous']
        reference = stage['trajectory_proof_reference']
        need(reference['complete_lossless_evidence'] is True and
             reference['case_identity'] == stage['case_identity'] == report['case_identity'],
             'CONTINUOUS_SIDECAR_REFERENCE_CASE_OR_COMPLETENESS')
        path = check_member({name:reference[name] for name in ['path','bytes','sha256']},case)
        proof = read_json(path)
        need(proof['schema'] == 'observed_static_full_trajectory_proof_v1' and
             proof['case_identity'] == report['case_identity'] and
             proof['full_model_trajectory_enclosure_proven'] is True and
             isinstance(proof['segments'],list) and proof['segments'], 'INCOMPLETE_CONTINUOUS_SIDECAR_PROOF')
        fingerprint = dict(proof); recorded = fingerprint.pop('proof_sha256')
        need(reference['proof_sha256'] == recorded == canonical_digest(fingerprint),
             'CONTINUOUS_SIDECAR_INTERNAL_PROOF_IDENTITY')
        need(re.fullmatch('[0-9a-f]{64}',proof['packet_sha256']) is not None and
             stage['continuous_packet_sha256'] == proof['packet_sha256'] and
             stage['continuous_proof_sha256'] == canonical_digest(proof), 'CONTINUOUS_SIDECAR_STAGE_IDENTITY')
        return proof
    except (OSError,KeyError,TypeError,ValueError) as error:
        if isinstance(error,Rejected): raise
        raise Rejected('INVALID_CONTINUOUS_SIDECAR: '+str(error)) from error


def verify_functional_report(case, binary_sha256, report=None):
    """只接受独立reader实际全合取及其原始成员身份；不重新做数学工作。"""
    case = Path(case).resolve(strict=True)
    report = read_json(case/'functional_acceptance.json') if report is None else report
    need(report['schema'] == 'observed_static_full_functional_acceptance_v1' and
         report['offline_static_functional_pass'] is True, 'FUNCTIONAL_READER_DID_NOT_PASS')
    identity = verify_raw_identity(case, report, persisted=True)
    command, process = read_json(case/'command.json'), read_json(case/'process_result.json')
    verify_seal_deadline(process, command)
    verify_evaluation_process(case, 'diagnostic', command)
    need(command['mode'] == process['mode'] == 'diagnostic' and Path(command['cwd']).resolve() == case and
         process['schema'] == 'observed_static_process_result_v1' and process['frozen_version_unchanged'] is True and
         command['binary_sha256'] == process['binary_sha256'] == binary_sha256 and
         process['exit_code'] == process['proof_worker_exit_code'] == 0 and
         process['process_terminated'] is False and process['proof_worker_terminated'] is False and
         process['evidence_status'] == 'COMPLETE_PREFIX' and process['log_sha256'] == sha256(case/'actual.log'),
         'ORIGINAL_FUNCTIONAL_PROCESS_OR_VERSION_FAILED')
    for name in ['source','nmpc','capture','physical','continuous','upstream']:
        stage = report['stages'][name]
        need(stage['status'] == 'PASS' and stage['case_identity'] == identity, 'INCOMPLETE_FUNCTIONAL_STAGE: '+name)
    need(report['stages']['upstream']['original_exit_code'] == 0 and
         report['first_contact_window_pass'] is True and report['continuous_dwell_pass'] is True and
         report['reader_sha256'] == sha256(HERE/'evaluate_full_static.py'), 'FUNCTIONAL_READER_OR_PHYSICAL_IDENTITY')
    verify_continuous_reference(case, report)
    check_xml(case/'actual.gtest.xml')
    return report


def verify_strict_report(case, binary_sha256, report):
    """自然封口的真实strict运行可完整且实时失败；两个结果不互相替代。"""
    try:
        case = Path(case).resolve(strict=True)
        need(report['schema'] == 'observed_static_strict_acceptance_v1' and
             type(report['strict_timing_run_complete']) is bool and
             (report['static_realtime_gate_pass'] is None or type(report['static_realtime_gate_pass']) is bool),
             'INVALID_STRICT_ACCEPTANCE_SCHEMA')
        verify_raw_identity(case, report)
        process, command = read_json(case/'process_result.json'), read_json(case/'command.json')
        verify_seal_deadline(process, command)
        verify_evaluation_process(case, 'strict', command)
        need(command['mode'] == process['mode'] == 'strict' and Path(command['cwd']).resolve() == case and
             process['schema'] == 'observed_static_process_result_v1' and process['frozen_version_unchanged'] is True and
             command['binary_sha256'] == process['binary_sha256'] ==
             command['functional_binary_sha256'] == binary_sha256 and
             type(process['exit_code']) is int and process['exit_code'] >= 0 and
             process['proof_worker_exit_code'] == 0 and process['process_terminated'] is False and
             process['proof_worker_terminated'] is False and process['evidence_status'] == 'COMPLETE_PREFIX' and
             process['log_sha256'] == sha256(case/'actual.log') and
             report['reader_sha256'] == sha256(HERE/'evaluate_strict.py'), 'STRICT_ORIGINAL_PROCESS_OR_READER_IDENTITY')
        if report['strict_timing_run_complete']:
            need(report['strict_timing_status'] == 'COMPLETE_NATURALLY_SEALED_ACTUAL_TRACE' and
                 all(report['stages'][name]['status'] == 'PASS' for name in ['process','commits','sensor_binding']) and
                 report['stages'].get('evidence',{}).get('status') != 'FAIL', 'STRICT_TRACE_NOT_COMPLETELY_VERIFIED')
        else:
            need(report['static_realtime_gate_pass'] is not True, 'INCOMPLETE_STRICT_CANNOT_PASS_REALTIME')
        return report
    except (OSError, KeyError, TypeError, ValueError) as error:
        if isinstance(error, Rejected): raise
        raise Rejected('INVALID_STRICT_ACCEPTANCE: '+str(error)) from error


def verify_functional_case(case, root, binary, prerequisites, registrations, attempt=4):
    """strict仅引用同一账本刚通过的获准次数、同ELF和同冻结版本功能证据。"""
    try:
        root, case = Path(root).resolve(), Path(case).resolve(strict=True)
        need(attempt in (4,5) and case.is_relative_to(root) and len(registrations) == attempt and
             Path(registrations[-1]['output']).resolve() == case and registrations[-1]['attempt'] == attempt and
             registrations[-1]['prerequisites'] == prerequisites, 'FUNCTIONAL_CASE_NOT_REGISTERED_AUTHORIZED_ATTEMPT')
        report = verify_functional_report(case, sha256(binary))
        command = read_json(case/'command.json')
        need(command['prerequisites'] == prerequisites and command['attempt'] == attempt, 'FUNCTIONAL_VERSION_FREEZE_CHANGED')
        return dict(functional_case_identity=report['case_identity'], functional_binary_sha256=command['binary_sha256'],
                    functional_acceptance_path=str(case/'functional_acceptance.json'),
                    functional_acceptance_sha256=sha256(case/'functional_acceptance.json'))
    except (OSError, KeyError, TypeError, ValueError, ET.ParseError) as error:
        if isinstance(error, Rejected): raise
        raise Rejected('INVALID_FUNCTIONAL_CASE: '+str(error)) from error

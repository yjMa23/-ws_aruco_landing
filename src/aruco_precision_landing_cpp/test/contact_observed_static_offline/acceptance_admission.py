"""明确获准的STATIC恢复及唯一strict入口的只读证据门；不生成凭据或修改账本。"""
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
FIVE_ATTEMPT_LEDGER_SHA256 = '7b11739cd4e0582259cb3e4533c87dd44d194ec7bca536a1075d1ddeffd04802'
SIX_ATTEMPT_LEDGER_SHA256 = 'ad98031fbcaed98a929b3edfe2b3647ab6db6047bd45294801781236527aa2cd'
SEVEN_ATTEMPT_LEDGER_SHA256 = '56f37b78b4dde0cf6f44431edccb36a9526f81567b07729effd1dd5b1937ef76'
RECOVERY_SCOPE = 'USER_APPROVED_STATIC_ENDPOINT_RECOVERY'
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


def authorized_evidence_root(root, authorization=None):
    """Only an explicit recovery receipt may authorize a second canonical storage root."""
    root = Path(root).resolve(strict=True)
    if authorization is None or 'evidence_root' not in authorization:
        return root
    path = Path(authorization['evidence_root'])
    need(authorization.get('scope') == RECOVERY_SCOPE and path.is_absolute() and
         path == path.resolve(strict=True) and path.is_dir(), 'UNAUTHORIZED_OR_NONCANONICAL_EVIDENCE_ROOT')
    return path



def recovery_storage_configuration(root, authorization=None):
    """本次双根反向落点及112GiB只由新恢复预检显式授权；旧配置维持96GiB。"""
    root = Path(root).resolve(strict=True)
    evidence = authorized_evidence_root(root, authorization)
    defaults = dict(persistent_cap_bytes=96*1024**3, scratch_cap_bytes=2*1024**3,
                    free_floor_bytes=2*1024**3, routed=False,
                    output_roots={'diagnostic': str(evidence), 'strict': str(root)})
    if authorization is None or 'storage_routing' not in authorization:
        need(not authorization or 'scratch_root' not in authorization,
             'SCRATCH_ROOT_REQUIRES_EXPLICIT_STORAGE_ROUTING')
        if authorization and authorization.get('scope') == RECOVERY_SCOPE and authorization.get('full_functional_attempts_limit', 0) >= 9:
            need(authorization.get('persistent_cap_bytes', 96*1024**3) == 96*1024**3,
                 'RECOVERY_CAP_REQUIRES_EXPLICIT_STORAGE_ROUTING')
        return defaults
    attempt = authorization.get('full_functional_attempts_limit')
    verify_recovery_authorization(authorization, attempt)
    need(attempt >= 9 and authorization['source_prefix_sequence'] >= 390,
         'RECOVERY_ROUTING_REQUIRES_NEW_ENDPOINT_AUTHORIZATION')
    routing = authorization['storage_routing']
    expected = {'diagnostic': str(root), 'strict': str(evidence), 'SOURCE_ONLY': str(evidence)}
    need(type(routing) is dict and set(routing) == {'schema', 'output_roots'} and
         routing['schema'] == 'observed_static_recovery_storage_routing_v1' and
         routing['output_roots'] == expected and authorization.get('run_root') == str(root) and evidence != root and
         not evidence.is_relative_to(root/'scratch'), 'RECOVERY_STORAGE_ROUTING_ROOTS')
    for key, size in [('persistent_cap_bytes',112*1024**3), ('scratch_cap_bytes',2*1024**3),
                      ('free_floor_bytes',2*1024**3)]:
        need(type(authorization.get(key)) is int and authorization[key] == size,
             'RECOVERY_STORAGE_ROUTING_CAP_OR_FLOOR')
    purpose = authorization.get('storage_purpose')
    need((purpose == 'STATIC_ACCEPTANCE' and authorization.get('status') == 'PASS') or
         (purpose == 'SOURCE_ONLY' and authorization.get('status') == 'PASS_STORAGE_PREFLIGHT_ONLY' and
          authorization.get('full_functional_attempt') is False), 'RECOVERY_STORAGE_ROUTING_PURPOSE')
    result = dict(persistent_cap_bytes=112*1024**3, scratch_cap_bytes=2*1024**3,
                  free_floor_bytes=2*1024**3, routed=True, output_roots=expected, storage_purpose=purpose)
    if 'scratch_root' in authorization:
        path = Path(authorization['scratch_root'])
        need(path.is_absolute() and path.is_dir() and path == path.resolve(strict=True) and
             evidence in path.parents and not path.is_relative_to(root),
             'UNAUTHORIZED_OR_NONCANONICAL_SCRATCH_ROOT')
        result['scratch_root'] = str(path)
    return result


def authorized_mode_output_root(root, authorization, mode):
    """返回经本次mode许可的既有根；SOURCE_ONLY不能借用完整任务许可。"""
    config = recovery_storage_configuration(root, authorization)
    need(mode in config['output_roots'], 'UNAUTHORIZED_STORAGE_MODE')
    if config['routed']:
        need((mode == 'SOURCE_ONLY') == (config['storage_purpose'] == 'SOURCE_ONLY'),
             'SOURCE_ONLY_AND_FULL_ACCEPTANCE_AUTHORIZATION_MISMATCH')
    return Path(config['output_roots'][mode])


def validate_recovery_storage_command(root, authorization, command, case):
    """复核已由调用方哈希绑定的同case命令；不创建目录或登记完整任务。"""
    config = recovery_storage_configuration(root, authorization)
    need('scratch_root' in config or ('scratch_root' not in command and
         'CONTACT_OBSERVED_STATIC_SCRATCH_ROOT' not in command.get('environment', {})),
         'RECOVERY_STORAGE_COMMAND_SCRATCH_IDENTITY')
    if config['routed']:
        mode = command.get('mode')
        target = authorized_mode_output_root(root, authorization, mode)
        case = Path(case)
        evidence = authorized_evidence_root(root, authorization)
        reference = command.get('authorization_preflight', {})
        preflight = Path(reference['path'])
        need(preflight == preflight.resolve(strict=True) and preflight.is_relative_to(root) and
             sha256(preflight) == reference.get('sha256') and read_json(preflight) == authorization,
             'RECOVERY_STORAGE_COMMAND_PREFLIGHT_IDENTITY')
        need(command.get('cwd') == str(case) and command.get('run_root') == str(root) and
             command.get('evidence_root') == str(evidence) and
             command.get('environment', {}).get('CONTACT_OBSERVED_STATIC_RUN_ROOT') == str(root) and
             command.get('environment', {}).get('CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT') == str(evidence) and
             reference.get('status') == authorization['status'] and
             case == case.resolve(strict=True) and case != target and case.is_relative_to(target) and
             command.get('full_functional_attempt') is (mode != 'SOURCE_ONLY') and
             command.get('environment', {}).get('CONTACT_OBSERVED_STATIC_MODE') == mode and
             command.get('authorization_preflight', {}).get('scope') == authorization['scope'],
             'RECOVERY_STORAGE_COMMAND_MODE_PATH_OR_PURPOSE')
        if 'scratch_root' in config or 'scratch_root' in command or 'CONTACT_OBSERVED_STATIC_SCRATCH_ROOT' in command.get('environment', {}):
            selected = config.get('scratch_root')
            environment = command.get('environment', {})
            need(selected is not None and command.get('scratch_root') == selected and
                 all(environment.get(key) == selected for key in ['TMPDIR', 'TMP', 'TEMP', 'CONTACT_OBSERVED_STATIC_SCRATCH_ROOT']) and
                 Path(environment.get('CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET', '')).parent == Path(selected) and
                 not any(case.is_relative_to(path) for path in (root/'scratch', Path(selected))),
                 'RECOVERY_STORAGE_COMMAND_SCRATCH_IDENTITY')
    return config


def verify_recovery_authorization(value, attempt):
    """本次持续授权仍逐次绑定新预检和实际账本；旧scope的次数与时钟保持。"""
    need(value['scope'] == RECOVERY_SCOPE and type(attempt) is int and attempt >= 8 and
         type(value['authorization_initial_attempts_used']) is int and
         value['authorization_initial_attempts_used'] == 7 and
         value['original_seven_ledger_sha256'] == SEVEN_ATTEMPT_LEDGER_SHA256 and
         type(value['full_functional_attempts_used']) is int and
         value['full_functional_attempts_used'] == attempt-1 and
         type(value['full_functional_attempts_limit']) is int and
         value['full_functional_attempts_limit'] == attempt and
         type(value['source_prefix_sequence']) is int and value['source_prefix_sequence'] >= 359 and
         re.fullmatch('[0-9a-f]{64}', value['prior_ledger_sha256']) is not None,
         'RECOVERY_AUTHORIZATION_INITIAL_LEDGER_ATTEMPT_OR_PREFIX')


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


def routed_source_evidence_case(root, authorization, receipt_reference):
    """原根成员沿完整校验；外部只接纳full授权精确绑定的SOURCE_ONLY case。"""
    root = Path(root).resolve(strict=True)
    config = recovery_storage_configuration(root, authorization)
    if not config['routed']:
        return None
    receipt = Path(receipt_reference['path'])
    if receipt.is_relative_to(root):
        need(authorization.get('source_receipt') == receipt_reference, 'UNBOUND_LOCAL_SOURCE_RECEIPT')
        check_member(receipt_reference, root)
        return None
    need(len(receipt.parents) >= 3 and receipt.is_relative_to(Path(config['output_roots']['SOURCE_ONLY'])),
         'EXTERNAL_SOURCE_RECEIPT_OUTSIDE_SOURCE_ONLY_ROOT')
    case = receipt.parents[2]
    need(authorization.get('source_receipt') == receipt_reference and
         receipt == case/'source'/('frame_'+str(authorization['source_prefix_sequence']))/'local_receipt.json' and
         case != Path(config['output_roots']['SOURCE_ONLY']) and
         case.is_relative_to(Path(config['output_roots']['SOURCE_ONLY'])), 'UNBOUND_EXTERNAL_SOURCE_RECEIPT_CASE')
    check_member(receipt_reference)
    command = read_json(case/'command.json')
    reference = command['authorization_preflight']
    preflight = Path(reference['path'])
    need(preflight == preflight.resolve(strict=True) and preflight.is_relative_to(root) and
         sha256(preflight) == reference.get('sha256'), 'SOURCE_ONLY_PREFLIGHT_IDENTITY_CHANGED')
    prefix_authorization = read_json(preflight)
    need(command.get('mode') == 'SOURCE_ONLY', 'EXTERNAL_SOURCE_REQUIRES_SOURCE_ONLY_COMMAND')
    validate_recovery_storage_command(root, prefix_authorization, command, case)
    for key in ['authorization_initial_attempts_used','original_seven_ledger_sha256','source_prefix_sequence']:
        need(prefix_authorization[key] == authorization[key], 'SOURCE_ONLY_PREFIX_AUTHORIZATION_CHANGED: '+key)
    counters=['full_functional_attempts_used','full_functional_attempts_limit','prior_ledger_sha256']
    if any(prefix_authorization[key] != authorization[key] for key in counters):
        # 数学资格保持原身份；新full授权只能在同账本的原字节前缀之后追加。
        reuse=authorization.get('source_qualification_reuse')
        need(type(reuse) is dict and reuse.get('schema')=='append_only_source_qualification_reuse_v1',
             'EXPLICIT_SOURCE_QUALIFICATION_REUSE_REQUIRED')
        old_ref=reuse.get('original_authorization',{})
        need(type(old_ref) is dict and old_ref.get('path')==reference['path'] and old_ref.get('sha256')==reference['sha256'] and
             check_member(old_ref,root)==preflight, 'SOURCE_QUALIFICATION_ORIGINAL_AUTHORIZATION_CHANGED')
        old_used=prefix_authorization['full_functional_attempts_used'];used=authorization['full_functional_attempts_used']
        need(type(old_used) is type(used) is int and 7<=old_used<used and
             prefix_authorization['full_functional_attempts_limit']==old_used+1 and
             authorization['full_functional_attempts_limit']==used+1,
             'SOURCE_QUALIFICATION_REUSE_COUNTERS')
        for key in ['scope','run_root','evidence_root','persistent_cap_bytes','scratch_cap_bytes','free_floor_bytes']:
            need(prefix_authorization[key]==authorization[key], 'SOURCE_QUALIFICATION_REUSE_SCOPE_CHANGED: '+key)
        ledger_path=root/'attempts.jsonl'
        need(ledger_path==ledger_path.resolve(strict=True), 'SOURCE_QUALIFICATION_LEDGER_NOT_CANONICAL')
        lines=ledger_path.read_bytes().splitlines(keepends=True)
        need(len(lines) in (used,used+1) and all(line.endswith(b'\n') for line in lines),
             'SOURCE_QUALIFICATION_APPEND_ONLY_LEDGER_REQUIRED')
        try:
            rows=[json.loads(line) for line in lines]
        except (ValueError,TypeError) as error:
            raise Rejected('SOURCE_QUALIFICATION_LEDGER_INVALID_JSON') from error
        need(all(type(row) is dict and type(row.get('attempt')) is int and row['attempt']==i+1 and
                 row.get('mode')=='diagnostic' and row.get('event')=='registered' for i,row in enumerate(rows)) and
             hashlib.sha256(b''.join(lines[:old_used])).hexdigest()==prefix_authorization['prior_ledger_sha256'] and
             hashlib.sha256(b''.join(lines[:used])).hexdigest()==authorization['prior_ledger_sha256'] and
             hashlib.sha256(b''.join(lines[:7])).hexdigest()==authorization['original_seven_ledger_sha256'],
             'SOURCE_QUALIFICATION_LEDGER_PREFIX_CHANGED')
    return case


def verify_prerequisites(path, root, binary, preflight_sha256, ledger_prefix_sha256, attempt=4,
                         authorization=None):
    """全部成员先验身份与结构通过后才返回冻结身份；失败保持runner未登记。"""
    try:
        root, binary, path = Path(root).resolve(), Path(binary).resolve(), Path(path).resolve(strict=True)
        need(path.is_relative_to(root), 'PREREQUISITES_OUTSIDE_RUN_ROOT')
        value = read_json(path)
        recovery = authorization is not None
        if recovery:
            verify_recovery_authorization(authorization, attempt)
            need(value['attempt'] == attempt, 'RECOVERY_PREREQUISITE_ATTEMPT_CHANGED')
            expected_schema = 'observed_static_endpoint_recovery_prerequisites_v1'
            expected_ledger = authorization['prior_ledger_sha256']
        else:
            need(attempt in (4,5,6,7), 'UNAUTHORIZED_PREREQUISITE_ATTEMPT')
            expected_schema = 'observed_static_'+{4:'fourth',5:'fifth',6:'sixth',7:'seventh'}[attempt]+'_prerequisites_v1'
            expected_ledger = {4:ORIGINAL_LEDGER_SHA256,5:FOUR_ATTEMPT_LEDGER_SHA256,
                               6:FIVE_ATTEMPT_LEDGER_SHA256,7:SIX_ATTEMPT_LEDGER_SHA256}[attempt]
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
        source_case = routed_source_evidence_case(root, authorization, evidence['source_receipt'])
        def checked_source(row):
            path = Path(row['path'])
            need(path.is_relative_to(root) or (source_case is not None and path.is_relative_to(source_case)),
                 'SOURCE_EVIDENCE_OUTSIDE_AUTHORIZED_PREFIX_CASE')
            return check_member(row)
        paths = {name:(checked_source(row) if name == 'source_receipt' else check_member(row, root))
                 for name,row in evidence.items()}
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
        # 各次授权绑定已独立重建的完整前缀，不能借用较短的旧回执。
        counts = (dict(observations=132,publications=21,continuous_cells=4200,full_current_problems=5775)
                  if attempt == 4 else
                  dict(observations=149,publications=38,continuous_cells=7600,full_current_problems=10450)
                  if attempt == 5 else
                  dict(observations=263,publications=96,continuous_cells=19200,full_current_problems=26400))
        flags = (['all132_observation_body_inputs_exact_bits_types','all5775_semantic_physical_models_exact_bits_types']
                 if attempt == 4 else
                 ['all149_observation_body_inputs_exact_bits_types','all10450_current_problems_independently_rebuilt']
                 if attempt == 5 else
                 ['all263_observation_body_inputs_exact_bits_types','all26400_current_problems_independently_rebuilt'])
        if recovery:
            counts = receipt['counts']
            need(receipt['sequence'] == authorization['source_prefix_sequence'] and
                 set(counts) >= {'observations','publications','continuous_cells','full_current_problems'} and
                 all(type(counts[key]) is int and counts[key] > 0 for key in
                     ['observations','publications','continuous_cells','full_current_problems']) and
                 counts['observations'] == receipt['sequence']+1 and
                 counts['publications'] <= counts['observations'] and
                 counts['continuous_cells'] == 200*counts['publications'],
                 'RECOVERY_SOURCE_PREFIX_OR_READER_COUNTS')
            flags = ['all_observation_body_inputs_exact_bits_types','all_current_problems_independently_rebuilt']
        need(source['status'] == 'PASS_LOCAL_NUMERICAL_AND_FULL_CAUSAL_PREFIX_MATH' and
             source['requests'] == counts['observations'] and source['ready_frames'] == counts['publications'] and
             source['reader_exit_code'] == 0 and
             all(source[key] is True for key in flags+['source_files_immutable_during_reader']),
             'SOURCE_FULL_PREFIX_NOT_INDEPENDENTLY_VERIFIED')
        ticks = ([114,131,148,262,359] if recovery else
                 {4:[114,131],5:[114,131,148],6:[114,131,148,262],7:[114,131,148,262]}[attempt])
        for tick in ticks:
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
            checked_source(dict(row, path=str(paths['source_manifest'].parent/row['path'])))
        for row in receipt['inputs']: checked_source(row)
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


def verify_functional_report(case, binary_sha256, report=None, *, require_proposed=False):
    """核原始成员和阶段合取；当前恢复授权还要求同身份P阶段，不重新做数学工作。"""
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
    required = ['source','nmpc','capture','physical','continuous','upstream']
    reference = command.get('authorization_preflight', {})
    if require_proposed or (type(command.get('attempt')) is int and command['attempt'] >= 8) or (
            isinstance(reference, dict) and reference.get('scope') == RECOVERY_SCOPE):
        required.append('proposed_approach')
    for name in required:
        stage = report['stages'].get(name, {})
        need(isinstance(stage, dict) and stage.get('status') == 'PASS' and stage.get('case_identity') == identity,
             'INCOMPLETE_FUNCTIONAL_STAGE: '+name)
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


def verify_functional_case(case, root, binary, prerequisites, registrations, attempt=4, authorization=None):
    """strict仅引用同一账本刚通过的获准次数、同ELF和同冻结版本功能证据。"""
    try:
        root, case = Path(root).resolve(), Path(case).resolve(strict=True)
        if authorization is not None:
            verify_recovery_authorization(authorization, attempt)
        evidence_root = authorized_evidence_root(root, authorization)
        explicit_storage = authorization is not None and 'evidence_root' in authorization
        functional_root = authorized_mode_output_root(root, authorization, 'diagnostic')
        need((attempt in (4,5,6,7) or authorization is not None) and
             (not explicit_storage or case != functional_root) and case.is_relative_to(functional_root) and len(registrations) == attempt and
             Path(registrations[-1]['output']).resolve() == case and registrations[-1]['attempt'] == attempt and
             registrations[-1]['prerequisites'] == prerequisites, 'FUNCTIONAL_CASE_NOT_REGISTERED_AUTHORIZED_ATTEMPT')
        report = verify_functional_report(case, sha256(binary), require_proposed=authorization is not None)
        command = read_json(case/'command.json')
        validate_recovery_storage_command(root, authorization, command, case)
        need(command['prerequisites'] == prerequisites and command['attempt'] == attempt, 'FUNCTIONAL_VERSION_FREEZE_CHANGED')
        if explicit_storage:
            need(not case.is_relative_to(root/'scratch'), 'PERSISTENT_CASE_INSIDE_SCRATCH')
            for value in (command, registrations[-1]):
                need(value.get('evidence_root') == str(evidence_root) and
                     value.get('authorization_preflight', {}).get('evidence_root') == str(evidence_root),
                     'FUNCTIONAL_EVIDENCE_ROOT_IDENTITY_CHANGED')
            need(command['environment'].get('CONTACT_OBSERVED_STATIC_RUN_ROOT') == str(root) and
                 command['environment'].get('CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT') == str(evidence_root),
                 'FUNCTIONAL_STORAGE_ENVIRONMENT_CHANGED')
        return dict(functional_case_identity=report['case_identity'], functional_binary_sha256=command['binary_sha256'],
                    **(dict(functional_evidence_root=str(functional_root)) if explicit_storage else {}),
                    functional_acceptance_path=str(case/'functional_acceptance.json'),
                    functional_acceptance_sha256=sha256(case/'functional_acceptance.json'))
    except (OSError, KeyError, TypeError, ValueError, ET.ParseError) as error:
        if isinstance(error, Rejected): raise
        raise Rejected('INVALID_FUNCTIONAL_CASE: '+str(error)) from error

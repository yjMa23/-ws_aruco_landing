"""Run an admitted STATIC trajectory and seal its independent bounded evaluation."""
import argparse
from datetime import datetime, timedelta, timezone
import fcntl
import hashlib
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time


HERE = Path(__file__).resolve().parent
DEFAULT_ROOT = HERE.parents[3] / 'build/contact_observed_static_20261028'
RENEWAL_LIMITS = {'USER_APPROVED_FOUR_ATTEMPT_RECOVERY_RENEWAL': 4,
                  'USER_APPROVED_FIFTH_ATTEMPT_MIDPOINT_REPAIR': 5,
                  'USER_APPROVED_SIXTH_ATTEMPT_WITNESS_REPAIR': 6,
                  'USER_APPROVED_SEVENTH_ATTEMPT_STORAGE_EXPANSION': 7}


ORIGINAL_FINAL_CLOCK_SHA256 = 'd275a6bb9a3d8603abac621f69b00a1787e8484ca6195444b99b30afaa47ef23'
EXTENSION_TIME_BASIS_SHA256 = '108a83527670dbfb3197f8f443f2e4c7bb50940c661e65ae4676278c7216b914'


def digest(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            value.update(block)
    return value.hexdigest()


def write_json(path, value):
    with path.open('x') as stream:
        json.dump(value, stream, indent=2, allow_nan=False)
        stream.write('\n')
        stream.flush()
        os.fsync(stream.fileno())


def close_proof_worker(process, timeout=90.):
    """Request a sealed current receipt before resorting to a recorded forced stop."""
    if process.poll() is None:
        try:
            process.terminate()
        except ProcessLookupError:
            pass
    try:
        return process.wait(timeout=max(0., timeout)), False
    except subprocess.TimeoutExpired:
        process.kill()
        return process.wait(), True


def supervise_child(process, budget, deadline, stop_path, proof_worker=None):
    """进程和reader共用预算门；先请求原地封口，最多90秒后明确记录强停。"""
    from storage_budget import StorageBlocked
    stopped = None
    reason = None
    storage = None
    terminated = False
    while process.poll() is None:
        if reason is None:
            if proof_worker is not None and proof_worker.poll() is not None:
                reason = 'SOURCE_PROOF_WORKER_EXITED'
            try:
                budget.check(next_bytes=0, inflight_bytes=32 * 1024 * 1024)
            except StorageBlocked as error:
                storage = error.detail
                reason = reason or 'BLOCKED_STORAGE'
            if datetime.now(timezone.utc) >= deadline:
                reason = reason or 'BLOCKED_BUDGET'
            if reason:
                if not stop_path.exists():
                    write_json(stop_path, dict(first_blocker=reason, storage=storage,
                        requested_utc=datetime.now(timezone.utc).isoformat()))
                stopped = time.monotonic()
        if stopped is not None and time.monotonic() - stopped >= 90.:
            try: os.killpg(process.pid, signal.SIGTERM)
            except ProcessLookupError: pass
            terminated = True
            try: process.wait(timeout=5.)
            except subprocess.TimeoutExpired:
                try: os.killpg(process.pid, signal.SIGKILL)
                except ProcessLookupError: pass
            break
        time.sleep(.25)
    code = process.wait()
    # 最后一次poll可能直接看见自然退出；封口仍须过真实UTC门，不能因此跳过期限。
    if datetime.now(timezone.utc) >= deadline:
        reason = reason or 'BLOCKED_BUDGET'
        if not stop_path.exists():
            write_json(stop_path, dict(first_blocker=reason,storage=storage,
                                      requested_utc=datetime.now(timezone.utc).isoformat()))
        if stopped is None: stopped = time.monotonic()
    return dict(exit_code=code, process_terminated=terminated, stop_reason=reason,
                storage_failure=storage, stop_requested_monotonic=stopped)


def evaluate_case(output, mode, budget, deadline, environment):
    """独立子进程重建raw身份和数学；返回真实进程结果，不将exit0替代验收。"""
    from acceptance_admission import Rejected, read_json
    reader = HERE/('evaluate_full_static.py' if mode == 'diagnostic' else 'evaluate_strict.py')
    name = 'functional' if mode == 'diagnostic' else 'strict'
    target, log_path = output/(name+'_acceptance.json'), output/(name+'_evaluation.log')
    command = [sys.executable, '-B', str(reader), '--case', str(output), '--output', str(target)]
    started = datetime.now(timezone.utc)
    reader_sha = digest(reader)
    stop_path = output/(name+'_evaluation_stop_request.json')
    reader_environment = dict(environment, CONTACT_OBSERVED_STATIC_STOP_FILE=str(stop_path))
    with log_path.open('x') as log:
        try:
            process = subprocess.Popen(command, cwd=output, env=reader_environment, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            result = supervise_child(process, budget, deadline, stop_path)
        except OSError as error:
            log.write('EVALUATION_PROCESS_START_FAILED: '+str(error)+'\n')
            result = dict(exit_code=None,process_terminated=False,stop_reason='EVALUATION_PROCESS_START_FAILED',
                          storage_failure=None,stop_requested_monotonic=None)
        log.flush(); os.fsync(log.fileno())
    sealed_utc = datetime.now(timezone.utc)
    if sealed_utc >= deadline:
        result['stop_reason'] = result['stop_reason'] or 'BLOCKED_BUDGET'
        if not stop_path.exists():
            write_json(stop_path,dict(first_blocker=result['stop_reason'],requested_utc=sealed_utc.isoformat()))
    result.pop('stop_requested_monotonic')
    result.update(schema='observed_static_evaluation_process_v1', mode=mode, argv=command,
        reader_sha256=reader_sha, reader_version_unchanged=digest(reader) == reader_sha,
        started_utc=started.isoformat(),
        finished_utc=sealed_utc.isoformat(), deadline_utc=deadline.isoformat(),
        log_sha256=digest(log_path), output_sha256=digest(target) if target.is_file() else None)
    write_json(output/(name+'_evaluation_process.json'), result)
    try: report = read_json(target) if target.is_file() else {}
    except Rejected: report = {}
    return result, report


def version_unchanged(binary, binary_sha, prerequisites):
    from acceptance_admission import Rejected, check_member, read_json
    try:
        if digest(binary) != binary_sha: return False
        if prerequisites:
            path = Path(prerequisites['path'])
            if digest(path) != prerequisites['sha256']: return False
            for row in read_json(path)['version_members']: check_member(row)
        return True
    except (OSError, KeyError, TypeError, ValueError, Rejected): return False


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['diagnostic', 'strict'], required=True)
    parser.add_argument('--binary', type=Path,
                        default=DEFAULT_ROOT / 'build/runtime/contact_observed_static_test')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--run-root', type=Path, default=DEFAULT_ROOT)
    parser.add_argument('--preflight', type=Path,
                        help='explicit receipt (old scopes: 6/24 hours; recovery: 48 hours, hashed 72-hour authority, or pinned original-start 120-hour extension); default: run-root/preflight.json')
    parser.add_argument('--prerequisites', type=Path, help='sealed same-version evidence for the explicitly authorized attempt')
    parser.add_argument('--functional-case', type=Path, help='the just-passed registered authorized case required for strict')
    arguments = parser.parse_args()
    if arguments.mode == 'strict' and not arguments.functional_case:
        parser.exit(2, 'STRICT_REQUIRES_FUNCTIONAL_PASS: --functional-case is required.\n')
    from acceptance_admission import (Rejected, RECOVERY_SCOPE, SEVEN_ATTEMPT_LEDGER_SHA256,
        verify_functional_case, verify_functional_report, verify_prerequisites, verify_recovery_authorization, authorized_evidence_root,
        authorized_mode_output_root, recovery_storage_configuration)
    from storage_budget import StorageBlocked, StorageBudget
    binary = arguments.binary.resolve(strict=True)
    root = arguments.run_root.resolve(strict=True)
    output = arguments.output.resolve()
    if output.exists():
        parser.error('evidence directory already exists')
    now = datetime.now(timezone.utc)
    try:
        selected = arguments.preflight.resolve(strict=True) if arguments.preflight else root / 'preflight.json'
        receipt_bytes = selected.read_bytes()
        receipt = json.loads(receipt_bytes)
        if not isinstance(receipt, dict):
            raise ValueError('receipt must be an object')
        deadline = datetime.fromisoformat(receipt['deadline_utc'])
        if arguments.preflight:
            start = datetime.fromisoformat(receipt['start_utc'])
            recovery = receipt['scope'] == RECOVERY_SCOPE
            renewal_limit = receipt['full_functional_attempts_limit'] if recovery else RENEWAL_LIMITS.get(receipt['scope'])
            if recovery: verify_recovery_authorization(receipt, renewal_limit)
            authorized_hours = 48 if recovery else 24 if renewal_limit == 7 else 6
            if recovery and 'authority_clock' in receipt:
                from acceptance_admission import check_member, read_json
                clock = read_json(check_member(receipt['authority_clock']))
                if not isinstance(clock, dict):
                    raise ValueError('authority clock must be an object')
                work_end = datetime.fromisoformat(clock['work_end_utc'])
                # 新授权只绑定原时钟；五分钟封口保留窗不能变成新的启动机会。
                if (clock['scope'] != 'AUTHORIZED_OFFLINE_FINAL_REPAIR_AND_FRESH_SOURCE_FUNCTIONAL_STRICT_VIDEO' or
                        clock['original_50ms_eligibility_unchanged'] is not True or
                        receipt['start_utc'] != clock['start_utc'] or
                        receipt['deadline_utc'] != clock['deadline_utc'] or
                        any(value.utcoffset() != timedelta(0) for value in (start, deadline, work_end)) or
                        work_end != deadline - timedelta(minutes=5) or not start <= now < work_end < deadline):
                    raise ValueError('hashed recovery authority clock mismatch or expired work window')
                authorized_hours = 72
                if clock.get('schema') == 'original_start_final_acceptance_clock_extension_v1':
                    previous = read_json(check_member(clock['previous_clock']))
                    measured = read_json(check_member(clock['measured_complete_time']))
                    # 只延长已批准的原起点；不能用新起点或重绑测量伪造剩余工作时间。
                    if (clock['previous_clock']['sha256'] != ORIGINAL_FINAL_CLOCK_SHA256 or
                            clock['measured_complete_time']['sha256'] != EXTENSION_TIME_BASIS_SHA256 or
                            type(clock['authorized_total_hours']) is not int or clock['authorized_total_hours'] != 120 or
                            type(clock['planning_reserve_seconds']) is not int or clock['planning_reserve_seconds'] != 86400 or
                            clock['status'] != 'USER_AUTHORIZED_WALL_CLOCK_EXTENSION_ONLY_NOT_ADMISSION' or
                            clock['start_utc'] != previous['start_utc'] or
                            previous['scope'] != clock['scope'] or previous['original_50ms_eligibility_unchanged'] is not True or
                            datetime.fromisoformat(previous['deadline_utc']) - start != timedelta(hours=72) or
                            datetime.fromisoformat(previous['work_end_utc']) !=
                                datetime.fromisoformat(previous['deadline_utc']) - timedelta(minutes=5) or
                            measured['schema'] != 'complete_static_acceptance_time_plan_v2' or
                            measured['status'] != 'BLOCKED_INSUFFICIENT_REMAINING_AUTHORIZED_TIME' or
                            measured['deadline_utc'] != previous['deadline_utc'] or
                            measured['work_end_utc'] != previous['work_end_utc']):
                        raise ValueError('finite original-start recovery clock extension identity mismatch')
                    authorized_hours = 120
            if (not selected.is_relative_to(root) or Path(receipt['run_root']).resolve() != root or
                    receipt['status'] != 'PASS' or
                    receipt['scope'] not in ('USER_APPROVED_SIX_HOUR_REMAINING_ACCEPTANCE', RECOVERY_SCOPE, *RENEWAL_LIMITS) or
                    start.tzinfo is None or deadline.tzinfo is None or start > now or
                    deadline - start != timedelta(hours=authorized_hours)):
                raise ValueError('extension root, PASS status, scope or authorized clock mismatch')
            if renewal_limit is not None and (
                    receipt['full_functional_attempts_used'] != renewal_limit - 1 or
                    receipt['full_functional_attempts_limit'] != renewal_limit):
                raise ValueError('renewal must preserve its explicitly authorized registration limit')
        explicit_storage = bool(arguments.preflight and 'evidence_root' in receipt)
        evidence_root = authorized_evidence_root(root, receipt if arguments.preflight else None)
        if not arguments.preflight and 'evidence_root' in receipt:
            raise ValueError('evidence_root requires an explicit recovery preflight')
        output_root = authorized_mode_output_root(root, receipt if arguments.preflight else None, arguments.mode)
        storage_config = recovery_storage_configuration(root, receipt if arguments.preflight else None)
        archive_profile = None
        if 'source_archive_profile' in receipt:
            from source_archive import RUNTIME_PROFILE
            if (not arguments.preflight or receipt.get('scope') != RECOVERY_SCOPE or
                    not explicit_storage or not storage_config['routed'] or
                    receipt['source_archive_profile'] != RUNTIME_PROFILE):
                raise ValueError('Source archive profile requires explicit routed recovery authorization')
            archive_profile = RUNTIME_PROFILE
        selected_scratch = storage_config.get('scratch_root')
        temporary = Path(selected_scratch) if selected_scratch is not None else root / ('scratch' if explicit_storage else 'tmp')
        proof_socket = temporary / ('p' + str(os.getpid()) + '.sock')
        if explicit_storage and (output.is_relative_to(root/'scratch') or
                selected_scratch is not None and output.is_relative_to(temporary)):
            raise ValueError('persistent output cannot be inside authorized scratch')
        if selected_scratch is not None and len(os.fsencode(proof_socket)) > 107:
            raise ValueError('authorized scratch receipt socket exceeds AF_UNIX path limit')
        if output == output_root or not output.is_relative_to(output_root):
            raise ValueError('--output must be below the authorized mode storage root')
    except (OSError, ValueError, TypeError, KeyError) as error:
        parser.exit(2, 'INVALID_PREFLIGHT: ' + str(error) + '\n')
    if deadline.tzinfo is None or now >= deadline:
        parser.exit(2, 'BLOCKED_BUDGET: registered work deadline has expired.\n')
    authorization_preflight = dict(path=str(selected), sha256=hashlib.sha256(receipt_bytes).hexdigest(),
        status=receipt.get('status'), scope=receipt.get('scope'), start_utc=receipt.get('start_utc'),
        deadline_utc=deadline.isoformat())
    storage_identity = dict(evidence_root=str(evidence_root)) if explicit_storage else {}
    authorization_preflight.update(storage_identity)
    lock = (root / 'attempts.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        lock.close()
        parser.exit(2, 'ANOTHER_STATIC_ATTEMPT_IS_RUNNING\n')
    try:
        ledger_path = root / 'attempts.jsonl'
        ledger_bytes = ledger_path.read_bytes() if ledger_path.exists() else b''
        try: ledger = [json.loads(line) for line in ledger_bytes.splitlines()]
        except (ValueError, TypeError): parser.exit(2, 'INVALID_ATTEMPT_LEDGER: invalid JSON records.\n')
        registrations = [row for row in ledger if row.get('event') == 'registered' and row['mode'] == 'diagnostic']
        count = len(registrations)
        if [row.get('attempt') for row in registrations] != list(range(1, count + 1)):
            parser.exit(2, 'INVALID_ATTEMPT_LEDGER: original registrations must remain contiguous.\n')
        recovery = arguments.preflight and receipt.get('scope') == RECOVERY_SCOPE
        renewed = arguments.preflight and (receipt.get('scope') in RENEWAL_LIMITS or recovery)
        limit = receipt['full_functional_attempts_limit'] if recovery else RENEWAL_LIMITS[receipt['scope']] if renewed else 3
        label = 'RECOVERY' if recovery else {4:'FOURTH',5:'FIFTH',6:'SIXTH',7:'SEVENTH'}.get(limit,'FOURTH')
        if arguments.mode == 'diagnostic' and count >= limit:
            parser.exit(2, 'FUNCTIONAL_ATTEMPT_LIMIT: full diagnostic registration limit reached.\n')
        if renewed and arguments.mode == 'diagnostic' and count != limit - 1:
            parser.exit(2, 'INVALID_ATTEMPT_LEDGER: renewal requires its complete original registrations.\n')
        if recovery and (count < 7 or hashlib.sha256(b''.join(
                ledger_bytes.splitlines(keepends=True)[:7])).hexdigest() != SEVEN_ATTEMPT_LEDGER_SHA256 or
                hashlib.sha256(b''.join(ledger_bytes.splitlines(keepends=True)[:limit-1])).hexdigest() !=
                receipt['prior_ledger_sha256']):
            parser.exit(2, 'INVALID_ATTEMPT_LEDGER: recovery must preserve the original seven and current prefix.\n')
        prerequisites = None
        functional_identity = {}
        if arguments.mode == 'strict' and (not renewed or count != limit):
            parser.exit(2, 'STRICT_REQUIRES_FUNCTIONAL_PASS: renewal and its registered authorized case are required.\n')
        if renewed:
            if not arguments.prerequisites:
                parser.exit(2, label+'_PREREQUISITES_REQUIRED: complete same-version mathematical and local evidence is required.\n')
            try:
                prefix_sha = hashlib.sha256(b''.join(ledger_bytes.splitlines(keepends=True)[:limit-1])).hexdigest()
                authorization = dict(authorization=receipt) if recovery else {}
                prerequisites = verify_prerequisites(arguments.prerequisites, root, binary,
                    authorization_preflight['sha256'], prefix_sha, attempt=limit, **authorization)
                if arguments.mode == 'strict':
                    if any(row.get('event') == 'registered' and row.get('mode') == 'strict' for row in ledger):
                        parser.exit(2, 'STRICT_ATTEMPT_LIMIT: the unique strict attempt is already registered.\n')
                    functional_identity = verify_functional_case(arguments.functional_case, root, binary,
                                                                 prerequisites, registrations, attempt=limit, **authorization)
            except Rejected as error:
                parser.exit(2, ('STRICT_REQUIRES_FUNCTIONAL_PASS: ' if arguments.mode == 'strict' else
                                'INVALID_'+label+'_PREREQUISITES: ') + str(error) + '\n')
        storage_options = {key: storage_config[key] for key in ['persistent_cap_bytes', 'scratch_cap_bytes', 'free_floor_bytes']}
        budget = StorageBudget(root, evidence_root=evidence_root, sink_root=output,
                               scratch_root=selected_scratch, **storage_options) if explicit_storage else StorageBudget(root)
        try:
            preflight = budget.check(inflight_bytes=32 * 1024 * 1024)
            if explicit_storage: budget.check(next_bytes=16384, sink=root)
        except StorageBlocked as error:
            parser.exit(2, json.dumps(error.detail) + '\n')
        if datetime.now(timezone.utc) >= deadline:
            parser.exit(2, 'BLOCKED_BUDGET: deadline expired while checking prerequisites.\n')
        output.mkdir(parents=True, exist_ok=False)
        archive_authorization = None
        if archive_profile is not None:
            from source_archive import authorize_runtime_case
            from acceptance_admission import check_member
            try:
                # 能力只属于这个尚空的新case；命令随后绑定其FP，避免与命令哈希形成循环。
                archive_authorization = authorize_runtime_case(output, arguments.mode)
                if check_member(archive_authorization, output) != output/'source_runtime_archive_authorization.json':
                    raise ValueError('archive authorization must be the new case marker')
                if datetime.now(timezone.utc) >= (work_end if 'authority_clock' in receipt else deadline):
                    parser.exit(2, 'BLOCKED_BUDGET: archive authorization crossed the authorized start window.\n')
            except (OSError, ValueError, TypeError, KeyError) as error:
                parser.exit(2, 'INVALID_SOURCE_ARCHIVE_AUTHORIZATION: ' + str(error) + '\n')
        with ledger_path.open('a') as ledger_output:
            ledger_output.write(json.dumps(dict(event='registered', mode=arguments.mode,
                attempt=count + 1 if arguments.mode == 'diagnostic' else 1,
                output=str(output), **storage_identity, registered_utc=datetime.now(timezone.utc).isoformat(),
                authorization_preflight=authorization_preflight, prerequisites=prerequisites,
                **functional_identity)) + '\n')
            ledger_output.flush()
            os.fsync(ledger_output.fileno())
        if selected_scratch is None: temporary.mkdir(exist_ok=True)
        stop_path = output / 'stop_request.json'
        environment = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1',
                           PYTHONDONTWRITEBYTECODE='1', TMPDIR=str(temporary), CONTACT_OBSERVED_STATIC_MODE=arguments.mode,
                           CONTACT_OBSERVED_STATIC_WORK_DEADLINE_UTC=deadline.isoformat(),
                           CONTACT_OBSERVED_STATIC_RUN_ROOT=str(root),
                           CONTACT_OBSERVED_STATIC_STOP_FILE=str(stop_path),
                           CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET=str(proof_socket),
                           CONTACT_OBSERVED_STATIC_SOURCE_VERIFIER=str(HERE / 'verify_source.py'),
                           CONTACT_OBSERVED_STATIC_STORAGE_GATE=str(HERE / 'storage_budget.py'))
        if selected_scratch is not None:
            environment.update(TMP=str(temporary), TEMP=str(temporary),
                               CONTACT_OBSERVED_STATIC_SCRATCH_ROOT=str(temporary))
        if archive_profile is not None:
            environment['CONTACT_OBSERVED_STATIC_SOURCE_ARCHIVE_PROFILE'] = archive_profile
        if explicit_storage: environment['CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT'] = str(evidence_root)
        else: environment.pop('CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT', None)
        command = [str(binary), '--gtest_filter=ObservedStaticMission.'+(
                       'CausalDiagnostic' if arguments.mode == 'diagnostic' else 'Strict'),
                   '--gtest_output=xml:' + str(output / 'actual.gtest.xml')]
        proof_command = [sys.executable, '-B', str(HERE / 'verify_source.py')]
        if explicit_storage: proof_command += ['--run-root', str(root), '--evidence-root', str(evidence_root)]
        proof_command += ['--serve', str(proof_socket)]
        started = time.monotonic()
        manifest = dict(argv=command, cwd=str(output), **storage_identity,
                        **(dict(source_archive_profile=archive_profile, source_archive_authorization=archive_authorization)
                           if archive_profile is not None else {}),
                        **(dict(scratch_root=selected_scratch) if selected_scratch is not None else {}),
                        **(dict(run_root=str(root)) if explicit_storage else {}), binary_sha256=digest(binary), mode=arguments.mode,
                        authorization_preflight=authorization_preflight, prerequisites=prerequisites, **functional_identity,
                        **(dict(full_functional_attempt=True) if storage_config['routed'] else {}),
                        zero_compute_delay_assumption=arguments.mode == 'diagnostic', resource_preflight=preflight,
                        initial_com_ned_m=[.04, -.025, -5.], model_time_budget_s=30.,
                        observation_seed=1100000001, sample_period_s=.05,
                        environment={key: environment[key] for key in [
                            'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'PYTHONDONTWRITEBYTECODE', 'TMPDIR',
                            'CONTACT_OBSERVED_STATIC_MODE', 'CONTACT_OBSERVED_STATIC_RUN_ROOT',
                            'CONTACT_OBSERVED_STATIC_SOURCE_VERIFIER',
                            'CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET',
                            'CONTACT_OBSERVED_STATIC_STORAGE_GATE', 'CONTACT_OBSERVED_STATIC_STOP_FILE',
                            'CONTACT_OBSERVED_STATIC_WORK_DEADLINE_UTC'] +
                            (['TMP', 'TEMP', 'CONTACT_OBSERVED_STATIC_SCRATCH_ROOT'] if selected_scratch is not None else []) +
                            (['CONTACT_OBSERVED_STATIC_SOURCE_ARCHIVE_PROFILE'] if archive_profile is not None else []) +
                            (['CONTACT_OBSERVED_STATIC_EVIDENCE_ROOT'] if explicit_storage else [])},
                        attempt=count + 1 if arguments.mode == 'diagnostic' else 1,
                        deadline_utc=deadline.isoformat(), proof_worker_argv=proof_command,
                        source_verifier_sha256=digest(HERE / 'verify_source.py'))
        write_json(output / 'command.json', manifest)
        proof_log = (output / 'proof_worker.log').open('x')
        proof_worker = subprocess.Popen(proof_command, cwd=output, env=environment,
                                        stdout=proof_log, stderr=subprocess.STDOUT)
        while not proof_socket.exists() and proof_worker.poll() is None and time.monotonic() - started < 15.:
            time.sleep(.02)
        proof_worker_startup_s = time.monotonic() - started
        if not proof_socket.exists() or proof_worker.poll() is not None or datetime.now(timezone.utc) >= deadline:
            worker_code, worker_terminated = close_proof_worker(proof_worker)
            proof_log.flush()
            os.fsync(proof_log.fileno())
            proof_log.close()
            blocker = 'BLOCKED_BUDGET' if datetime.now(timezone.utc) >= deadline else 'SOURCE_PROOF_WORKER_START_FAILED'
            (output/'actual.log').touch(exist_ok=False)
            write_json(output/'process_result.json', dict(schema='observed_static_process_result_v1',
                mode=arguments.mode, exit_code=None, binary_sha256=manifest['binary_sha256'],
                log_sha256=digest(output/'actual.log'), evidence_status='UNSEALED_PROCESS_NOT_STARTED',
                process_started=False, process_terminated=False, proof_worker_exit_code=worker_code,
                proof_worker_terminated=worker_terminated, started_utc=None,
                finished_utc=datetime.now(timezone.utc).isoformat(), deadline_utc=deadline.isoformat(), stop_reason=blocker))
            summary = dict(schema='observed-static-run-v1', mode=arguments.mode,
                           first_blocker=blocker, offline_static_diagnostic_complete=False,
                           offline_static_functional_pass=False, strict_timing_run_complete=False,
                           static_realtime_gate_pass=None, static_realtime_gate_status='NOT_RUN',
                           full_offline_goal_pass=False, phase_goal_complete=False,
                           qualified_adoption=False, qualified_command_adopted_count=0,
                           zero_compute_delay_assumption=arguments.mode == 'diagnostic', proof_worker_exit_code=worker_code,
                           proof_worker_terminated=worker_terminated, proof_worker_startup_s=proof_worker_startup_s,
                           evidence_status='UNSEALED_PROCESS_NOT_STARTED')
            write_json(output / 'run_summary.json', summary)
            print(json.dumps(summary))
            return 2
        process_started_utc = datetime.now(timezone.utc)
        supervised = dict(exit_code=None, process_terminated=False, stop_reason='PROCESS_START_FAILED',
                          storage_failure=None, stop_requested_monotonic=None)
        try:
            with (output / 'actual.log').open('x') as log:
                try:
                    process = subprocess.Popen(command, cwd=output, env=environment, stdout=log,
                                               stderr=subprocess.STDOUT, start_new_session=True)
                    supervised = supervise_child(process, budget, deadline, stop_path, proof_worker)
                except OSError as error:
                    log.write('PROCESS_START_FAILED: '+str(error)+'\n')
                log.flush()
                os.fsync(log.fileno())
        finally:
            requested = supervised['stop_requested_monotonic']
            grace = 90. if requested is None else max(0., 90.-(time.monotonic()-requested))
            worker_code, worker_terminated = close_proof_worker(proof_worker, grace)
            proof_log.flush()
            os.fsync(proof_log.fileno())
            proof_log.close()
        code, terminated = supervised['exit_code'], supervised['process_terminated']
        stop_reason, storage_failure = supervised['stop_reason'], supervised['storage_failure']
        if worker_code != 0 and stop_reason is None:
            stop_reason = 'SOURCE_PROOF_WORKER_EXITED'
        frozen_unchanged = version_unchanged(binary, manifest['binary_sha256'], prerequisites)
        if not frozen_unchanged: stop_reason = stop_reason or 'FROZEN_VERSION_CHANGED'
        result_path = output / 'runner_result.json'
        try:
            from acceptance_admission import read_json
            result = read_json(result_path) if result_path.exists() else {}
            if not isinstance(result, dict): raise Rejected('RUNNER_RESULT_NOT_OBJECT')
        except Rejected:
            result = {}
            stop_reason = stop_reason or 'INVALID_OR_TRUNCATED_RUNNER_RESULT'
        evidence_status = 'TRUNCATED_PROCESS_TERMINATED' if terminated or worker_terminated else (
            'COMPLETE_PREFIX' if result_path.exists() and result else 'UNSEALED_PROCESS_EXIT')
        sealed_utc = datetime.now(timezone.utc)
        if sealed_utc >= deadline:
            stop_reason = stop_reason or 'BLOCKED_BUDGET'
            if not stop_path.exists():
                write_json(stop_path,dict(first_blocker=stop_reason,requested_utc=sealed_utc.isoformat()))
        process_result = dict(schema='observed_static_process_result_v1', mode=arguments.mode, exit_code=code,
            binary_sha256=manifest['binary_sha256'], log_sha256=digest(output/'actual.log'),
            evidence_status=evidence_status, process_terminated=terminated,
            proof_worker_exit_code=worker_code, proof_worker_terminated=worker_terminated,
            frozen_version_unchanged=frozen_unchanged,
            started_utc=process_started_utc.isoformat(), finished_utc=sealed_utc.isoformat(),
            deadline_utc=deadline.isoformat(), stop_reason=stop_reason, prerequisites=prerequisites)
        # 独立reader先看到真实进程结果；最终summary随后写入，不能成为reader的自证输入。
        write_json(output/'process_result.json', process_result)
        evaluation_process, evaluation = evaluate_case(output, arguments.mode, budget, deadline, environment)
        reader_complete = evaluation_process['exit_code'] == 0 and not evaluation_process['process_terminated'] and \
            evaluation_process['stop_reason'] is None and evaluation_process['reader_version_unchanged']
        final_frozen_unchanged = version_unchanged(binary, manifest['binary_sha256'], prerequisites)
        if not final_frozen_unchanged: stop_reason = stop_reason or 'FROZEN_VERSION_CHANGED'
        original_complete = (code == 0 if arguments.mode == 'diagnostic' else type(code) is int and code >= 0) and \
            worker_code == 0 and not terminated and not worker_terminated and stop_reason is None and \
            bool(result) and evidence_status == 'COMPLETE_PREFIX' and frozen_unchanged and \
            final_frozen_unchanged
        functional_pass = False
        strict_complete = False
        realtime_pass = None
        evaluation_blocker = None
        if arguments.mode == 'diagnostic' and original_complete and reader_complete:
            try:
                verify_functional_report(output, manifest['binary_sha256'], evaluation)
                functional_pass = True
            except (Rejected, KeyError, TypeError, OSError, ValueError) as error:
                evaluation_blocker = str(error)
        elif arguments.mode == 'strict' and original_complete and reader_complete:
            from acceptance_admission import verify_strict_report
            try:
                verify_strict_report(output, manifest['binary_sha256'], evaluation)
                strict_complete = evaluation['strict_timing_run_complete']
                realtime_pass = evaluation['static_realtime_gate_pass']
            except (Rejected, KeyError, TypeError, OSError, ValueError) as error:
                evaluation_blocker = str(error)
        original_blocker = result.get('first_blocker')
        if original_blocker in ['', 'NONE', 'POSTCAPTURE_SURROGATE_COMPLETE', None]: original_blocker = None
        process_blocker = None if result else ('PROCESS_FAILED_BEFORE_RESULT' if code else 'PROCESS_EXITED_WITHOUT_RESULT')
        stages = evaluation.get('stages', {})
        mathematical_blocker = next((stages[name].get('reason') for name in
            ['source','source_math','nmpc','physical','capture','continuous','upstream','evidence','identity']
            if name in stages and stages[name].get('status') in ['FAIL','UNRESOLVED'] and stages[name].get('reason')), None)
        first_blocker = original_blocker or stop_reason or process_blocker or evaluation_process['stop_reason'] or mathematical_blocker or evaluation_blocker
        if first_blocker is None and not (functional_pass or strict_complete):
            first_blocker = evaluation.get('original_first_blocker') or (
                'INDEPENDENT_EVALUATION_FAILED' if result else
                ('PROCESS_FAILED_BEFORE_RESULT' if code else 'PROCESS_EXITED_WITHOUT_RESULT'))
        summary = dict(result, schema='observed-static-run-v1', mode=arguments.mode,
                       zero_compute_delay_assumption=arguments.mode == 'diagnostic', exit_code=code,
                       compute_wallclock_s=time.monotonic() - started,
                       binary_sha256=manifest['binary_sha256'], log_sha256=digest(output / 'actual.log'),
                       offline_static_diagnostic_complete=arguments.mode == 'diagnostic' and bool(result) and not terminated and not worker_terminated,
                       offline_static_functional_pass=functional_pass if arguments.mode == 'diagnostic' else True,
                       strict_timing_run_complete=strict_complete, static_realtime_gate_pass=realtime_pass,
                       static_realtime_gate_status='NOT_RUN' if arguments.mode == 'diagnostic' else (
                           'PASS' if realtime_pass is True else 'FAIL' if realtime_pass is False else 'INCOMPLETE'),
                       full_offline_goal_pass=False, phase_goal_complete=bool(functional_identity) and strict_complete,
                       source_gate_pass=False, qualified_adoption=False,
                       qualified_command_adopted_count=0,
                       diagnostic_command_applied_count=result.get('diagnostic_command_applied_count', 0),
                       capture_pass=evaluation.get('capture_pass'),
                       first_contact_window_pass=evaluation.get('first_contact_window_pass'),
                       continuous_dwell_pass=evaluation.get('continuous_dwell_pass'),
                       physical_evaluation_status='NOT_REACHED' if not result.get('terminal_commands') else 'UNRESOLVED',
                       evidence_status=evidence_status,
                       process_terminated=terminated,
                       proof_worker_exit_code=worker_code, proof_worker_terminated=worker_terminated,
                       proof_worker_startup_s=proof_worker_startup_s,
                       independent_evaluation_process=evaluation_process,
                       prerequisites=prerequisites, **functional_identity, first_blocker=first_blocker)
        if storage_failure:
            summary['storage_failure'] = storage_failure
        write_json(output / 'run_summary.json', summary)
        print(json.dumps({key: summary[key] for key in ['offline_static_diagnostic_complete',
                         'offline_static_functional_pass', 'first_blocker', 'exit_code']}))
        return code if code else (0 if functional_pass or strict_complete else 1)
    finally:
        lock.close()


if __name__ == '__main__':
    raise SystemExit(main())

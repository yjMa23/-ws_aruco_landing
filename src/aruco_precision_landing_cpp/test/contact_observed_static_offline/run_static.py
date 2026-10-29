"""Run one new STATIC trajectory and preserve failure without granting qualification."""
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


def close_proof_worker(process):
    """Request a sealed current receipt before resorting to a recorded forced stop."""
    if process.poll() is None:
        try:
            process.terminate()
        except ProcessLookupError:
            pass
    try:
        return process.wait(timeout=90.), False
    except subprocess.TimeoutExpired:
        process.kill()
        return process.wait(), True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--mode', choices=['diagnostic', 'strict'], required=True)
    parser.add_argument('--binary', type=Path,
                        default=DEFAULT_ROOT / 'build/runtime/contact_observed_static_test')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--run-root', type=Path, default=DEFAULT_ROOT)
    parser.add_argument('--preflight', type=Path,
                        help='explicit six-hour acceptance extension receipt; default: run-root/preflight.json')
    arguments = parser.parse_args()
    if arguments.mode == 'strict':
        parser.exit(2, 'STRICT_REQUIRES_FUNCTIONAL_PASS: strict timing has not been enabled.\n')
    from storage_budget import StorageBlocked, StorageBudget
    binary = arguments.binary.resolve(strict=True)
    root = arguments.run_root.resolve(strict=True)
    output = arguments.output.resolve()
    if not output.is_relative_to(root):
        parser.error('--output must be inside --run-root')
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
            if (not selected.is_relative_to(root) or Path(receipt['run_root']).resolve() != root or
                    receipt['status'] != 'PASS' or
                    receipt['scope'] != 'USER_APPROVED_SIX_HOUR_REMAINING_ACCEPTANCE' or
                    start.tzinfo is None or deadline.tzinfo is None or start > now or
                    deadline - start != timedelta(hours=6)):
                raise ValueError('extension root, PASS status, scope or six-hour clock mismatch')
    except (OSError, ValueError, TypeError, KeyError) as error:
        parser.exit(2, 'INVALID_PREFLIGHT: ' + str(error) + '\n')
    if deadline.tzinfo is None or now >= deadline:
        parser.exit(2, 'BLOCKED_BUDGET: registered work deadline has expired.\n')
    authorization_preflight = dict(path=str(selected), sha256=hashlib.sha256(receipt_bytes).hexdigest(),
        status=receipt.get('status'), scope=receipt.get('scope'), start_utc=receipt.get('start_utc'),
        deadline_utc=deadline.isoformat())
    lock = (root / 'attempts.lock').open('a')
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        parser.exit(2, 'ANOTHER_STATIC_ATTEMPT_IS_RUNNING\n')
    ledger_path = root / 'attempts.jsonl'
    ledger = [json.loads(line) for line in ledger_path.read_text().splitlines()] if ledger_path.exists() else []
    count = sum(row.get('event') == 'registered' and row['mode'] == 'diagnostic' for row in ledger)
    if count >= 3:
        parser.exit(2, 'FUNCTIONAL_ATTEMPT_LIMIT: three full diagnostic attempts were registered.\n')
    budget = StorageBudget(root)
    try:
        preflight = budget.check(inflight_bytes=32 * 1024 * 1024)
    except StorageBlocked as error:
        parser.exit(2, json.dumps(error.detail) + '\n')
    output.mkdir(parents=True, exist_ok=False)
    with ledger_path.open('a') as ledger_output:
        ledger_output.write(json.dumps(dict(event='registered', mode='diagnostic', attempt=count + 1,
            output=str(output), registered_utc=datetime.now(timezone.utc).isoformat(),
            authorization_preflight=authorization_preflight)) + '\n')
        ledger_output.flush()
        os.fsync(ledger_output.fileno())
    temporary = root / 'tmp'
    temporary.mkdir(exist_ok=True)
    proof_socket = temporary / ('p' + str(os.getpid()) + '.sock')
    stop_path = output / 'stop_request.json'
    environment = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1',
                       PYTHONDONTWRITEBYTECODE='1', TMPDIR=str(temporary), CONTACT_OBSERVED_STATIC_MODE='diagnostic',
                       CONTACT_OBSERVED_STATIC_RUN_ROOT=str(root),
                       CONTACT_OBSERVED_STATIC_STOP_FILE=str(stop_path),
                       CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET=str(proof_socket),
                       CONTACT_OBSERVED_STATIC_SOURCE_VERIFIER=str(HERE / 'verify_source.py'),
                       CONTACT_OBSERVED_STATIC_STORAGE_GATE=str(HERE / 'storage_budget.py'))
    command = [str(binary), '--gtest_filter=ObservedStaticMission.CausalDiagnostic',
               '--gtest_output=xml:' + str(output / 'actual.gtest.xml')]
    proof_command = [sys.executable, '-B', str(HERE / 'verify_source.py'), '--serve', str(proof_socket)]
    started = time.monotonic()
    manifest = dict(argv=command, cwd=str(output), binary_sha256=digest(binary), mode=arguments.mode,
                    authorization_preflight=authorization_preflight,
                    zero_compute_delay_assumption=True, resource_preflight=preflight,
                    initial_com_ned_m=[.04, -.025, -5.], model_time_budget_s=30.,
                    observation_seed=1100000001, sample_period_s=.05,
                    environment={key: environment[key] for key in [
                        'OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'PYTHONDONTWRITEBYTECODE', 'TMPDIR',
                        'CONTACT_OBSERVED_STATIC_MODE', 'CONTACT_OBSERVED_STATIC_RUN_ROOT',
                        'CONTACT_OBSERVED_STATIC_SOURCE_VERIFIER',
                        'CONTACT_OBSERVED_STATIC_RECEIPT_SOCKET',
                        'CONTACT_OBSERVED_STATIC_STORAGE_GATE', 'CONTACT_OBSERVED_STATIC_STOP_FILE']},
                    attempt=count + 1, deadline_utc=deadline.isoformat(), proof_worker_argv=proof_command,
                    source_verifier_sha256=digest(HERE / 'verify_source.py'))
    write_json(output / 'command.json', manifest)
    proof_log = (output / 'proof_worker.log').open('x')
    proof_worker = subprocess.Popen(proof_command, cwd=output, env=environment,
                                    stdout=proof_log, stderr=subprocess.STDOUT)
    while not proof_socket.exists() and proof_worker.poll() is None and time.monotonic() - started < 15.:
        time.sleep(.02)
    proof_worker_startup_s = time.monotonic() - started
    if not proof_socket.exists() or proof_worker.poll() is not None:
        worker_code, worker_terminated = close_proof_worker(proof_worker)
        proof_log.flush()
        os.fsync(proof_log.fileno())
        proof_log.close()
        summary = dict(schema='observed-static-run-v1', mode=arguments.mode,
                       first_blocker='SOURCE_PROOF_WORKER_START_FAILED', offline_static_diagnostic_complete=False,
                       offline_static_functional_pass=False, strict_timing_run_complete=False,
                       static_realtime_gate_pass=None, static_realtime_gate_status='NOT_RUN',
                       full_offline_goal_pass=False, qualified_adoption=False, qualified_command_adopted_count=0,
                       zero_compute_delay_assumption=True, proof_worker_exit_code=worker_code,
                       proof_worker_terminated=worker_terminated, proof_worker_startup_s=proof_worker_startup_s,
                       evidence_status='UNSEALED_PROCESS_NOT_STARTED')
        write_json(output / 'run_summary.json', summary)
        print(json.dumps(summary))
        return 2
    storage_failure = None
    stop_reason = None
    stop_requested_at = None
    terminated = False
    try:
        with (output / 'actual.log').open('x') as log:
            process = subprocess.Popen(command, cwd=output, env=environment, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
            while process.poll() is None:
                if stop_reason is None:
                    if proof_worker.poll() is not None:
                        stop_reason = 'SOURCE_PROOF_WORKER_EXITED'
                    try:
                        budget.check(next_bytes=0, inflight_bytes=32 * 1024 * 1024)
                    except StorageBlocked as error:
                        storage_failure = error.detail
                        stop_reason = 'BLOCKED_STORAGE'
                    if stop_reason is None and datetime.now(timezone.utc) >= deadline:
                        stop_reason = 'BLOCKED_BUDGET'
                    if stop_reason:
                        write_json(stop_path, dict(first_blocker=stop_reason, storage=storage_failure,
                            requested_utc=datetime.now(timezone.utc).isoformat()))
                        stop_requested_at = time.monotonic()
                if stop_requested_at is not None and time.monotonic() - stop_requested_at > 90.:
                    # 先给予完整record封口时间；超时才终止，明确记录前缀可能被截断。
                    try:
                        os.killpg(process.pid, signal.SIGTERM)
                    except ProcessLookupError:
                        pass
                    terminated = True
                    try:
                        process.wait(timeout=5.)
                    except subprocess.TimeoutExpired:
                        try:
                            os.killpg(process.pid, signal.SIGKILL)
                        except ProcessLookupError:
                            pass
                    break
                time.sleep(.25)
            code = process.wait()
            log.flush()
            os.fsync(log.fileno())
    finally:
        worker_code, worker_terminated = close_proof_worker(proof_worker)
        proof_log.flush()
        os.fsync(proof_log.fileno())
        proof_log.close()
    if worker_code != 0 and stop_reason is None:
        stop_reason = 'SOURCE_PROOF_WORKER_EXITED'
    result_path = output / 'runner_result.json'
    result = json.loads(result_path.read_text()) if result_path.exists() else {}
    summary = dict(result, schema='observed-static-run-v1', mode=arguments.mode,
                   zero_compute_delay_assumption=True, exit_code=code,
                   compute_wallclock_s=time.monotonic() - started,
                   binary_sha256=manifest['binary_sha256'], log_sha256=digest(output / 'actual.log'),
                   offline_static_diagnostic_complete=result_path.exists() and not terminated and not worker_terminated,
                   offline_static_functional_pass=False, strict_timing_run_complete=False,
                   static_realtime_gate_pass=None, static_realtime_gate_status='NOT_RUN',
                   full_offline_goal_pass=False,
                   source_gate_pass=False, qualified_adoption=False,
                   qualified_command_adopted_count=0,
                   diagnostic_command_applied_count=result.get('diagnostic_command_applied_count', 0),
                   capture_pass=None, first_contact_window_pass=None, continuous_dwell_pass=None,
                   physical_evaluation_status='NOT_REACHED' if not result.get('terminal_commands') else 'UNRESOLVED',
                   evidence_status='TRUNCATED_PROCESS_TERMINATED' if terminated or worker_terminated else (
                       'COMPLETE_PREFIX' if result_path.exists() else 'UNSEALED_PROCESS_EXIT'),
                   process_terminated=terminated,
                   proof_worker_exit_code=worker_code, proof_worker_terminated=worker_terminated,
                   proof_worker_startup_s=proof_worker_startup_s,
                   first_blocker=stop_reason or result.get(
                       'first_blocker', 'PROCESS_FAILED_BEFORE_RESULT' if code else 'PROCESS_EXITED_WITHOUT_RESULT'))
    if storage_failure:
        summary['storage_failure'] = storage_failure
    write_json(output / 'run_summary.json', summary)
    print(json.dumps({key: summary[key] for key in ['offline_static_diagnostic_complete',
                     'offline_static_functional_pass', 'first_blocker', 'exit_code']}))
    return code if code else 1


if __name__ == '__main__':
    raise SystemExit(main())

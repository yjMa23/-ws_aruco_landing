"""One frozen 670-obligation screen; actual paid-oracle replay is not a source."""
import hashlib
import json
import os
import subprocess
import time
from verify import need


def info(p):
    raw = p.read_bytes(); return dict(bytes=len(raw), sha256=hashlib.sha256(raw).hexdigest())


def save(p, data):
    with p.open('x') as out:
        json.dump(data, out, indent=2, allow_nan=False); out.write('\n'); out.flush(); os.fsync(out.fileno())


def qualify(report, code, elapsed, unchanged):
    need(type(code) is int and type(unchanged) is bool, 'PROCESS_TYPES')
    math_pass = report.get('pass_math') is True
    complete = report.get('models') == 275 and report.get('groups') == 132 and report.get('obligations') == 670
    reduced = type(report.get('visits')) is int and report['visits'] <= 134
    kernel = type(report.get('math_ms')) in (int, float) and 0 <= report['math_ms'] <= 25.
    outer = type(elapsed) in (int, float) and 0 <= elapsed <= 450.
    return dict(pass_math=math_pass, pass_complete=complete, pass_reduction=reduced, pass_kernel_cost=kernel, pass_outer_cost=outer,
                math_ms=report.get('math_ms'), outer_ms=elapsed, process_exit=code, protected_unchanged=unchanged,
                pass_screen=math_pass and complete and reduced and kernel and outer and code == 0 and unchanged,
                source_gate_pass=False, full_offline_goal_pass=False)


def execute(binary, inputs, output, timeout=120):
    start = time.perf_counter_ns()
    with (output/'stdout.cbor').open('xb') as out, (output/'stderr.log').open('xb') as err:
        try:
            code = subprocess.run([str(binary), str(inputs)], stdout=out, stderr=err, timeout=timeout).returncode
        except subprocess.TimeoutExpired:
            code = 124
        out.flush(); os.fsync(out.fileno()); err.flush(); os.fsync(err.fileno())
    return code, (time.perf_counter_ns()-start)/1e6



if __name__ == "__main__":
    raise SystemExit("REFERENCE_COST_FAIL_FROZEN: use the separately frozen exact-reuse workflow.")

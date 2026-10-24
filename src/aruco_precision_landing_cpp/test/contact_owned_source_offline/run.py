"""One fixed, clocked, development-only owner transaction. Never emits commands."""
import hashlib
import json
import lzma
import math
import os
from pathlib import Path
import queue
import subprocess
import threading
import time

OWNERS = tuple((a, i, n) for a, n in enumerate((1, 1, 3, 1, 3, 3)) for i in range(n))
PERIOD = 50_000_000
RESERVE = 1_000_000
CONTROL = (b'"record":"owner_boot"', b'"record":"owner_frame"', b'"record":"owner_query_done"',
           b'"record":"worker_exception"', b'"record":"worker_summary"', b'"record":"merged_current"')


def save(path, value):
    path.write_text(json.dumps(value, indent=2, allow_nan=False)+'\n')


def ready(cohort, scheduled, now):
    return (set(cohort) == set(OWNERS) and scheduled <= now < scheduled+PERIOD
            and all(e['id'] == 193 and e['scheduled_ns'] == scheduled and e['source_gate_pass'] is False
                    and e['value'].get('owner_complete') is True and e['generation'] == 0
                    and (e['axis'], e['owner'], e['count']) == key
                    for key, e in cohort.items()))


def aggregate(results, directions):
    """Require every assigned query, not only an upper from a convenient partition."""
    if set(results) != set(OWNERS) or not all(r['complete'] is True for r in results.values()):
        return None
    all_groups = {}
    for owner, r in results.items():
        for g in r['groups']:
            all_groups.setdefault(g['id'], []).append((owner, g))
    if set(all_groups) != set(range(len(directions['groups']))):
        return None
    out = []
    for i, expected in enumerate(directions['groups']):
        parts = all_groups[i]
        ids = [p['leaf'] for _, g in parts for p in g['proofs']]
        if sorted(ids) != sorted(q['leaf'] for q in expected['queries']) or len(ids) != len(set(ids)):
            return None
        if not all(g['tight'] is True and type(g['lower']) in (int, float) and math.isfinite(g['lower'])
                   and type(g['upper']) in (int, float) and math.isfinite(g['upper']) for _, g in parts):
            return None
        lower, upper = max(g['lower'] for _, g in parts), max(g['upper'] for _, g in parts)
        if not (0 <= upper-lower <= 1e-9*max(1., abs(lower), abs(upper))):
            return None
        out.append(dict(id=i, lower=lower, upper=upper))
    return out


def run(args):
    target = args.actual
    target.mkdir(parents=True, exist_ok=False)  # fixed experiment may not be overwritten/rerun
    start = time.monotonic_ns()
    frames = json.loads(args.frames.read_bytes())
    directions = json.loads(args.directions.read_bytes())
    assert len(frames) == 251
    (target/'frames.json').write_bytes(args.frames.read_bytes())
    (target/'directions.json').write_bytes(args.directions.read_bytes())
    env = dict(os.environ, OMP_NUM_THREADS='1', OPENBLAS_NUM_THREADS='1')
    env['LD_LIBRARY_PATH'] = str(args.prefix/'lib')+':'+env.get('LD_LIBRARY_PATH', '')
    inbox = queue.Queue()
    errors, drains, procs, threads, boots = [], {}, {}, [], {}

    def read(key, proc, path):
        began = time.monotonic_ns()
        try:
            with lzma.open(path, 'xb', preset=1) as raw:
                framed = key != 'merge' and getattr(args, 'packet_reader', None) is not None
                packets = args.packet_reader(proc.stdout) if framed else ((line, line if any(tag in line for tag in CONTROL) else None) for line in proc.stdout)
                for packet, payload in packets:
                    received = time.monotonic_ns()
                    raw.write(packet)
                    if payload is not None:
                        value = args.control_decoder(payload) if framed else json.loads(payload, parse_constant=lambda _: (_ for _ in ()).throw(ValueError('nonfinite control')))
                        inbox.put((key, value, received, time.monotonic_ns()))
            with path.open('rb') as f:
                os.fsync(f.fileno())
        except Exception as e:
            errors.append(dict(key=str(key), error=repr(e)))
        drains[str(key)] = dict(started_ns=began, completed_ns=time.monotonic_ns())

    def spawn(key, command, name):
        err = (target/(name+'.stderr')).open('xb')
        p = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=err, env=env, bufsize=1 << 20)
        err.close()
        procs[key] = p
        t = threading.Thread(target=read, args=(key, p, target/(name+'.jsonl.xz')), daemon=True)
        threads.append(t)
        t.start()

    for a, i, n in OWNERS:
        spawn((a, i, n), [str(args.worker), str(a), str(i), str(n), str(args.directions)], f'axis{a}_owner{i}')
    spawn('merge', [str(args.merger)], 'merge')
    receipt = (target/'receipts.jsonl').open('x')
    publication = (target/'publications.jsonl').open('x')
    cohorts, results, merged, exceptions = {}, {}, {}, []
    query_start = query_completed = merge_completed = None
    global_groups = None

    def take(item):
        nonlocal query_completed, merge_completed, global_groups
        key, e, received, decoded = item
        tag = e['record']
        receipt.write(json.dumps(dict(key=key, record=tag, id=e.get('id'), received_ns=received, decoded_ns=decoded,
                                      taken_ns=time.monotonic_ns()), separators=(',', ':'))+'\n')
        if tag == 'owner_boot':
            boots[key] = e
        elif tag == 'owner_frame':
            cohorts.setdefault(e['id'], {})[key] = e
        elif tag == 'owner_query_done':
            if key in results:
                raise ValueError('duplicate query completion')
            results[key] = e
            if len(results) == len(OWNERS):
                global_groups = aggregate(results, directions)
                query_completed = time.monotonic_ns()
        elif tag == 'merged_current':
            merged[e['id']] = e
            merge_completed = time.monotonic_ns()
        elif tag == 'worker_exception':
            exceptions.append(dict(key=key, value=e))

    startup_deadline = start+10_000_000_000
    while len(boots) != len(OWNERS):
        if time.monotonic_ns() >= startup_deadline:
            raise RuntimeError('worker boot timeout')
        try:
            take(inbox.get(timeout=.05))
        except queue.Empty:
            if any(p.poll() is not None for p in procs.values()):
                raise RuntimeError('worker died before observations')
    startup_done = time.monotonic_ns()
    native_threads = {str(k): len(list(Path(f'/proc/{p.pid}/task').iterdir())) for k, p in procs.items()}
    epoch = time.monotonic_ns()+20_000_000
    save(target/'setup.json', dict(start_ns=start, startup_done_ns=startup_done, epoch_ns=epoch, period_ns=PERIOD,
         publication_reserve_ns=RESERVE, owners=OWNERS, native_threads=native_threads, wire_format=getattr(args, 'wire_format', 'JSONL'),
         frames_sha256=hashlib.sha256(args.frames.read_bytes()).hexdigest(),
         directions_sha256=hashlib.sha256(args.directions.read_bytes()).hexdigest(),
         source_gate_pass=False, adoptable=False, full_offline_goal_pass=False))
    sent = []
    statuses = []
    for f in frames:
        i = f['id']
        scheduled = epoch+i*PERIOD
        left = scheduled-time.monotonic_ns()
        if left > 0:
            time.sleep(left/1e9)
        send_start = time.monotonic_ns()
        packet = (json.dumps(dict(record='frame', frame=f, scheduled_ns=scheduled), separators=(',', ':'), allow_nan=False)+'\n').encode()
        for key in OWNERS:
            try:
                procs[key].stdin.write(packet)
                procs[key].stdin.flush()
            except (BrokenPipeError, OSError) as e:
                errors.append(dict(id=i, key=key, error=repr(e)))
        sent.append(dict(id=i, scheduled_ns=scheduled, started_ns=send_start, completed_ns=time.monotonic_ns()))
        cutoff = scheduled+PERIOD-RESERVE
        while time.monotonic_ns() < cutoff:
            if i == 193 and global_groups is not None and i in merged:
                break
            if i == 193 and query_start is None and ready(cohorts.get(i, {}), scheduled, time.monotonic_ns()):
                query_start = time.monotonic_ns()
                for key in OWNERS:
                    procs[key].stdin.write(b'{"record":"query"}\n')
                    procs[key].stdin.flush()
                parts = [[cohorts[i][k]['value'] for k in OWNERS if k[0] == a] for a in range(6)]
                packet = (json.dumps(dict(id=i, origin=f['time'], parts=parts), separators=(',', ':'), allow_nan=False)+'\n').encode()
                procs['merge'].stdin.write(packet)
                procs['merge'].stdin.flush()
            try:
                take(inbox.get(timeout=max(0, (cutoff-time.monotonic_ns())/1e9)))
            except queue.Empty:
                break
        before = time.monotonic_ns()
        status = dict(id=i, scheduled_ns=scheduled, prepared_ns=before, current_owners=len(cohorts.get(i, {})),
                      frontier_complete=bool(i == 193 and global_groups is not None and query_completed <= before),
                      envelope_complete=i in merged, H_s=0, source_gate_pass=False, command_adopted=False)
        if i == 193:
            status['frontier'] = global_groups
            status['prediction'] = merged.get(i)
        publication.write(json.dumps(status, separators=(',', ':'), allow_nan=False)+'\n')
        publication.flush()
        status['flushed_ns'] = time.monotonic_ns()
        statuses.append(status)
    for p in procs.values():
        p.stdin.close()
    end_deadline = time.monotonic_ns()+40_000_000_000
    while any(t.is_alive() for t in threads):
        try:
            take(inbox.get(timeout=.05))
        except queue.Empty:
            pass
        if time.monotonic_ns() >= end_deadline:
            errors.append(dict(error='drain timeout; retained partial evidence'))
            for p in procs.values():
                if p.poll() is None:
                    p.kill()
            break
    for t in threads:
        t.join(timeout=2)
    while not inbox.empty():
        take(inbox.get_nowait())
    codes = {str(k): p.wait(timeout=2) for k, p in procs.items()}
    for output in (receipt, publication):
        output.flush()
        os.fsync(output.fileno())
        output.close()
    save(target/'clock.json', dict(sends=sent, publications=statuses, startup_ns=startup_done-start,
         query_start_ns=query_start, query_complete_ns=query_completed, merge_complete_ns=merge_completed,
         query_latency_ns=None if query_completed is None else query_completed-query_start,
         frontier_gate=bool(global_groups is not None and query_completed-query_start <= 25_000_000),
         full193_gate=bool(statuses[193]['frontier_complete'] and statuses[193]['envelope_complete'] and
                          max(query_completed, merge_completed, statuses[193]['flushed_ns']) <= epoch+194*PERIOD),
         global_groups=global_groups, errors=errors, exceptions=exceptions, drains=drains, exit_codes=codes,
         full_parent_ns=time.monotonic_ns()-start, source_gate_pass=False, adoptable=False, full_offline_goal_pass=False))


if __name__ == '__main__':
    raise SystemExit('STOP: fixed twelve-owner actual251 delivered only3/12 current partitions before frame193 deadline; no stale670 request or topology/profile/precision rerun')

"""Run the frozen direction screen with full original models; keep every result."""
import argparse
from fractions import Fraction as F
import hashlib
import json
import lzma
import math
from pathlib import Path
import struct
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[3]
OLD = ROOT / 'build/contact_bernstein_development_probe_20261019'
sys.path.insert(0, str(HERE.parent / 'contact_bernstein_probe_offline'))
from probe import load, records, power_outputs, save


def matrix_sha(p):
    return hashlib.sha256(b''.join(struct.pack('<d', v) for v in p['a'] + p['b'])).hexdigest()


def upward(value):
    result = float(value)
    return math.nextafter(result, math.inf) if F(result) < value else result


def prepare(run):
    protocol = load(run / 'protocol_before_execution.json')
    contracts = {'docs/reference/CONTACT_DIRECTION_MATCHED_SUPPORT.md': 'theory_before_implementation.md',
                 'docs/guides/CONTACT_DIRECTION_MATCHED_SUPPORT_BUILD.md': 'build_before_implementation.md'}
    for name, digest in protocol['input_sha256'].items():
        source = run / contracts[name] if name in contracts else ROOT / name
        assert hashlib.sha256(source.read_bytes()).hexdigest() == digest, name
    models = {}
    for model in records(run / 'models.jsonl.xz'):
        if model['record'] == 'model':
            key = tuple(model['key'])
            assert key not in models
            models[key] = model
    contexts, powers = load(OLD / 'leaf_contexts.json.xz'), power_outputs(OLD)
    assert len(models) == len(contexts) == 275
    return models, contexts, powers


def requests(models, contexts, powers, screen):
    selected = [next(c for c in contexts if c['axis'] == a) for a in range(6)] if screen else contexts
    for c in selected:
        model = models[(c['episode'], c['axis'], c['generation'], c['leaf'])]
        assert model['rhs_revision'] == c['rhs_revision'] and model['spec'] == c['spec']
        p, n = model['problem'], model['problem']['columns']
        # The original backend owns its implicit box. Stable explicit box rows
        # stay in the evidence model; zero duals map the backend result back.
        at, boxes = model['initial_rows'], 2*n
        backend = dict(columns=n, a=p['a'][:at*n]+p['a'][(at+boxes)*n:],
                       b=p['b'][:at]+p['b'][at+boxes:])
        for d in ([0] if screen else range(3)):
            for branch in ([0] if screen else range(3)):
                columns = [powers[(c['index'], d, branch, 'q', j)] for j in range(n)]
                for sign in ([1] if screen else [1, -1]):
                    additive = powers[(c['index'], d, branch, 'a', sign)]
                    for k in ([1] if screen else range(8)):
                        controls = [v[k] if sign == 1 else [-v[k][1], -v[k][0]] for v in columns]
                        q = [min(b, max(a, a/2+b/2)) for a, b in controls]
                        pad = upward(sum((max(abs(F(a)-F(v)), abs(F(b)-F(v)))
                                          for (a, b), v in zip(controls, q)), F(0)))
                        yield dict(problem=backend, q=q, matrix=c['index'],
                                   matrix_sha256=matrix_sha(p), controls=controls,
                                   additive=additive[k], objective_pad=pad,
                                   context=dict(leaf=c['index'], axis=c['axis'], derivative=d,
                                                branch=branch, sign=sign, control=k),
                                   initial_rows=at, box_rows=boxes)


def solve(run, binary, screen, method):
    full_begin = time.monotonic()
    models, contexts, powers = prepare(run)
    matrices = [dict(index=c['index'], key=[c['episode'], c['axis'], c['generation'], c['leaf']],
                     rhs_revision=c['rhs_revision'], **models[(c['episode'], c['axis'], c['generation'], c['leaf'])]['problem'])
                for c in contexts]
    for p in matrices:
        p['matrix_sha256'] = matrix_sha(p)
    name = ('basis_' if method == 'basis' else '') + ('screen' if screen else 'complete')
    if not (run / 'matrices.json.xz').exists():
        save(run / 'matrices.json.xz', matrices)
    else:
        assert load(run / 'matrices.json.xz') == matrices
    begin = time.monotonic()
    command = [str(binary), '--solve']
    save(run / (name+'_command.json'), dict(argv=command, started_monotonic=begin))
    count, invalid = 0, []
    with (run / (name+'_stderr.txt')).open('x') as stderr:
        child = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                 stderr=stderr, text=True, bufsize=1)
        try:
            with lzma.open(run / (name+'_raw.jsonl.xz'), 'xt', preset=1) as target:
                for count, request in enumerate(requests(models, contexts, powers, screen), 1):
                    request['id'] = count-1
                    child.stdin.write(json.dumps(request, allow_nan=False)+'\n')
                    child.stdin.flush()
                    line = child.stdout.readline()
                    if not line:
                        raise RuntimeError('solver terminated before result')
                    raw = json.loads(line)
                    assert raw['input'] == request
                    result = raw['result']
                    at, boxes = request['initial_rows'], request['box_rows']
                    dual = result['dual']
                    if result.get('dual_layout') == 'original_then_box':
                        m = len(request['problem']['b'])
                        assert len(dual) == m+boxes
                        expanded = dual[:at]+dual[m:]+dual[at:m]
                    else:
                        expanded = dual[:at]+[0.]*boxes+dual[at:]
                    result['backend_dual'] = dual
                    result['dual'] = expanded
                    result['bound'] = result['certified_bound']
                    record = {k: v for k, v in request.items() if k != 'problem'}
                    record['result'] = result
                    if result['valid']:
                        record['upper'] = upward(F(result['bound'])+F(request['objective_pad'])+F(request['additive'][1]))
                    else:
                        record['upper'] = None
                        invalid.append(record['id'])
                    target.write(json.dumps(record, allow_nan=False)+'\n')
                    target.flush()
            child.stdin.close()
            rc = child.wait(timeout=30)
            assert not child.stdout.read(), 'unexpected extra solver output'
        except BaseException:
            child.kill()
            child.wait()
            raise
        finally:
            child.stdout.close()
    report = dict(records=count, invalid_ids=invalid, exit_code=rc,
                  solve_and_required_encoding_wall_s=time.monotonic()-begin,
                  full_input_prepare_solve_encoding_output_wall_s=time.monotonic()-full_begin,
                  support_method=method,
                  H_s=0, full_source_gate_pass=False, full_offline_goal_pass=False)
    save(run / (name+'_execution.json'), report)
    print(json.dumps(report), flush=True)
    assert rc == 0


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--run', required=True, type=Path)
    parser.add_argument('--binary', required=True, type=Path)
    parser.add_argument('--screen', action='store_true')
    parser.add_argument('--method', choices=['native', 'basis'], default='native')
    args = parser.parse_args()
    solve(args.run.resolve(), args.binary.resolve(), args.screen, args.method)


if __name__ == '__main__':
    main()

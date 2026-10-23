"""Prepare evaluation-only exact lowers; never read the new producer's output.

The frozen six cases have 84 future witnesses inherited by identity and checked
again on their complete current binary64 rows. Each of the 36 current queries
gets one fixed HiGHS call and the original finite exact-vertex reconstruction.
There is no retry, tuning, producer primal, GT, or source qualification here.
"""
import argparse
from fractions import Fraction as F
import hashlib
import json
import math
import os
from pathlib import Path
import platform
import sys
import time

import verify_joint as identity
from verify_direction import feasible_lower, file_sha256, lower_vertex, require

ROOT = Path(__file__).resolve().parents[4]
SCREEN_SHA = '52e3d8225fc5b93289d212ce1cb2d5828128d95dfc75eedc5e34a1f49231bcec'
FRACTION_HELPER_SHA = 'b17c77e812343b9e34f7d8ae15069205efb91547aa29c871afb3e9eed3512631'
SOURCES = (
    ('contact_direct_future_support_20261023', 1100,
     '39263dfd2cf2899ce262844647a2e01fa2b6d68f1df2247375f253506edd27fe',
     'a22474760ddd99c3fb069ccec56935b6d6bada33f003cca4840e926a823da046'),
    ('contact_endpoint_curvature_envelope_20261023', 2750,
     'fd13e1195d7c4591d4499c0652c118ea6cc78a1875ec1c8259f9dc8d6c05a335',
     '692586b690c4b3874de950ca753a8b75003aa8c782b34f6ff60b54fcadd0facc'))
OPTIONS = dict(presolve=False, maxiter=100, primal_feasibility_tolerance=1e-9,
               dual_feasibility_tolerance=1e-9, ipm_optimality_tolerance=1e-9)
METHOD = dict(schema='contact_joint_independent_lower_v1', future_queries=84,
              current_queries=36, method='highs-ds', options=OPTIONS,
              bounds=[-1, 1], all_original_rows_retained=True,
              repeated_unitbox_does_not_change_feasible_set=True,
              exact_reconstruction='original lower_vertex: greedy independent rows, then n-of-(n+3) nearest faces',
              reconstruction_upper='exact sum(abs(binary64 q)); no producer bound',
              retry=False, producer_output_read=False, producer_primal_used=False,
              GT_read=False, H_s=0, source_gate_pass=False,
              full_offline_goal_pass=False, adoptable=False)


def save(path, value):
    with path.open('x') as target:
        json.dump(value, target, indent=2, allow_nan=False)
        target.write('\n')
        target.flush()
        os.fsync(target.fileno())


def raw_json(value):
    """Keep all OptimizeResult fields, including failed/nonfinite diagnostics."""
    if isinstance(value, dict):
        return {str(k): raw_json(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [raw_json(v) for v in value]
    if hasattr(value, 'tolist'):
        return raw_json(value.tolist())
    if hasattr(value, 'item'):
        return raw_json(value.item())
    if isinstance(value, float) and not math.isfinite(value):
        return 'NaN' if math.isnan(value) else ('+Infinity' if value > 0 else '-Infinity')
    require(value is None or type(value) in (bool, int, float, str), 'UNSUPPORTED_RAW_RESULT_TYPE')
    return value


def load_cases(path):
    require(file_sha256(path) == SCREEN_SHA, 'FROZEN_SCREEN_SHA_CHANGED')
    source = list(identity.records(path))
    require(len(source) == 7, 'SCREEN_CASE_COUNT')
    summary = source[-1][2]
    require(summary == dict(record='battery_preparation_summary', cases=6, queries=120, phase_cases=0),
            'SCREEN_SUMMARY_CHANGED')
    artifacts = identity.load_193_artifacts()
    for index, (_, _, case) in enumerate(source[:-1]):
        require(identity.integer(case['id']) == index, 'SCREEN_CASE_ORDER')
        identity.qualify_193_case(case, artifacts, index)
    return [item[2] for item in source[:-1]], artifacts['inputs_sha256']


def frozen_futures():
    found, hashes = {}, {}
    for name, count, report_sha, direction_sha in SOURCES:
        directory = ROOT/'build'/name
        report_path, direction_path = directory/'independent_report.json', directory/'direction_native.jsonl.xz'
        for path, expected in ((report_path, report_sha), (direction_path, direction_sha)):
            require(file_sha256(path) == expected, 'FROZEN_FUTURE_SHA_CHANGED: '+str(path))
            hashes[str(path)] = expected
        report = json.loads(report_path.read_text())
        require(report['pass_math'] is True and report['complete_support'] is True and
                report['queries'] == report['expected_queries'] == count and
                len(report['support_proofs']) == count, 'INCOMPLETE_OLD_FUTURE_PROOF')
        require(report['inputs_sha256']['direction_native.jsonl.xz'] == direction_sha,
                'OLD_REPORT_DIRECTION_SHA_LINK')
        directions = list(identity.records(direction_path))
        require(len(directions) == count, 'OLD_DIRECTION_COUNT')
        for number, ((line, digest, native), proof) in enumerate(zip(directions, report['support_proofs'])):
            request, output = native['input'], native['output']
            require(type(request['id']) is int and request['id'] == proof['id'] == number and
                    proof['pass'] is True, 'OLD_QUERY_ID_OR_MATH_LINK')
            model = request['model']
            context = dict(leaf=model['index'], axis=model['key'][1], derivative=0,
                           sign=request['sign'], tau_index=request['tau_index'], tau=request['tau'])
            require(proof['context'] == context, 'OLD_PROOF_DIRECTION_CONTEXT_LINK')
            if model['index'] not in identity.SELECTED:
                continue
            require(request['origin'] == request['current_time'] == request['curve']['reference'] == 1009.65,
                    'OLD_FUTURE_CLOCK_LINK')
            key = model['index'], request['sign'], request['tau']
            require(key not in found, 'DUPLICATE_FROZEN_FUTURE')
            found[key] = dict(point_exact=proof['lower_point_exact'], lower_exact=proof['lower_exact'],
                q=output['q'], model=model, context=context,
                source=dict(kind='FROZEN_CERTIFIED_WITNESS', report_path=str(report_path),
                    report_sha256=report_sha, proof_id=proof['id'], direction_path=str(direction_path),
                    direction_sha256=direction_sha, direction_line=line,
                    direction_literal_sha256=digest))
    require(len(found) == 84, 'FROZEN_FUTURE_COVERAGE')
    return found, hashes


def reused_witness(case, query, old):
    model = old['model']
    require(model['key'] == case['key'] and model['rhs_revision'] == case['rhs_revision'] and
            model['frame_id'] == case['frame_id'] and model['samples'] == case['samples'] and
            model['spec'] == case['spec'], 'OLD_FUTURE_MODEL_VERSION_CHANGED')
    require(identity.bits_equal(old['q'], query['q']), 'OLD_FUTURE_Q_CHANGED')
    require(all(isinstance(v, str) for v in old['point_exact']), 'OLD_POINT_NOT_EXACT_RATIONAL')
    point = list(map(F, old['point_exact']))
    lower = feasible_lower(case['problem'], list(map(F, query['q'])), point)
    require(lower == F(old['lower_exact']), 'OLD_LOWER_VALUE_CHANGED')
    return witness(case, query, point, lower, old['source'])


def witness(case, query, point, lower, source):
    return dict(case_id=case['id'], query_id=query['id'], matrix_sha256=case['matrix_sha256'],
                q=query['q'], point_exact=list(map(str, point)), lower_exact=str(lower), source=source)


def independent_current(case, query, linprog, attempt, persist_raw):
    """Exactly one fixed full-problem discovery; every point is then checked exactly."""
    problem = case['problem']
    rows, _ = identity.matrix(problem)
    q = identity.vector(query['q'], problem['columns'])
    require(query['context']['kind'] == 'current', 'NOT_CURRENT_QUERY')
    start = time.perf_counter()
    try:
        result = linprog([-float(v) for v in q],
            A_ub=[[float(v) for v in row] for row in rows], b_ub=problem['b'],
            bounds=[(-1., 1.)]*problem['columns'], method='highs-ds', options=dict(OPTIONS))
    except (ValueError, TypeError, ArithmeticError, RuntimeError, OSError) as error:
        attempt['exception'] = dict(reason=str(error), error_type=type(error).__name__)
        raise
    finally:
        attempt['LP_call_elapsed_s'] = time.perf_counter()-start
        if 'exception' in attempt:
            attempt['raw_receipt'] = persist_raw(attempt)
    raw = raw_json(dict(result))
    attempt['raw'] = raw
    # 原raw先独占写出/fsync，再开始可能较慢的精确顶点重建；失败不丢这次求解。
    attempt['raw_receipt'] = persist_raw(attempt)
    require(raw['success'] is True and type(raw['status']) is int and raw['status'] == 0,
            'INDEPENDENT_HIGHS_FAILED')
    require(type(raw['nit']) is int and 0 <= raw['nit'] <= 100, 'INDEPENDENT_HIGHS_ITERATIONS')
    primal = result['x']
    primal = primal.tolist() if hasattr(primal, 'tolist') else list(primal)
    identity.vector(primal, problem['columns'])
    # The unitbox is an exact analytic cap, not an unverified LP or producer upper.
    # This preserves the old fixed greedy/nearby enumeration without tuning it to a result.
    exact_start = time.perf_counter()
    try:
        best, count, stats = lower_vertex(problem, q, primal, sum(map(abs, q), F(0)))
        attempt.update(attempted_vertices=count, exact_reconstruction=stats)
        require(best is not None, 'NO_EXACT_FEASIBLE_VERTEX')
        lower, point, ids = best
        require(feasible_lower(problem, q, point) == lower, 'EXACT_LOWER_RECHECK_FAILED')
    finally:
        attempt['exact_reconstruction_elapsed_s'] = time.perf_counter()-exact_start
    return witness(case, query, point, lower,
        dict(kind='INDEPENDENT_HIGHS_FULL_PROBLEM', attempt_id=attempt['attempt_id'],
             method='highs-ds', options=dict(OPTIONS), active_rows=list(ids) if ids is not None else [],
             exact_method='binary64_primal' if ids is None else 'nearby_exact_vertex',
             raw_receipt=attempt['raw_receipt']))


def evaluate(cases, frozen, linprog, emit, persist_raw):
    witnesses, failures = [], []
    for case in cases:
        for query in case['queries']:
            started = time.perf_counter()
            context = query['context']
            attempt = dict(attempt_id=20*case['id']+query['id'], case_id=case['id'],
                query_id=query['id'], model_index=case['model_index'],
                matrix_sha256=case['matrix_sha256'], q=query['q'], context=context,
                method='FROZEN_CERTIFIED_WITNESS' if context['kind'] == 'future' else 'INDEPENDENT_HIGHS_FULL_PROBLEM',
                raw=None, LP_attempted=False, pass_lower=False)
            try:
                if context['kind'] == 'future':
                    key = case['model_index'], context['sign'], context['tau']
                    lower = reused_witness(case, query, frozen[key])
                else:
                    attempt['LP_attempted'] = True
                    lower = independent_current(case, query, linprog, attempt, persist_raw)
                attempt.update(pass_lower=True, witness=lower)
                witnesses.append(lower)
            except (ValueError, KeyError, TypeError, ArithmeticError, RuntimeError, OSError) as error:
                attempt.update(reason=str(error), error_type=type(error).__name__)
                failures.append(dict(case_id=case['id'], query_id=query['id'], reason=str(error)))
            attempt['query_elapsed_s'] = time.perf_counter()-started
            emit(attempt)
    return witnesses, failures


def prepare(inputs, output_dir):
    start = time.perf_counter()
    output_dir.mkdir()
    hashes, witnesses, failures, complete = {}, [], [], False
    counts = dict(attempts=0, LP_attempts=0, frozen_attempts=0)
    try:
        helper = Path(sys.modules['verify_direction'].__file__).resolve()
        hashes = {str(inputs): file_sha256(inputs), str(helper): file_sha256(helper),
                  str(Path(identity.__file__).resolve()): file_sha256(Path(identity.__file__)),
                  str(Path(__file__).resolve()): file_sha256(Path(__file__))}
        require(file_sha256(helper) == FRACTION_HELPER_SHA, 'EXACT_RECONSTRUCTION_HELPER_CHANGED')
        cases, artifact_hashes = load_cases(inputs)
        frozen, future_hashes = frozen_futures()
        hashes.update(artifact_hashes)
        hashes.update(future_hashes)
        import scipy
        import numpy
        from scipy.optimize import linprog
        environment = dict(python=sys.version, executable=sys.executable, platform=platform.platform(),
            scipy=scipy.__version__, numpy=numpy.__version__,
            linprog_source=str(Path(sys.modules[linprog.__module__].__file__).resolve()),
            linprog_source_sha256=file_sha256(Path(sys.modules[linprog.__module__].__file__)),
            env={name: os.environ.get(name) for name in
                 ('OMP_NUM_THREADS', 'OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS', 'LD_LIBRARY_PATH')})
        save(output_dir/'method_before_execution.json', dict(method=METHOD,
            input_sha256=hashes, environment=environment, argv=sys.argv))
        raw_dir = output_dir/'lp_raw'
        raw_dir.mkdir()
        def persist_raw(attempt):
            path = raw_dir/(str(attempt['attempt_id'])+'.json')
            save(path, dict(attempt, method=METHOD, input_sha256=hashes))
            return dict(path=str(path), sha256=file_sha256(path))
        with (output_dir/'attempts.jsonl').open('x') as journal:
            def emit(attempt):
                counts['attempts'] += 1
                counts['LP_attempts'] += int(attempt['LP_attempted'])
                counts['frozen_attempts'] += int(not attempt['LP_attempted'])
                journal.write(json.dumps(attempt, allow_nan=False)+'\n')
                journal.flush()
                os.fsync(journal.fileno())
            witnesses, failures = evaluate(cases, frozen, linprog, emit, persist_raw)
        complete = not failures and len(witnesses) == 120 and counts == dict(attempts=120, LP_attempts=36, frozen_attempts=84)
    except (ValueError, KeyError, TypeError, ArithmeticError, RuntimeError, OSError, ImportError) as error:
        failures.append(dict(reason=str(error), error_type=type(error).__name__))
    after = {name: file_sha256(Path(name)) for name in hashes if Path(name).exists()}
    unchanged = hashes == after
    complete = complete and unchanged
    report = dict(all_lower_witnesses_certified=complete, witnesses=witnesses, failures=failures,
        counts=counts, expected_witnesses=120, input_sha256_before=hashes,
        input_sha256_after=after, inputs_unchanged=unchanged,
        candidate_tightness_evaluated_here=False, source_gate_pass=False,
        full_offline_goal_pass=False, H_s=0, adoptable=False)
    save(output_dir/'lower_witnesses.json', report)
    save(output_dir/'completion.json', dict(all_lower_witnesses_certified=complete,
        lower_witnesses_sha256=file_sha256(output_dir/'lower_witnesses.json'),
        attempts_sha256=file_sha256(output_dir/'attempts.jsonl') if (output_dir/'attempts.jsonl').exists() else None,
        entry_to_before_completion_output_s=time.perf_counter()-start,
        complete_interpreter_and_output_wall_requires_external_receipt=True, **counts))
    return 0 if complete else 1


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--inputs', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args(argv)
    return prepare(args.inputs.resolve(), args.output_dir.resolve())


if __name__ == '__main__':
    raise SystemExit(main())

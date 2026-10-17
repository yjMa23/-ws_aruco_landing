"""Zero-solve generated value/Jacobian/Hessian and original finite-difference qualification."""
import argparse
import ctypes as ct
import hashlib
import importlib.util
import json
from pathlib import Path
import sys

import casadi as ca
import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT/'scripts'))
import generate_terminal_impact_ablation_ocp as ablation


def module(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    result = importlib.util.module_from_spec(spec); spec.loader.exec_module(result)
    return result


def close(actual, expected, budget=1e-9):
    a, b = np.asarray(actual), np.asarray(expected)
    assert a.shape == b.shape and np.isfinite(a).all() and np.isfinite(b).all()
    error = float(np.max(np.abs(a-b))) if a.size else 0.
    assert error <= budget, (error, budget)
    return error


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--common-terminal-constraints', action='store_true')
    parser.add_argument('--landing', type=Path, required=True); parser.add_argument('--frozen', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True); args = parser.parse_args(); assert not args.output.exists()
    manifest = json.loads((args.landing/'manifest.json').read_text()); variant = manifest['variant']
    if variant == 'TRACKING_ONLY':
        assert manifest.get('common_terminal_constraints', False) == args.common_terminal_constraints
    config = json.loads(args.config.read_text())
    ocp = ablation.build_ocp(config, args.landing, variant,
                            common_terminal_constraints=args.common_terminal_constraints); model = ocp.model
    original = ablation.full.build_ocp(config, args.landing, 'EXACT', 0, 'PROJECT', 1e-8)
    v = ca.vertcat(model.x, model.u, model.p); ux = ca.vertcat(model.u, model.x)
    expressions = [model.disc_dyn_expr, model.cost_y_expr, model.cost_y_expr_e, model.con_h_expr, model.con_h_expr_e]
    canonical = [original.model.disc_dyn_expr, original.model.cost_y_expr, original.model.cost_y_expr_e,
                 original.model.con_h_expr, original.model.con_h_expr_e]
    function = ca.Function('ablation_values', [v], expressions)
    unmasked = ca.Function('full_values', [ca.vertcat(original.model.x, original.model.u, original.model.p)], canonical)
    all_values = ca.vertcat(*expressions); jacobian = ca.Function('ablation_jac', [v], [ca.jacobian(all_values, v)])
    pinned = module('ablation_pinned_functions', ROOT/'src/aruco_precision_landing_cpp/test/terminal_nmpc_offline/test_landing_contract.py')
    library = ct.CDLL(str((args.landing/'libacados_ocp_solver_terminal_landing.so').resolve()))
    specs = []
    def register(name, expression, terminal=False, kind='cost'):
        local_ux = model.x if terminal else ux
        lam = ca.SX.sym('lambda_'+str(len(specs)), expression.numel())
        jac = ca.jacobian(expression, local_ux).T
        hess = ca.hessian(ca.dot(lam, expression), local_ux)[0]
        value_jac_hess = ca.Function('expected_'+str(len(specs)), [v, lam], [expression, jac, hess])
        suffix = {'dyn': '_fun_jac_hess', 'cost': '_fun_jac_ut_xt', 'constraint': '_fun_jac_uxt_zt_hess'}[kind]
        generated = pinned.PinnedGeneratedFunction('terminal_landing_'+name+suffix, library)
        generated_hessian = pinned.PinnedGeneratedFunction('terminal_landing_'+name+'_hess', library) if kind == 'cost' else None
        specs.append((name, kind, terminal, expression.numel(), value_jac_hess, generated, generated_hessian))
    register('dyn_disc_phi', expressions[0], kind='dyn')
    register('cost_y', expressions[1]); register('cost_y_0', expressions[1])
    register('cost_y_e', expressions[2], terminal=True)
    register('constr_h', expressions[3], kind='constraint'); register('constr_h_0', expressions[3], kind='constraint')
    register('constr_h_e', expressions[4], terminal=True, kind='constraint')
    samples = []; hashes = {}
    for path in sorted(args.frozen.glob('SYN_*/request_0/request.json')):
        request = json.loads(path.read_text())['request']; assert request['variant'] == 0 and request['active_steps'] == 20
        hashes[str(path)] = hashlib.sha256(path.read_bytes()).hexdigest()
        x = np.asarray(request['x0']); u = np.asarray(request['previous_control']); physical = np.asarray(request['physical33'])
        for k in (0, 10, 20):
            samples.append(np.r_[x, u, u, request['deck_nodes'][k], physical, 0., 0.])
    assert len(hashes) == 6 and len(samples) == 18
    if args.common_terminal_constraints:
        # 成本对照须覆盖原Center/NoAtt runtime映射，不能只验证默认flags。
        samples = [np.r_[sample[:-2], center, attitude] for sample in samples
                   for center, attitude in ((0., 0.), (1., 0.), (0., 1.), (1., 1.))]
    maximum = 0.; finite_ratio = 0.; value_calls = derivative_calls = 0
    for sample in samples:
        actual = function(sample); full_values = [np.asarray(e) for e in unmasked(sample)]
        if variant == 'TRACKING_ONLY':
            full_values[2][12:] = 0.
            if not args.common_terminal_constraints: full_values[4][24:] = 1.
        elif variant == 'IMPACT_CAPTURE_ONLY': full_values[1][:12] = 0.; full_values[2][:12] = 0.
        for got, expected in zip(actual, full_values): maximum = max(maximum, close(got, expected))
        for name, kind, terminal, dimension, expected_function, generated, generated_hessian in specs:
            lam = np.linspace(.01, .02, dimension); expected = expected_function(sample, lam)
            x, u, p = sample[:14], np.empty(0) if terminal else sample[14:18], sample[18:]
            if kind == 'dyn': inputs = [x, u, lam, p]
            elif kind == 'constraint': inputs = [x, u, lam, np.empty(0), p]
            else: inputs = [x, u, np.empty(0), np.empty(0), p]
            assert [len(z) for z in inputs] == [generated.numel_in(k) for k in range(generated.n_in())], name
            got = generated.call(inputs); maximum = max(maximum, close(got[0], expected[0]), close(got[1], expected[1]))
            if kind == 'cost':
                hessian_args = [x, u, np.empty(0), lam, np.empty(0), p]
                maximum = max(maximum, close(generated_hessian.call(hessian_args)[0], expected[2]))
            else: maximum = max(maximum, close(got[2], expected[2]))
            value_calls += 1; derivative_calls += 2
        exact_jac = np.asarray(jacobian(sample))
        for column in range(18):
            epsilon = 1e-6*max(1., abs(sample[column])); plus, minus = sample.copy(), sample.copy()
            plus[column] += epsilon; minus[column] -= epsilon
            fplus = np.concatenate([np.asarray(e).reshape(-1) for e in function(plus)])
            fminus = np.concatenate([np.asarray(e).reshape(-1) for e in function(minus)])
            finite = (fplus-fminus)/(2*epsilon)
            ratio = float(np.max(np.abs(finite-exact_jac[:, column])/(3e-6+2e-5*np.abs(finite))))
            finite_ratio = max(finite_ratio, ratio); assert ratio <= 1., (variant, column, ratio)
    generated_json = json.loads((args.landing/'terminal_landing.json').read_text()); options = generated_json['solver_options']
    for name, expected in {'hessian_approx': 'EXACT', 'qp_solver_cond_ric_alg': 0, 'regularize_method': 'PROJECT',
                           'nlp_solver_max_iter': 100, 'nlp_solver_tol_stat': 1e-8}.items(): assert options[name] == expected
    np.testing.assert_array_equal(options['time_steps'], np.full(20, .05))
    out = {'pass': True, 'variant': variant, 'common_terminal_constraints': args.common_terminal_constraints,
           'generated_library_sha256': hashlib.sha256((args.landing/'libacados_ocp_solver_terminal_landing.so').read_bytes()).hexdigest(),
           'generated_manifest_sha256': hashlib.sha256((args.landing/'manifest.json').read_bytes()).hexdigest(),
           'solver_calls': 0, 'sample_count': len(samples),
           'generated_value_calls': value_calls, 'generated_derivative_checks': derivative_calls,
           'max_generated_symbolic_error': maximum, 'max_finite_difference_budget_ratio': finite_ratio,
           'original_input_sha256': hashes, 'runtime': False, 'formal': False, 'real_H_s': 0}
    with args.output.open('x') as f: json.dump(out, f, indent=2); f.write('\n')
    print(json.dumps({k: value for k, value in out.items() if k != 'original_input_sha256'}))


if __name__ == '__main__':
    main()

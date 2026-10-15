#!/usr/bin/env python3
"""Landing OCP wiring/channel/Jacobian tests using only canonical frozen expressions.

No optimizer invocation. The optional failed iterate is diagnostic math input only and
can never become a candidate, solver initialization, warm history, or plant command.
"""
from __future__ import annotations
import argparse
import hashlib
import time
import ctypes as ct
import json
from pathlib import Path
import sys
import struct
import unittest
import casadi as ca
import numpy as np

ROOT = Path(__file__).resolve().parents[4]
sys.path.insert(0, str(ROOT / 'scripts'))
import generate_terminal_landing_ocp as landing
import generate_terminal_nmpc_model as frozen

ARGS = None


def selected_ocp():
    """Use the mode of this process's actual generated arm; the config default is unchanged."""
    generated = json.loads((ARGS.landing / 'terminal_landing.json').read_text())
    return landing.build_ocp(json.loads(ARGS.config.read_text()), ARGS.landing,
                             generated['solver_options']['hessian_approx'],
                             generated['solver_options']['qp_solver_cond_ric_alg'],
                             generated['solver_options']['regularize_method'],
                             generated['solver_options']['nlp_solver_tol_stat'])


def array(value):
    return np.asarray(value, dtype=float).reshape(-1)

class PinnedGeneratedFunction:
    """acados v0.4.0 codegen uses 32-bit casadi_int; not CasADi external()'s ABI."""
    def __init__(self, name, library):
        self.library = library
        self.function = getattr(library, name)
        self.function.argtypes = [ct.POINTER(ct.POINTER(ct.c_double)),
                                  ct.POINTER(ct.POINTER(ct.c_double)),
                                  ct.POINTER(ct.c_int), ct.POINTER(ct.c_double), ct.c_int]
        self.function.restype = ct.c_int
        self._n_in = getattr(library, name + '_n_in')
        self._n_in.argtypes = []; self._n_in.restype = ct.c_int
        self._n_out = getattr(library, name + '_n_out')
        self._n_out.argtypes = []; self._n_out.restype = ct.c_int
        self._sparsity_in = getattr(library, name + '_sparsity_in')
        self._sparsity_in.argtypes = [ct.c_int]
        self._sparsity_in.restype = ct.POINTER(ct.c_int)
        self._sparsity_out = getattr(library, name + '_sparsity_out')
        self._sparsity_out.argtypes = [ct.c_int]
        self._sparsity_out.restype = ct.POINTER(ct.c_int)
        work = getattr(library, name + '_work')
        work.argtypes = [ct.POINTER(ct.c_int)] * 4
        work.restype = ct.c_int
        sizes = [ct.c_int() for _ in range(4)]
        if work(*(ct.byref(v) for v in sizes)) != 0:
            raise RuntimeError('generated workspace query failed')
        self.sizes = [v.value for v in sizes]

    def n_in(self):
        return self._n_in()

    def numel_in(self, index):
        sp = self._sparsity_in(index)
        return sp[0] * sp[1]

    def call(self, args):
        narg, nres, niw, nw = self.sizes
        inputs = [np.ascontiguousarray(v, dtype=np.float64) for v in args]
        argp = (ct.POINTER(ct.c_double) * max(narg, self.n_in()))()
        for i, value in enumerate(inputs):
            argp[i] = value.ctypes.data_as(ct.POINTER(ct.c_double))
        outputs = []
        nnz_outputs = []
        for i in range(self._n_out()):
            sp = self._sparsity_out(i)
            rows, cols = sp[0], sp[1]
            nnz_outputs.append(np.zeros(sp[2 + cols], dtype=np.float64))
            outputs.append(np.zeros((rows, cols), dtype=np.float64))
        resp = (ct.POINTER(ct.c_double) * max(nres, len(outputs)))()
        for i, value in enumerate(nnz_outputs):
            resp[i] = value.ctypes.data_as(ct.POINTER(ct.c_double))
        iw = (ct.c_int * max(niw, 1))(); work = (ct.c_double * max(nw, 1))()
        if self.function(argp, resp, iw, work, 0) != 0:
            raise RuntimeError('generated C function evaluation failed')
        for i, output in enumerate(outputs):
            sp = self._sparsity_out(i)
            cols = sp[1]
            for col in range(cols):
                for entry in range(sp[2 + col], sp[3 + col]):
                    row = sp[3 + cols + entry]
                    output[row, col] = nnz_outputs[i][entry]
        return outputs


class LandingContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.cfg = json.loads(ARGS.config.read_text())
        cls.ocp = selected_ocp()
        m = cls.ocp.model
        cls.v = ca.vertcat(m.x, m.u, m.p)
        cls.expressions = [m.disc_dyn_expr, m.cost_y_expr, m.cost_y_expr_e,
                           m.con_h_expr, m.con_h_expr_e]
        y = ca.vertcat(*cls.expressions)
        cls.fun = ca.Function('landing_contract_y', [cls.v], [y])
        cls.jac = ca.Function('landing_contract_jac', [cls.v], [ca.jacobian(y, cls.v)])
        cls.frozen = frozen.build_functions(.05)
        snapshot = json.loads(ARGS.snapshot.read_text())
        cls.snapshot = snapshot
        cls.samples = []
        for prefix in snapshot['prefix']:
            req = prefix['request']; candidate = prefix['validated_candidate']
            for k in (0, 5, 10, 19, 20):
                cls.samples.append(np.r_[candidate['z'][k], candidate['u'][min(k, 19)],
                                        req['deck_nodes'][k], req['physical33'], 0., 0.])
        req = snapshot['request']
        for k in (0, 10, 20):
            cls.samples.append(np.r_[snapshot['initialization']['z'][k],
                                    snapshot['initialization']['u'][min(k, 19)],
                                    req['deck_nodes'][k], req['physical33'], 0., 0.])
        if ARGS.diagnostic_iterate:
            diagnostic = json.loads(ARGS.diagnostic_iterate.read_text())
            for k in (0, 10, 20):
                cls.samples.append(np.r_[diagnostic['z'][k], diagnostic['u'][min(k, 19)],
                                        req['deck_nodes'][k], req['physical33'], 0., 0.])
        if ARGS.emit_cpp_samples:
            with ARGS.emit_cpp_samples.open('x', encoding='ascii') as stream:
                stream.write(str(len(cls.samples)) + '\n')
                for sample in cls.samples:
                    stream.write(' '.join(f'{struct.unpack("<Q", struct.pack("<d", float(value)))[0]:016x}'
                                          for value in sample[:70]) + '\n')
        cls.shared = ARGS.landing / 'libacados_ocp_solver_terminal_landing.so'
        cls.loaded_library = ct.CDLL(str(cls.shared))
        cls.generated = [PinnedGeneratedFunction(name, cls.loaded_library) for name in (
            'terminal_landing_dyn_disc_phi_fun', 'terminal_landing_cost_y_fun',
            'terminal_landing_cost_y_e_fun', 'terminal_landing_constr_h_fun',
            'terminal_landing_constr_h_e_fun')]

    def test_layout_default_full_and_frozen_backend(self):
        self.assertEqual(self.ocp.model.x.numel(), 14)
        self.assertEqual(self.ocp.model.u.numel(), 4)
        self.assertEqual(self.ocp.model.p.numel(), 54)
        self.assertEqual([e.numel() for e in self.expressions], [14, 20, 15, 39, 42])
        np.testing.assert_array_equal(self.ocp.parameter_values[-2:], [0., 0.])
        options = self.ocp.solver_options
        for key, expected in {
            'integrator_type': 'DISCRETE', 'nlp_solver_type': 'SQP',
            'hessian_approx': json.loads((ARGS.landing / 'terminal_landing.json').read_text())['solver_options']['hessian_approx'],
            'qp_solver': 'PARTIAL_CONDENSING_HPIPM',
            'globalization': 'MERIT_BACKTRACKING', 'nlp_solver_max_iter': 100,
            'qp_solver_iter_max': 100, 'qp_solver_cond_N': 5, 'qp_solver_ric_alg': 0,
            'qp_solver_cond_ric_alg': json.loads((ARGS.landing / 'terminal_landing.json').read_text())['solver_options']['qp_solver_cond_ric_alg'],
            'levenberg_marquardt': 1e-6,
            'nlp_solver_tol_stat': json.loads((ARGS.landing / 'terminal_landing.json').read_text())['solver_options']['nlp_solver_tol_stat'],
            'nlp_solver_tol_eq': 1e-8, 'nlp_solver_tol_ineq': 1e-8,
            'nlp_solver_tol_comp': 1e-8}.items():
            self.assertEqual(getattr(options, key), expected, key)
        np.testing.assert_array_equal(options.time_steps, np.full(20, .05))
        self.assertEqual(ca.__version__, '3.6.7')

    def test_omitted_mode_preserves_default_gauss_newton(self):
        default = landing.build_ocp(self.cfg, ARGS.landing)
        explicit = landing.build_ocp(self.cfg, ARGS.landing, 'GAUSS_NEWTON')
        self.assertEqual(default.solver_options.hessian_approx, 'GAUSS_NEWTON')
        self.assertEqual(default.solver_options.qp_solver_cond_ric_alg, 1)
        self.assertEqual(default.solver_options.regularize_method, 'NO_REGULARIZE')
        self.assertEqual(default.solver_options.nlp_solver_tol_stat, 1e-8)
        serialize = lambda options: json.dumps(options.__dict__, sort_keys=True,
            default=lambda value: value.tolist() if isinstance(value, np.ndarray) else value)
        self.assertEqual(serialize(default.solver_options), serialize(explicit.solver_options))

    def test_condensing_selection_changes_only_one_effective_option(self):
        original = landing.build_ocp(self.cfg, ARGS.landing, 'EXACT', 1)
        selected = landing.build_ocp(self.cfg, ARGS.landing, 'EXACT', 0)
        encode = lambda value: json.loads(json.dumps(value.__dict__, sort_keys=True,
            default=lambda item: item.tolist() if isinstance(item, np.ndarray) else item))
        old, new = encode(original.solver_options), encode(selected.solver_options)
        changed = {key for key in new if new[key] != old[key]}
        self.assertEqual(changed, {'_AcadosOcpOptions__qp_solver_cond_ric_alg'})
        self.assertEqual(selected.solver_options.qp_solver_cond_ric_alg, 0)
        self.assertEqual(selected.solver_options.qp_solver_ric_alg, 0)
        with self.assertRaises(ValueError):
            landing.build_ocp(self.cfg, ARGS.landing, 'EXACT', 2)

    def test_project_selection_preserves_nlp_and_other_numerical_options(self):
        original = landing.build_ocp(self.cfg, ARGS.landing, 'EXACT', 0)
        selected = landing.build_ocp(self.cfg, ARGS.landing, 'EXACT', 0, 'PROJECT')
        encode = lambda options: json.loads(json.dumps(options.__dict__, sort_keys=True,
            default=lambda item: item.tolist() if isinstance(item, np.ndarray) else item))
        old, new = encode(original.solver_options), encode(selected.solver_options)
        self.assertEqual({key for key in new if new[key] != old[key]},
                         {'_AcadosOcpOptions__regularize_method'})
        self.assertEqual(selected.solver_options.reg_epsilon, 1e-4)
        for name in ('disc_dyn_expr', 'cost_y_expr', 'cost_y_expr_e', 'con_h_expr_0', 'con_h_expr', 'con_h_expr_e'):
            self.assertEqual(str(getattr(original.model, name)), str(getattr(selected.model, name)))
        with self.assertRaises(ValueError):
            landing.build_ocp(self.cfg, ARGS.landing, 'EXACT', 0, 'UNQUALIFIED')

    def test_stationarity_precision_is_one_option_with_frozen_default(self):
        original = landing.build_ocp(self.cfg, ARGS.landing, 'EXACT', 0, 'PROJECT')
        selected = landing.build_ocp(self.cfg, ARGS.landing, 'EXACT', 0, 'PROJECT', 1e-11)
        encode = lambda options: json.loads(json.dumps(options.__dict__, sort_keys=True,
            default=lambda item: item.tolist() if isinstance(item, np.ndarray) else item))
        old, new = encode(original.solver_options), encode(selected.solver_options)
        self.assertEqual({key for key in new if new[key] != old[key]},
                         {'_AcadosOcpOptions__nlp_solver_tol_stat'})
        self.assertEqual(selected.solver_options.qp_solver_tol_stat, None)
        for key in ('nlp_solver_tol_eq', 'nlp_solver_tol_ineq', 'nlp_solver_tol_comp'):
            self.assertEqual(getattr(selected.solver_options, key), 1e-8)
        with self.assertRaises(ValueError):
            landing.build_ocp(self.cfg, ARGS.landing, 'EXACT', 0, 'PROJECT', 1e-7)

    def test_full_value_and_jacobian_match_frozen_reference(self):
        rows = np.r_[10:24, 70:90, 90:105, 105:144, 144:186]
        for sample in self.samples:
            with self.subTest(position_x=float(sample[0])):
                ref = array(self.frozen['terminal_all'](sample[:70]))[rows]
                actual = array(self.fun(sample))
                np.testing.assert_allclose(actual, ref, atol=1e-9, rtol=0)
                ref_jac = np.asarray(self.frozen['terminal_all_jac'](sample[:70]))[rows, :]
                actual_jac = np.asarray(self.jac(sample))[:, :70]
                np.testing.assert_allclose(actual_jac, ref_jac, atol=1e-9, rtol=0)

    def test_a_att_only_removes_terminal_attitude_and_rate_channels(self):
        sample = self.samples[0].copy()
        sample[11:14] += [.03, -.02, .01]
        sample[15:18] += [-.02, .03, -.01]
        full = array(self.fun(sample))
        sample[-1] = 1.
        no_att = array(self.fun(sample))
        np.testing.assert_array_equal(full[:34], no_att[:34])  # dynamics + all stage residuals
        np.testing.assert_array_equal(full[49:88], no_att[49:88])  # all path margins
        removed_residual = np.arange(40, 46)
        removed_constraints = np.array([125, 126])
        self.assertGreater(np.max(np.abs(full[removed_residual])), 1e-6)
        np.testing.assert_array_equal(no_att[removed_residual], np.zeros(6))
        np.testing.assert_array_equal(no_att[removed_constraints], np.ones(2))
        unaffected = np.setdiff1d(np.arange(130), np.r_[removed_residual, removed_constraints])
        np.testing.assert_array_equal(full[unaffected], no_att[unaffected])
        sample[-1] = 0.
        np.testing.assert_array_equal(array(self.fun(sample)), full)

    def test_a_cp_only_changes_contact_position_velocity_channels(self):
        sample = self.samples[4].copy()
        full = array(self.fun(sample)); sample[-2] = 1.
        center = array(self.fun(sample))
        changed = np.r_[14:20, 34:40, 124]
        unchanged = np.setdiff1d(np.arange(130), changed)
        np.testing.assert_array_equal(full[unchanged], center[unchanged])
        self.assertGreater(np.max(np.abs(full[changed] - center[changed])), 1e-6)

    def test_memory_and_terminal_control_semantics(self):
        previous = self.snapshot['prefix'][-1]
        observations = [
            ('previous_validated_terminal', previous['validated_candidate']['z'][20], previous['request']),
            ('shifted_rerolled_terminal', self.snapshot['initialization']['z'][20], self.snapshot['request'])]
        for label, z, request in observations:
            impact = array(self.frozen['terminal_impact'](np.r_[z, z[10:14], request['deck_nodes'][20], request['physical33']]))
            print(f'{label}: normal_velocity={impact[0]:.17g}, impulse={impact[4]:.17g}, separation={impact[6]:.17g}')
        sample = self.samples[0].copy()
        before = array(self.fun(sample))
        sample[14:18] += [.1, .02, -.01, .03]
        after = array(self.fun(sample))
        np.testing.assert_array_equal(after[10:14], sample[14:18])
        np.testing.assert_array_equal(before[34:49], after[34:49])
        np.testing.assert_array_equal(before[88:], after[88:])
        sample[11:14] += [.02, -.01, .03]
        memory_changed = array(self.fun(sample))
        self.assertGreater(np.max(np.abs(after[34:49] - memory_changed[34:49])), 1e-6)

    def test_generated_shared_library_math_is_current_for_all_variants(self):
        for source in self.samples:
            for variant in ([0., 0.], [1., 0.], [0., 1.]):
                v = source.copy(); v[-2:] = variant
                outputs = []
                for function in self.generated:
                    args = []
                    for i in range(function.n_in()):
                        size = function.numel_in(i)
                        if size == 14: args.append(v[:14])
                        elif size == 4: args.append(v[14:18])
                        elif size == 54: args.append(v[18:])
                        elif size == 0: args.append(np.empty(0))
                        else: raise AssertionError(f'unexpected generated input size {size}')
                    result = function.call(args)
                    self.assertEqual(len(result), 1)
                    outputs.append(array(result[0]))
                np.testing.assert_allclose(np.concatenate(outputs), array(self.fun(v)), atol=1e-9, rtol=0)

    def test_cost_time_scaling_is_exactly_once(self):
        np.testing.assert_array_equal(np.diag(self.ocp.cost.W), self.cfg['residual']['stage_weight_diagonal'])
        np.testing.assert_array_equal(np.diag(self.ocp.cost.W_e), self.cfg['residual']['terminal_weight_diagonal'])
        generated = json.loads((ARGS.landing / 'terminal_landing.json').read_text())
        np.testing.assert_array_equal(generated['solver_options']['time_steps'], np.full(20, .05))
        for item in self.snapshot['prefix']:
            req = item['request']; candidate = item['validated_candidate']
            cost = 0.
            for k in range(20):
                v = np.r_[candidate['z'][k], candidate['u'][k], req['deck_nodes'][k], req['physical33'], 0., 0.]
                r = array(self.fun(v))[14:34]
                cost += .5 * .05 * float(r @ self.ocp.cost.W @ r)
            v = np.r_[candidate['z'][20], candidate['u'][19], req['deck_nodes'][20], req['physical33'], 0., 0.]
            r = array(self.fun(v))[34:49]
            cost += .5 * float(r @ self.ocp.cost.W_e @ r)
            self.assertLessEqual(abs(cost - candidate['cost']), 1e-10)

    def test_frozen_finite_difference_rule_near_exact_failed_request(self):
        # Same 1e-6*max(1,|input|), 3e-6+2e-5*|fd| rule as generated_model_test.cpp.
        # Raw quaternion perturbations are symbolic local derivative probes, not solver inputs;
        # their norms stay within the frozen interior mathematical domain (0.5,1.5).
        # Do not probe the stiff epsilon parameter itself at near-zero impact velocity:
        # that is not a state/control derivative and changing it is forbidden for this task.
        worst = 0.
        for original in (self.samples[0], self.samples[-3], self.samples[-2]):
            v = original.copy()
            jac = np.asarray(self.jac(v))
            for column in range(37):  # z14, u4, deck19; physical parameters held fixed.
                step = 1e-6 * max(1., abs(v[column]))
                plus = v.copy(); minus = v.copy()
                plus[column] += step; minus[column] -= step
                fd = (array(self.fun(plus)) - array(self.fun(minus))) / (2 * step)
                ratio = np.max(np.abs(fd - jac[:, column]) / (3e-6 + 2e-5 * np.abs(fd)))
                worst = max(worst, float(ratio))
        print(f'landing near-request finite-difference maximum tolerance ratio={worst:.17g}')
        self.assertLessEqual(worst, 1.)

# 完整 primal-dual 诊断和回归保留在已有 canonical contract 文件内。
# 这里只调用 AD/矩阵分解，不导入 NLP/QP optimizer，不更改被测 iterate。
STATIONARITY_ATOL = 5e-11
MATRIX_ATOL = 1e-9
MATRIX_RTOL = 2e-12
STATE_NAMES = ['p_G_x', 'p_G_y', 'p_G_z', 'v_G_x', 'v_G_y', 'v_G_z',
               'q_w', 'q_x', 'q_y', 'q_z', 'a_T', 'a_omega_x', 'a_omega_y', 'a_omega_z']
CONTROL_NAMES = ['u_T', 'u_omega_x', 'u_omega_y', 'u_omega_z']


def maximum_absolute(value):
    return float(np.max(np.abs(value))) if np.size(value) else 0.


def matrix_tolerance_ratio(actual, reference):
    return maximum_absolute((actual - reference) /
                            (MATRIX_ATOL + MATRIX_RTOL * np.maximum(1., np.abs(reference))))


def block_diagonal(blocks):
    size = sum(b.shape[0] for b in blocks)
    result = np.zeros((size, size))
    offset = 0
    for block in blocks:
        width = block.shape[0]
        result[offset:offset + width, offset:offset + width] = block
        offset += width
    return result


def feasible_tangent(jacobians):
    """delta z0=0; 全部374变量对80个控制增量的切映射，含a_next=u。"""
    states = np.zeros((14, 80))
    rows = []
    worst = 0.
    for k, jac in enumerate(jacobians):
        controls = np.zeros((4, 80)); controls[:, 4*k:4*k+4] = np.eye(4)
        local = np.vstack([controls, states])
        rows.append(local)
        next_states = jac @ local
        worst = max(worst, maximum_absolute(next_states - jac[:, 4:] @ states - jac[:, :4] @ controls))
        states = next_states
    rows.append(states)
    return np.vstack(rows), worst


def generalized_modes(exact, metric):
    metric = (metric + metric.T) / 2
    lower = np.linalg.cholesky(metric)
    white = np.linalg.solve(lower, exact)
    white = np.linalg.solve(lower, white.T).T
    values, vectors = np.linalg.eigh((white + white.T) / 2)
    direction = np.linalg.solve(lower.T, vectors[:, -1])
    return values, direction


class InitialConstraintCoverageGate(unittest.TestCase):
    """首节点真实函数/Jacobian/边界资格化，不以JSON数字代替数学证据。"""
    @classmethod
    def setUpClass(cls):
        LandingContractTest.setUpClass.__func__(cls)
        m = cls.ocp.model
        cls.h0 = ca.Function('initial_path_contract', [cls.v], [m.con_h_expr_0])
        cls.h0_jac = ca.Function('initial_path_contract_jac', [cls.v],
                                 [ca.jacobian(m.con_h_expr_0, cls.v)])
        cls.generated_h0 = PinnedGeneratedFunction('terminal_landing_constr_h_0_fun', cls.loaded_library)
        cls.generated_h0_jac = PinnedGeneratedFunction('terminal_landing_constr_h_0_fun_jac_uxt_zt', cls.loaded_library)
        cls.generated_path = PinnedGeneratedFunction('terminal_landing_constr_h_fun', cls.loaded_library)

    @staticmethod
    def generated_args(sample):
        return [sample[:14], sample[14:18], np.empty(0), sample[18:]]

    def test_generated_stage_zero_has_frozen_path_margins(self):
        generated = json.loads((ARGS.landing / 'terminal_landing.json').read_text())
        self.assertEqual(generated['dims']['nh'], 39)
        self.assertEqual(generated['dims']['nh_e'], 42)
        self.assertEqual(generated['dims']['nbx_0'], 14)
        self.assertEqual(generated['dims']['nh_0'], 39,
                         'Confirmed implementation coverage gap: initial path39 is not wired to acados; '
                         'candidate validation is not a substitute for OCP constraint binding.')
        self.assertEqual(self.ocp.model.con_h_expr_0.numel(), 39)
        self.assertEqual([self.generated_h0.numel_in(i) for i in range(self.generated_h0.n_in())], [14, 4, 0, 54])
        np.testing.assert_array_equal(self.ocp.constraints.lh_0, self.ocp.constraints.lh)
        np.testing.assert_array_equal(self.ocp.constraints.uh_0, self.ocp.constraints.uh)
        self.assertEqual(generated['constraints']['lh_0'], generated['constraints']['lh'])
        self.assertEqual(generated['constraints']['uh_0'], generated['constraints']['uh'])

    def test_initial_c_canonical_frozen_path_values_and_jacobians(self):
        for sample in self.samples:
            args = self.generated_args(sample)
            h = array(self.h0(sample))
            jac = np.asarray(self.h0_jac(sample))
            np.testing.assert_allclose(h, array(self.fun(sample))[49:88], atol=1e-9, rtol=0)
            np.testing.assert_allclose(jac, np.asarray(self.jac(sample))[49:88], atol=1e-9, rtol=0)
            np.testing.assert_allclose(h, array(self.frozen['terminal_path_margins'](sample[:70])), atol=1e-9, rtol=0)
            np.testing.assert_allclose(jac[:, :70], np.asarray(self.frozen['terminal_path_margins_jac'](sample[:70])), atol=1e-9, rtol=0)
            np.testing.assert_allclose(array(self.generated_h0.call(args)[0]), h, atol=1e-9, rtol=0)
            np.testing.assert_allclose(array(self.generated_path.call(args)[0]), h, atol=1e-9, rtol=0)
            outputs = self.generated_h0_jac.call(args)
            np.testing.assert_allclose(array(outputs[0]), h, atol=1e-9, rtol=0)
            np.testing.assert_allclose(outputs[1].T, np.c_[jac[:, 14:18], jac[:, :14]], atol=1e-9, rtol=0)
            self.assertEqual(outputs[2].size, 0)

    def test_initial_generated_finite_difference_frozen_rule(self):
        worst = 0.
        for source in (self.samples[0], self.samples[-3], self.samples[-2]):
            jac = np.asarray(self.h0_jac(source))
            # 同一z/u/deck局部数学域；physical33通道由上面的完整AD对照验证。
            for column in range(37):
                step = 1e-6 * max(1., abs(source[column]))
                plus, minus = source.copy(), source.copy()
                plus[column] += step; minus[column] -= step
                fd = (array(self.generated_h0.call(self.generated_args(plus))[0]) -
                      array(self.generated_h0.call(self.generated_args(minus))[0])) / (2 * step)
                worst = max(worst, maximum_absolute((fd - jac[:, column]) / (3e-6 + 2e-5*np.abs(fd))))
        print(f'initial generated-C finite-difference maximum tolerance ratio={worst:.17g}')
        self.assertLessEqual(worst, 1.)

    def test_initial_amplitude_uses_u_and_slew_uses_request_previous_control(self):
        req = self.snapshot['request']
        original = np.r_[req['x0'], req['previous_control'], req['previous_control'],
                         req['deck_nodes'][0], req['physical33'], 0., 0.]
        for fixture in ('legal', 'slew_only', 'amplitude'):
            sample = original.copy()
            if fixture == 'slew_only': sample[14] += 3.3
            if fixture == 'amplitude': sample[14] = 31.
            h = array(self.generated_h0.call(self.generated_args(sample))[0])
            jac = self.generated_h0_jac.call(self.generated_args(sample))[1].T
            np.testing.assert_array_equal(sample[10:14], req['previous_control'])
            self.assertAlmostEqual(jac[20, 0], 1./30., places=12)
            self.assertEqual(jac[20, 14], 0.)
            self.assertAlmostEqual(jac[28, 0], -1./3., places=12)
            self.assertAlmostEqual(jac[28, 14], 1./3., places=12)
            if fixture == 'legal':
                self.assertGreaterEqual(float(np.min(h)), 0.)
                self.assertEqual(h[28], 1.)
            elif fixture == 'slew_only':
                self.assertGreaterEqual(float(np.min(h[20:28])), 0.)
                self.assertAlmostEqual(h[28], -.1, places=12)
            else:
                self.assertLess(h[21], 0.)
            np.testing.assert_allclose(h, array(self.h0(sample)), atol=1e-9, rtol=0)

    def test_initial_path_not_removed_by_any_ablation(self):
        for original in self.samples:
            full = array(self.generated_h0.call(self.generated_args(original))[0])
            for flags in ([0., 0.], [1., 0.], [0., 1.]):
                sample = original.copy(); sample[-2:] = flags
                np.testing.assert_array_equal(array(self.generated_h0.call(self.generated_args(sample))[0]), full)
            # A-PRED用runtime首节点ZOH，首节点d0本身不变；并无关闭path的flag。
            req = self.snapshot['request']
            sample = original.copy(); sample[18:37] = req['deck_nodes'][0]
            np.testing.assert_allclose(array(self.generated_h0.call(self.generated_args(sample))[0]),
                                       array(self.generated_path.call(self.generated_args(sample))[0]), atol=1e-9, rtol=0)


class SameInputQualificationTest(unittest.TestCase):
    """跨绑定版本只允许已解释的覆盖差异；normal promotion由独立严格门裁决。"""
    @classmethod
    def setUpClass(cls):
        cls.directory = ARGS.same_input_replay
        cls.original = json.loads(ARGS.snapshot.read_text())
        cls.repaired_source = json.loads((cls.directory / 'original_snapshot.json').read_text())
        cls.labels = ['CURRENT_prefix_0', 'CURRENT_prefix_1', 'CURRENT_policy', 'B_reset_cold', 'C_fresh_cold']
        cls.new = {label: json.loads((cls.directory / (label + '.json')).read_text()) for label in cls.labels}
        cls.old = {label: json.loads((ARGS.legacy_replay / (label + '.json')).read_text()) for label in cls.labels}

    def test_original_binary_identity_and_metadata_are_preserved(self):
        binary = ARGS.snapshot.with_suffix('')
        self.assertEqual(hashlib.sha256(binary.read_bytes()).hexdigest(),
                         '25ad82c10c16220deed5e74d0ad4e6c8f996bf766fc184b0fee327cb84d9a250')
        self.assertEqual(binary.read_bytes(), (self.directory / 'original_snapshot_roundtrip.bin').read_bytes())
        self.assertEqual(self.original, self.repaired_source)
        self.assertEqual(len(self.repaired_source['initialization']['lam'][0]), 28)

    def test_only_initial_binding_and_output_locations_changed_in_generated_problem(self):
        old = json.loads((ARGS.legacy_landing / 'terminal_landing.json').read_text())
        new = json.loads((ARGS.landing / 'terminal_landing.json').read_text())
        self.assertEqual(old['dims']['nh_0'], 0); self.assertEqual(new['dims']['nh_0'], 39)
        self.assertEqual(old['constraints']['lh_0'], []); self.assertEqual(old['constraints']['uh_0'], [])
        self.assertEqual(new['constraints']['lh_0'], new['constraints']['lh'])
        self.assertEqual(new['constraints']['uh_0'], new['constraints']['uh'])
        self.assertIsNone(old['model']['con_h_expr_0'])
        self.assertIsNotNone(new['model']['con_h_expr_0'])
        for key in ('code_export_directory', 'json_file'):
            old.pop(key); new.pop(key)
        for section, keys in [('dims', ['nh_0']), ('constraints', ['lh_0', 'uh_0']), ('model', ['con_h_expr_0'])]:
            for key in keys: old[section].pop(key); new[section].pop(key)
        self.assertEqual(old, new, 'unexplained extra backend problem/config change')
        checked = []
        for subdir in ('terminal_landing_model', 'terminal_landing_cost', 'terminal_landing_constraints'):
            for path in sorted((ARGS.legacy_landing / subdir).glob('*.c')):
                self.assertEqual(path.read_bytes(), (ARGS.landing / subdir / path.name).read_bytes(), str(path))
                checked.append(str(path.relative_to(ARGS.legacy_landing)))
        # 严格比较文件集合而非手算数量；只允许新增初始h0及其Jacobian两个C文件。
        new_files = {str(path.relative_to(ARGS.landing))
                     for subdir in ('terminal_landing_model', 'terminal_landing_cost', 'terminal_landing_constraints')
                     for path in (ARGS.landing / subdir).glob('*.c')}
        self.assertEqual(new_files, set(checked) | {
            'terminal_landing_constraints/terminal_landing_constr_h_0_fun.c',
            'terminal_landing_constraints/terminal_landing_constr_h_0_fun_jac_uxt_zt.c'})
        print('unchanged generated dynamics/cost/path/terminal C sources:', checked)

    def test_cross_binding_cold_primal_and_same_binding_full_state_determinism(self):
        old = self.old['C_fresh_cold']['attempts'][0]['initial']
        fresh = self.new['C_fresh_cold']['attempts'][0]
        reset = self.new['B_reset_cold']['attempts'][0]
        self.assertEqual(fresh['initial'], reset['initial'])
        self.assertEqual(fresh['final_iterate'], reset['final_iterate'])
        for key in ('raw', 'sqp_iterations', 'residuals', 'statistics', 'evaluated_cost'):
            self.assertEqual(fresh[key], reset[key])
        for key in ('z', 'u', 'submitted_runtime_parameters'):
            np.testing.assert_array_equal(np.asarray(old[key], dtype=np.float64).view(np.uint64),
                                          np.asarray(fresh['initial'][key], dtype=np.float64).view(np.uint64))
        self.assertEqual(len(old['lam'][0]), 28); self.assertEqual(len(fresh['initial']['lam'][0]), 106)
        for initial in (old, fresh['initial'], reset['initial']):
            for values in initial['pi'] + initial['lam']:
                np.testing.assert_array_equal(values, np.zeros(len(values)))

    def assert_complete_candidate(self, result):
        self.assertEqual(result['raw'], 0)
        self.assertEqual(result['semantic'], 'VALIDATED_CANDIDATE')
        self.assertIsNotNone(result['candidate'])
        self.assertLessEqual(result['elapsed_s'], 1.)
        self.assertLessEqual(result['kkt_max'], 1e-7)
        self.assertLessEqual(result['dynamics_defect'], 1e-8)
        self.assertLessEqual(result['quaternion_norm_error'], 1e-8)
        self.assertGreaterEqual(result['minimum_path_margin'], -1e-8)
        self.assertGreaterEqual(result['minimum_terminal_margin'], -1e-8)
        self.assertGreaterEqual(result['minimum_raw_gap_m'], 0.)
        self.assertEqual(result['negative_raw_gap_count'], 0)
        self.assertTrue(np.isfinite(np.asarray(result['candidate']['z'])).all())
        self.assertTrue(np.isfinite(np.asarray(result['candidate']['u'])).all())

    def test_prefix_differences_are_recorded_and_current_candidates_fully_validated(self):
        for i in range(2):
            label = f'CURRENT_prefix_{i}'
            for result in (self.old[label], self.new[label]): self.assert_complete_candidate(result)
            self.assert_complete_candidate(json.loads((self.directory / (label + '_candidate_validation.json')).read_text()))
            self.assertEqual(self.old[label]['candidate'], self.original['prefix'][i]['validated_candidate'])
            diff = json.loads((self.directory / (label + '_difference.json')).read_text())
            for key in ('z', 'u'):
                expected = np.asarray(self.new[label]['candidate'][key]) - np.asarray(self.old[label]['candidate'][key])
                np.testing.assert_array_equal(diff[key + '_new_minus_old'], expected)
            self.assertEqual(diff['cost_new_minus_old'], self.new[label]['candidate']['cost'] - self.old[label]['candidate']['cost'])
            print(label, 'max z/u change:', maximum_absolute(diff['z_new_minus_old']), maximum_absolute(diff['u_new_minus_old']))
            next_label = 'CURRENT_prefix_1' if i == 0 else 'CURRENT_policy'
            req = self.original['prefix'][1]['request'] if i == 0 else self.original['request']
            delta = maximum_absolute(np.asarray(self.new[label]['candidate']['u'][0]) - req['previous_control'])
            expected_mode = 'RESET_COLD' if delta > 1e-8 else 'EXISTING_WARM'
            self.assertEqual(self.new[next_label]['attempts'][0]['initialization_mode'], expected_mode)
            if delta > 1e-8:
                self.assertIn('previous applied control', self.new[next_label]['warm_start_reason'])
            print(next_label, 'previous_control delta=', delta, 'normal eligibility:', expected_mode)

    def test_runtime_layout_uses_actual_initial_path_multipliers(self):
        for label in self.labels:
            result = self.new[label]
            if result['raw'] != 0: self.assertIsNone(result['candidate'])
            for index, attempt in enumerate(result['attempts']):
                backend = json.loads((self.directory / f'{label}_attempt_{index}_final_backend.json').read_text())
                self.assertEqual(backend['solver_calls'], 0)
                self.assertTrue(backend['primal_dual_bitwise_unchanged'])
                for k, stage in enumerate(backend['stages']):
                    self.assertEqual(stage['nh'], 39 if k < 20 else 42)
                    self.assertEqual(stage['nbx'], 14 if k == 0 else 0)
                    self.assertEqual(stage['nbu'], 0); self.assertEqual(stage['ng'], 0); self.assertEqual(stage['ns'], 0)
                    self.assertTrue(stage['constraint_function_bound']); self.assertTrue(stage['constraint_jacobian_bound'])
                    self.assertEqual(stage['lambda_order'], 'lb_z,lh,ub_z,uh')
                    for key in ('initial', 'final_iterate'):
                        self.assertEqual(len(attempt[key]['lam'][k]), 106 if k == 0 else 78 if k < 20 else 84)
                    self.assertEqual(len(stage['inequality_mask']), len(attempt['final_iterate']['lam'][k]))


class CanonicalStationarity:
    """同一OCP的完整梯度/曲率求值；没有另建控制模型或另一优化器。"""
    def __init__(self, ocp):
        self.ocp = ocp
        m = ocp.model
        w = ca.vertcat(m.u, m.x)
        pi = ca.SX.sym('diagnostic_pi', 14)
        mu = ca.SX.sym('diagnostic_mu', 39)
        mue = ca.SX.sym('diagnostic_mu_terminal', 42)
        r, re = m.cost_y_expr, m.cost_y_expr_e
        cost = .5 * .05 * ca.mtimes([r.T, ca.DM(ocp.cost.W), r])
        terminal_cost = .5 * ca.mtimes([re.T, ca.DM(ocp.cost.W_e), re])
        jacr, jacre = ca.jacobian(r, w), ca.jacobian(re, m.x)
        self.stage = ca.Function('complete_stage_derivatives', [m.x, m.u, m.p, pi, mu], [
            cost, ca.gradient(cost, w), ca.hessian(cost, w)[0],
            .05 * ca.mtimes([jacr.T, ca.DM(ocp.cost.W), jacr]),
            m.con_h_expr, ca.jacobian(m.con_h_expr, w),
            m.disc_dyn_expr, ca.jacobian(m.disc_dyn_expr, w),
            ca.hessian(ca.dot(pi, m.disc_dyn_expr), w)[0],
            ca.hessian(ca.dot(mu, m.con_h_expr), w)[0]])
        self.terminal = ca.Function('complete_terminal_derivatives', [m.x, m.p, mue], [
            terminal_cost, ca.gradient(terminal_cost, m.x), ca.hessian(terminal_cost, m.x)[0],
            ca.mtimes([jacre.T, ca.DM(ocp.cost.W_e), jacre]),
            m.con_h_expr_e, ca.jacobian(m.con_h_expr_e, m.x),
            ca.hessian(ca.dot(mue, m.con_h_expr_e), m.x)[0]])
        self.f = ca.Function('diagnostic_canonical_F', [m.x, m.u, m.p], [m.disc_dyn_expr])
        self.r = ca.Function('diagnostic_canonical_r', [m.x, m.u, m.p], [r])
        self.re = ca.Function('diagnostic_canonical_re', [m.x, m.p], [re])
        self.impact = ca.Function('diagnostic_canonical_impact', [m.x, m.p],
                                 [frozen.impact_output(m.x[:10], m.x[10:14], m.p[:19], m.p[19:52])])
        self.channels = {
            'stage_position_velocity': (False, 0, 6),
            'stage_attitude_rate': (False, 6, 12),
            'control_effort': (False, 12, 16),
            'control_slew': (False, 16, 20),
            'terminal_position_velocity': (True, 0, 6),
            'terminal_attitude_rate': (True, 6, 12),
            'terminal_impulse_J': (True, 12, 13),
            'terminal_energy_E': (True, 13, 14),
            'terminal_separation_v_sep': (True, 14, 15),
        }
        self.channel_functions = {}
        for name, (terminal, begin, end) in self.channels.items():
            residual = (re if terminal else r)[begin:end]
            weights = (ocp.cost.W_e if terminal else .05 * ocp.cost.W)[begin:end, begin:end]
            variables = m.x if terminal else w
            channel_cost = .5 * ca.mtimes([residual.T, ca.DM(weights), residual])
            jac = ca.jacobian(residual, variables)
            inputs = [m.x, m.p] if terminal else [m.x, m.u, m.p]
            self.channel_functions[name] = ca.Function(name + '_curvature', inputs, [
                channel_cost, ca.hessian(channel_cost, variables)[0], ca.mtimes([jac.T, ca.DM(weights), jac])])

    def reduced_objective(self, initial, controls, parameters):
        decision = ca.MX.sym('reduced_controls', 80)
        z = ca.DM(initial)
        weighted = []
        for k in range(20):
            u = decision[4*k:4*k+4]
            p = ca.DM(parameters[k])
            weighted.append(ca.diag(ca.DM(np.sqrt(.05 * np.diag(self.ocp.cost.W)))) @ self.r(z, u, p))
            z = self.f(z, u, p)
        weighted.append(ca.diag(ca.DM(np.sqrt(np.diag(self.ocp.cost.W_e)))) @ self.re(z, parameters[20]))
        residual = ca.vertcat(*weighted)
        value = .5 * ca.dot(residual, residual)
        gradient = ca.gradient(value, decision)
        jac = ca.jacobian(residual, decision)
        fun = ca.Function('strict_rollout_reduced_objective', [decision],
                          [value, gradient, ca.hessian(value, decision)[0], jac.T @ jac, z])
        return [np.asarray(v) for v in fun(controls.reshape(-1))]

    def evaluate(self, label, attempt, backend):
        captured = attempt['final_iterate']
        z = np.asarray(captured['z'], dtype=float)
        u = np.asarray(captured['u'], dtype=float)
        p = np.asarray(captured['submitted_runtime_parameters'], dtype=float)
        pis = np.asarray(captured['pi'], dtype=float)
        lams = [np.asarray(v, dtype=float) for v in captured['lam']]
        sizes = [18] * 20 + [14]
        costs, dynamics, inequalities, bounds = [], [], [], []
        hcost, hgn, hdyn, hineq, hlm, jacobians = [], [], [], [], [], []
        channels = {name: {'exact': [], 'gn': [], 'cost': 0.} for name in self.channels}
        stage_values, minimum_margins, defects = [], [], []
        max_backend_component_error = 0.
        max_hessian_ratio = 0.
        cost_value = 0.
        for k, size in enumerate(sizes):
            nb = 14 if k == 0 else 0
            lam = lams[k]
            nh = len(backend['stages'][k]['inequality_mask']) // 2 - nb
            expected_h = 39 if k < 20 else 42
            if lam.shape != (2*(nb+nh),) or nh not in ((0, 39) if k == 0 else (expected_h,)):
                raise ValueError(f'{label}: stage{k} unexpected multiplier layout {lam.shape}, nh={nh}')
            lower, upper = lam[:nb+nh], lam[nb+nh:]
            # 兼容只读legacy诊断的NH0=0；修复版的39项使用实际upper-lower乘子。
            # 当前runtime门另强制NH0=39，绝不将新增乘子默认为零。
            mu = upper[nb:] - lower[nb:] if nh else np.zeros(expected_h)
            if k < 20:
                values = [np.asarray(v) for v in self.stage(z[k], u[k], p[k], pis[k], mu)]
                val, grad, hc, gn, h, jh, fk, jf, hd, hi = values
                dyn = jf.T @ pis[k]
                if k > 0:
                    dyn[4:] -= pis[k-1]
                jacobians.append(jf)
                defects.append(maximum_absolute(fk.reshape(-1) - z[k+1]))
            else:
                val, grad, hc, gn, h, jh, hi = [np.asarray(v) for v in self.terminal(z[k], p[k], mu)]
                dyn = -pis[k-1].copy()
                hd = np.zeros((14, 14))
            grad = grad.reshape(-1)
            ineq = jh.T @ mu
            bound = np.zeros(size)
            if k == 0:
                bound[4:] = upper[:14] - lower[:14]
            lm = np.eye(size) * 1e-6 * (.05 if k < 20 else 1.)
            stat = grad + dyn + ineq + bound
            reference = backend['stages'][k]
            backend_hessian = np.asarray(reference['hessian_with_lm_column_major']).reshape((size, size), order='F')
            expected_hessian = hc + hd + hi + lm if self.ocp.solver_options.hessian_approx == 'EXACT' else gn + lm
            max_hessian_ratio = max(max_hessian_ratio, matrix_tolerance_ratio(expected_hessian, backend_hessian))
            for actual, key in [(grad, 'cost_gradient'), (dyn, 'dynamics_gradient'),
                                (ineq + bound, 'inequality_gradient_including_bounds')]:
                max_backend_component_error = max(max_backend_component_error,
                                                  maximum_absolute(actual - np.asarray(reference[key])))
            costs.append(grad); dynamics.append(dyn); inequalities.append(ineq); bounds.append(bound)
            hcost.append(hc); hgn.append(gn); hdyn.append(hd); hineq.append(hi); hlm.append(lm)
            minimum_margins.append(float(np.min(h)))
            cost_value += float(val.item())
            groups = ({'control': slice(0, 4), 'position': slice(4, 7), 'velocity': slice(7, 10),
                       'quaternion': slice(10, 14), 'memory': slice(14, 18)} if k < 20 else
                      {'position': slice(0, 3), 'velocity': slice(3, 6),
                       'quaternion': slice(6, 10), 'memory': slice(10, 14)})
            stage_values.append({'stage': k, 'infinity_norm': maximum_absolute(stat),
                                 'variable_groups': {name: maximum_absolute(stat[indices]) for name, indices in groups.items()},
                                 'signed_stationarity': stat.tolist(),
                                 'cost': grad.tolist(), 'dynamics': dyn.tolist(),
                                 'constraint': ineq.tolist(), 'bound': bound.tolist(),
                                 'backend_nonlinear_constraint_count': nh,
                                 'physical_margin_count': expected_h,
                                 'lambda_nonzero_count': int(np.count_nonzero(lam)),
                                 'upper_lambda_max': maximum_absolute(upper),
                                 'fixed_bound_gradient_max': maximum_absolute(bound),
                                 'minimum_margin': minimum_margins[-1]})
            for name, (terminal, _, _) in self.channels.items():
                if terminal == (k == 20):
                    inputs = (z[k], p[k]) if terminal else (z[k], u[k], p[k])
                    cv, ch, cg = self.channel_functions[name](*inputs)
                    channels[name]['cost'] += float(cv)
                    channels[name]['exact'].append(np.asarray(ch))
                    channels[name]['gn'].append(np.asarray(cg))
                else:
                    channels[name]['exact'].append(np.zeros((size, size)))
                    channels[name]['gn'].append(np.zeros((size, size)))
        components = {key: np.concatenate(value) for key, value in
                      [('cost', costs), ('dynamics', dynamics), ('constraint', inequalities), ('bound', bounds)]}
        stat = sum(components.values())
        backend_stat = np.concatenate([np.asarray(s['stationarity']) for s in backend['stages']])
        scale = np.maximum(1., sum(np.abs(v) for v in components.values()))
        vector_ratio = maximum_absolute((stat - backend_stat) /
                                        (STATIONARITY_ATOL + 64*np.finfo(float).eps*scale))
        worst = int(np.argmax(np.abs(stat)))
        stage = min(worst // 18, 20)
        local_index = worst - 18*stage
        names = CONTROL_NAMES + STATE_NAMES if stage < 20 else STATE_NAMES
        maximum = {'stage': stage, 'variable': names[local_index], 'local_index': local_index,
                   'signed_value': float(stat[worst]),
                   'contributions': {key: float(value[worst]) for key, value in components.items()}}
        if stage < 20 and local_index < 4:
            maximum['variable_group'] = 'control'
        else:
            state_index = local_index - (4 if stage < 20 else 0)
            maximum['variable_group'] = ('position' if state_index < 3 else 'velocity' if state_index < 6
                                         else 'quaternion' if state_index < 10 else 'memory')
        tangent, tangent_error = feasible_tangent(jacobians)
        Hcost, GN, HD, HI, LM = map(block_diagonal, [hcost, hgn, hdyn, hineq, hlm])
        HL = Hcost + HD + HI
        projected_gn = tangent.T @ GN @ tangent
        projected_lm = tangent.T @ LM @ tangent
        metric = projected_gn + projected_lm
        projected_lagrangian = tangent.T @ HL @ tangent
        ratios, direction = generalized_modes(projected_lagrangian, metric)
        full_direction = tangent @ direction
        channel_details, channel_exact, channel_gn = {}, np.zeros_like(Hcost), np.zeros_like(GN)
        arrays = {'T': tangent, 'full_stationarity': stat, 'backend_full_stationarity': backend_stat,
                  'multiple_shooting_cost_hessian': Hcost, 'multiple_shooting_lagrangian_hessian': HL,
                  'gn_hessian': GN, 'lm_hessian': LM, 'dynamics_hessian': HD, 'constraint_hessian': HI,
                  'projected_gn': projected_gn, 'projected_lm': projected_lm,
                  'projected_lagrangian': projected_lagrangian, 'dominant_control_direction': direction}
        for name, channel in channels.items():
            exact, gn = block_diagonal(channel['exact']), block_diagonal(channel['gn'])
            channel_exact += exact; channel_gn += gn
            channel_details[name] = {
                'cost': channel['cost'],
                'exact_curvature': float(full_direction @ exact @ full_direction),
                'gn_curvature': float(full_direction @ gn @ full_direction),
                'exact_minus_gn': float(full_direction @ (exact - gn) @ full_direction),
            }
            arrays[name + '_exact_projected'] = tangent.T @ exact @ tangent
            arrays[name + '_gn_projected'] = tangent.T @ gn @ tangent
        dynamics_curvature = float(full_direction @ HD @ full_direction)
        constraint_curvature = float(full_direction @ HI @ full_direction)
        lm_curvature = float(full_direction @ LM @ full_direction)
        # reduced objective在精确rollout定义上求导；不替换真实multiple-shooting输出。
        reduced_cost, reduced_grad, reduced_h, reduced_gn, reduced_terminal = self.reduced_objective(
            np.asarray(attempt['initial']['z'][0]), u, p)
        reduced_ratios, _ = generalized_modes(reduced_h, reduced_gn)
        # 成本协态只用于导数恒等式；并非替换后端pi，不参与任何solve。
        objective_pi = costs[20].copy()
        objective_dyn_hessian = [np.zeros((18, 18)) for _ in range(20)] + [np.zeros((14, 14))]
        for k in reversed(range(20)):
            values = self.stage(z[k], u[k], p[k], objective_pi, np.zeros(39))
            objective_dyn_hessian[k] = np.asarray(values[8])
            objective_pi = jacobians[k][:, 4:].T @ objective_pi + costs[k][4:]
        off_manifold_identity = tangent.T @ (Hcost + block_diagonal(objective_dyn_hessian)) @ tangent
        # A failed multiple-shooting iterate can have a nonzero dynamics defect.
        # The reduced identity is valid only at the SAME strict rollout used above,
        # not at that different observed iterate. Keep the old comparison as evidence.
        # This is read-only canonical function evaluation, never solver initialization.
        rollout = [np.asarray(attempt['initial']['z'][0], dtype=float)]
        rollout_cost_hessians, rollout_cost_gradients, rollout_jacobians = [], [], []
        for k in range(20):
            values = self.stage(rollout[k], u[k], p[k], np.zeros(14), np.zeros(39))
            rollout_cost_hessians.append(np.asarray(values[2]))
            rollout_cost_gradients.append(array(values[1]))
            rollout_jacobians.append(np.asarray(values[7]))
            rollout.append(array(values[6]))
        end_values = self.terminal(rollout[20], p[20], np.zeros(42))
        rollout_cost_hessians.append(np.asarray(end_values[2]))
        adjoint = array(end_values[1])
        rollout_dynamics_hessians = [np.zeros((18, 18)) for _ in range(20)] + [np.zeros((14, 14))]
        for k in reversed(range(20)):
            values = self.stage(rollout[k], u[k], p[k], adjoint, np.zeros(39))
            rollout_dynamics_hessians[k] = np.asarray(values[8])
            adjoint = rollout_jacobians[k][:, 4:].T @ adjoint + rollout_cost_gradients[k][4:]
        rollout_tangent, _ = feasible_tangent(rollout_jacobians)
        reduced_identity = rollout_tangent.T @ (
            block_diagonal(rollout_cost_hessians) + block_diagonal(rollout_dynamics_hessians)) @ rollout_tangent
        cache = attempt['cached_linearization']
        cached_jacs = [np.hstack([np.asarray(b).reshape((14, 4), order='F'),
                                 np.asarray(a).reshape((14, 14), order='F')])
                       for a, b in zip(cache['dynamics_a'], cache['dynamics_b'])]
        cached_tangent, _ = feasible_tangent(cached_jacs)
        cached_hessian = block_diagonal([np.asarray(h).reshape((n, n), order='F')
                                        for n, h in zip(sizes, cache['hessian_with_lm'])])
        arrays.update(reduced_objective_hessian=reduced_h, reduced_objective_gn=reduced_gn,
                      reduced_objective_gradient=reduced_grad,
                      reduced_objective_cost_adjoint_identity=reduced_identity,
                      original_off_manifold_cost_adjoint_comparison=off_manifold_identity,
                      actual_cached_qp_hessian=cached_hessian, actual_cached_qp_tangent=cached_tangent,
                      actual_cached_projected_qp=cached_tangent.T @ cached_hessian @ cached_tangent)
        impact = array(self.impact(z[20], p[20]))
        alpha = attempt['statistics'][-1][7]
        report = {
            'label': label, 'original_raw': attempt['raw'], 'sqp_iterations': attempt['sqp_iterations'],
            'qp_iterations_total': attempt['qp_iterations_total'], 'backend_elapsed_s': attempt['elapsed_s'],
            'cumulative_request_elapsed_s': attempt['cumulative_request_elapsed_s'],
            'cached_residual_iterate_index': attempt['cached_residual_iterate_index'],
            'final_output_iterate_index': attempt['final_output_iterate_index'],
            'original_cached_residuals': attempt['residuals'], 'final_backend_residuals': backend['residuals'],
            'complete_stationarity_infinity_norm': maximum_absolute(stat),
            'maximum_component': maximum, 'stages': stage_values,
            'full_stationarity_backend_max_abs_error': maximum_absolute(stat - backend_stat),
            'full_stationarity_tolerance_ratio': vector_ratio,
            'backend_component_max_abs_error': max_backend_component_error,
            'hessian_approx': self.ocp.solver_options.hessian_approx,
            'qp_hessian_backend_matrix_tolerance_ratio': max_hessian_ratio,
            'gn_plus_lm_backend_matrix_tolerance_ratio': max_hessian_ratio if self.ocp.solver_options.hessian_approx == 'GAUSS_NEWTON' else None,
            'exact_lagrangian_plus_lm_backend_matrix_tolerance_ratio': max_hessian_ratio if self.ocp.solver_options.hessian_approx == 'EXACT' else None,
            'channel_exact_sum_tolerance_ratio': matrix_tolerance_ratio(channel_exact, Hcost),
            'channel_gn_sum_tolerance_ratio': matrix_tolerance_ratio(channel_gn, GN),
            'lagrangian_sum_tolerance_ratio': matrix_tolerance_ratio(channel_exact + HD + HI, HL),
            'feasible_tangent_defect': tangent_error, 'actual_iterate_dynamics_defect': max(defects),
            'raw_quaternion_norm_error': maximum_absolute(np.linalg.norm(z[:, 6:10], axis=1) - 1),
            'cost': cost_value, 'cost_backend_absolute_error': abs(cost_value - backend['evaluated_cost']),
            'minimum_path_margin': min(minimum_margins[:20]), 'minimum_terminal_margin': minimum_margins[20],
            'generalized_lagrangian_over_gn_lm': ratios.tolist(),
            'projected_metric_min_eigenvalue': float(np.linalg.eigvalsh(metric)[0]),
            'projected_lagrangian_min_eigenvalue': float(np.linalg.eigvalsh(projected_lagrangian)[0]),
            'lm_projected_norm': float(np.linalg.norm(projected_lm, 2)),
            'lm_difference_from_80d_identity_max': maximum_absolute(projected_lm - 1e-6 * np.eye(80)),
            'dominant_direction_metric_norm_squared': float(direction @ metric @ direction),
            'channels_along_dominant_direction': channel_details,
            'dynamics_curvature': dynamics_curvature, 'constraint_curvature': constraint_curvature,
            'lm_curvature': lm_curvature,
            'dominant_curvature_sum_error': abs(sum(v['exact_curvature'] for v in channel_details.values()) +
                                               dynamics_curvature + constraint_curvature - float(ratios[-1])),
            'last_alpha': alpha, 'local_linear_mode_factor_not_observed_iteration_map': float(1 - alpha*ratios[-1]),
            'reduced_gradient_infinity_norm': maximum_absolute(reduced_grad), 'reduced_cost': float(reduced_cost.item()),
            'reduced_objective_generalized_exact_over_gn': reduced_ratios.tolist(),
            'reduced_rollout_terminal_difference': maximum_absolute(reduced_terminal.reshape(-1) - z[20]),
            'reduced_objective_cost_adjoint_identity_tolerance_ratio': matrix_tolerance_ratio(reduced_identity, reduced_h),
            'original_off_manifold_cost_adjoint_comparison_tolerance_ratio': matrix_tolerance_ratio(off_manifold_identity, reduced_h),
            'reduced_identity_same_rollout_terminal_error': maximum_absolute(rollout[20] - reduced_terminal.reshape(-1)),
            'reduced_identity_scope': 'SAME_STRICT_CANONICAL_ROLLOUT_DERIVATIVES_ONLY_NO_SOLVE_OR_WRITEBACK',
            'projected_lagrangian_minus_reduced_objective_max': maximum_absolute(projected_lagrangian - reduced_h),
            'terminal_impact': dict(zip(['normal_velocity', 'tangential_speed_squared', 'effective_mass',
                                         'smoothed_approach', 'J', 'E', 'v_sep'], impact.tolist())),
            'unavailable': ['intermediate primal/dual at cached iterate when cache and final differ',
                            'observed signed per-iteration error sequence', 'exact local iteration map'],
            'interpretation': 'Derivative-only evidence; raw status and original candidate gates are unchanged.'}
        return report, arrays


class StationarityContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.directory = ARGS.stationarity_replay
        cls.snapshot = json.loads(ARGS.snapshot.read_text())
        cls.inputs = {}
        labels = []
        cls.normal_not_reached = (cls.directory / 'normal_policy_not_reached.json').is_file()
        for i in range(len(cls.snapshot['prefix'])):
            label = f'CURRENT_prefix_{i}'
            path = cls.directory / (label + '.json')
            if not path.exists():
                if not cls.normal_not_reached: raise FileNotFoundError(path)
                break
            labels.append(label)
            prefix = json.loads(path.read_text())
            if prefix['candidate'] is None:
                if not cls.normal_not_reached: raise ValueError('failed prefix without NOT_REACHED evidence')
                break
        if not cls.normal_not_reached: labels.append('CURRENT_policy')
        elif (cls.directory / 'CURRENT_policy.json').exists():
            raise ValueError('normal target must not be run after prefix failure')
        labels += [label for label in ('B_reset_cold', 'C_fresh_cold') if (cls.directory / (label + '.json')).is_file()]
        for label in labels:
            cls.inputs[label] = json.loads((cls.directory / (label + '.json')).read_text())
        cls.canonical = CanonicalStationarity(selected_ocp())
        cls.reports, cls.arrays, cls.records = {}, {}, {}
        for label, result in cls.inputs.items():
            for index, attempt in enumerate(result['attempts']):
                name = f'{label}_attempt_{index}'
                backend = json.loads((cls.directory / (name + '_final_backend.json')).read_text())
                report, arrays = cls.canonical.evaluate(name, attempt, backend)
                cls.reports[name] = report
                cls.records[name] = (attempt, backend)
                for key, value in arrays.items():
                    cls.arrays[name + '__' + key] = value
                print(json.dumps({k: report[k] for k in ['label', 'original_raw',
                    'complete_stationarity_infinity_norm', 'maximum_component',
                    'full_stationarity_tolerance_ratio', 'hessian_approx', 'qp_hessian_backend_matrix_tolerance_ratio']}, ensure_ascii=False), flush=True)
        if ARGS.stationarity_output:
            cls.output = ARGS.stationarity_output
        else:
            cls.output = Path.cwd() / ('stationarity_contract_' + str(time.time_ns()) + '.json')
        cls.output.parent.mkdir(parents=True, exist_ok=True)
        archive = cls.output.with_suffix('.npz')
        with archive.open('xb') as stream:
            np.savez_compressed(stream, **cls.arrays)
        evidence = {str(path): hashlib.sha256(path.read_bytes()).hexdigest()
                    for path in sorted(cls.directory.glob('*.json'))}
        evidence[str(ARGS.config)] = hashlib.sha256(ARGS.config.read_bytes()).hexdigest()
        evidence[str(ARGS.snapshot)] = hashlib.sha256(ARGS.snapshot.read_bytes()).hexdigest()
        with cls.output.open('x', encoding='utf-8') as stream:
            json.dump({'schema': 'terminal-complete-stationarity-curvature-v1',
                       'scope': 'DIAGNOSTIC_ONLY_NOT_A_READINESS_ASSERTION',
                       'thresholds': {'stationarity_absolute': STATIONARITY_ATOL,
                                      'stationarity_roundoff_multiplier': 64,
                                      'matrix_absolute': MATRIX_ATOL, 'matrix_relative': MATRIX_RTOL,
                                      'tangent_absolute': 1e-10},
                       'source_hashes': evidence, 'matrix_archive': str(archive),
                       'matrix_archive_sha256': hashlib.sha256(archive.read_bytes()).hexdigest(),
                       'reports': cls.reports}, stream, indent=2, ensure_ascii=False, allow_nan=False)
            stream.write('\n')

    def test_runtime_options_cache_and_final_timing(self):
        for name, (a, b) in self.records.items():
            with self.subTest(name=name):
                self.assertFalse(a['eval_residual_at_max_iter'])
                self.assertEqual(b['stages'][0]['nh'], 39)
                self.assertEqual(b['stages'][0]['nbx'], 14)
                self.assertEqual(len(a['final_iterate']['lam'][0]), 106)
                self.assertEqual(a['configured_max_iterations'], 100)
                self.assertTrue(a['final_iterate_finite'])
                if a['raw'] in (0, 2):
                    expected = a['sqp_iterations'] - (1 if a['raw'] == 2 else 0)
                    self.assertEqual(a['cached_residual_iterate_index'], expected)
                    self.assertEqual(a['final_output_iterate_index'], a['sqp_iterations'])
                else:
                    # SQP's failure counter may count the failed QP, not an accepted update.
                    self.assertIsNone(a['cached_residual_iterate_index'])
                    self.assertIsNone(a['final_output_iterate_index'])
                    self.assertIn('UNAVAILABLE', a['residual_iterate_provenance'])
                cached = np.concatenate(a['cached_linearization']['stationarity'])
                self.assertLessEqual(abs(maximum_absolute(cached) - a['residuals'][0]), STATIONARITY_ATOL)
                if a['raw'] == 2:
                    self.assertEqual(a['statistics'][-1][1:5], a['statistics'][-2][1:5])
                    self.assertGreater(abs(b['residuals'][0] - a['residuals'][0]), STATIONARITY_ATOL)
                elif a['raw'] == 0:
                    np.testing.assert_allclose(b['residuals'], a['residuals'], atol=STATIONARITY_ATOL, rtol=0)

    def test_full_stationarity_including_bound_and_memory(self):
        for name, report in self.reports.items():
            with self.subTest(name=name):
                self.assertLessEqual(report['full_stationarity_tolerance_ratio'], 1.)
                self.assertLessEqual(report['backend_component_max_abs_error'], STATIONARITY_ATOL)
                # An early QP failure may leave the actual bound multipliers exactly zero.
                lam0 = np.asarray(self.records[name][0]['final_iterate']['lam'][0])
                half = len(lam0) // 2
                self.assertEqual(report['stages'][0]['fixed_bound_gradient_max'],
                                 maximum_absolute(lam0[half:half+14] - lam0[:14]))
                self.assertEqual(len(report['stages'][-1]['signed_stationarity']), 14)
                self.assertEqual(len(report['stages'][0]['signed_stationarity']), 18)
                self.assertLessEqual(abs(report['complete_stationarity_infinity_norm'] -
                                         report['final_backend_residuals'][0]), STATIONARITY_ATOL)
                self.assertLessEqual(report['cost_backend_absolute_error'], 1e-10)

    def test_backend_selected_hessian_lm_and_feasible_tangent(self):
        for name, report in self.reports.items():
            with self.subTest(name=name):
                self.assertLessEqual(report['qp_hessian_backend_matrix_tolerance_ratio'], 1.)
                mode_key = ('exact_lagrangian_plus_lm_backend_matrix_tolerance_ratio' if
                            report['hessian_approx'] == 'EXACT' else 'gn_plus_lm_backend_matrix_tolerance_ratio')
                self.assertLessEqual(report[mode_key], 1.)
                self.assertLessEqual(report['feasible_tangent_defect'], 1e-10)
                self.assertGreater(report['lm_difference_from_80d_identity_max'], 0.)
                self.assertAlmostEqual(report['dominant_direction_metric_norm_squared'], 1., places=10)

    def test_curvature_decomposition_and_reduced_identity(self):
        for name, report in self.reports.items():
            with self.subTest(name=name):
                for key in ['channel_exact_sum_tolerance_ratio', 'channel_gn_sum_tolerance_ratio',
                            'lagrangian_sum_tolerance_ratio', 'reduced_objective_cost_adjoint_identity_tolerance_ratio']:
                    self.assertLessEqual(report[key], 1., key)
                self.assertLessEqual(report['dominant_curvature_sum_error'], 1e-9)
                self.assertLessEqual(report['reduced_identity_same_rollout_terminal_error'], 1e-10)
                self.assertGreater(report['projected_metric_min_eigenvalue'], 0.)

    def test_derivative_only_no_candidate_promotion_or_output_mutation(self):
        if self.normal_not_reached:
            self.assertNotIn('CURRENT_policy', self.inputs)
            self.assertTrue(any(value['candidate'] is None for key, value in self.inputs.items()
                                if key.startswith('CURRENT_prefix_')))
        for current in self.inputs.values():
            if current['raw'] != 0:
                self.assertIsNone(current['candidate'])
                self.assertIsNone(current['minimum_path_margin'])
            self.assertGreaterEqual(len(current['attempts']), 1)
            self.assertLessEqual(len(current['attempts']), 2)
            self.assertLessEqual(current['backend_elapsed_s'], current['elapsed_s'])
            self.assertAlmostEqual(current['backend_elapsed_s'], sum(a['elapsed_s'] for a in current['attempts']), places=12)
        for _, backend in self.records.values():
            self.assertEqual(backend['solver_calls'], 0)
            self.assertEqual(backend['iterate_updates'], 0)
            self.assertTrue(backend['primal_dual_bitwise_unchanged'])
            for k, stage in enumerate(backend['stages']):
                mask = np.asarray(stage['inequality_mask'])
                half = len(mask) // 2
                np.testing.assert_array_equal(mask[half + (14 if k == 0 else 0):], 0.)


class HessianConfigurationTest(unittest.TestCase):
    """全有效生成配置比较；只读JSON，不在一个进程混载两臂solver符号。"""
    def test_full_generated_problem_diff_is_only_mode_and_output_paths(self):
        old = json.loads((ARGS.comparison_landing / 'terminal_landing.json').read_text())
        new = json.loads((ARGS.landing / 'terminal_landing.json').read_text())
        self.assertEqual(old['dims']['nh_0'], 39)
        self.assertEqual(new['dims']['nh_0'], 39)
        self.assertIn(old['solver_options']['hessian_approx'], ('GAUSS_NEWTON', 'EXACT'))
        self.assertIn(new['solver_options']['hessian_approx'], ('GAUSS_NEWTON', 'EXACT'))
        changed_options = {key: [old['solver_options'].get(key), value]
                           for key, value in new['solver_options'].items()
                           if old['solver_options'].get(key) != value}
        condensing = old['solver_options']['qp_solver_cond_ric_alg'] != new['solver_options']['qp_solver_cond_ric_alg']
        regularizing = old['solver_options']['regularize_method'] != new['solver_options']['regularize_method']
        precision = old['solver_options']['nlp_solver_tol_stat'] != new['solver_options']['nlp_solver_tol_stat']
        if precision:
            self.assertEqual(set(changed_options), {'nlp_solver_tol_stat'})
            self.assertEqual([old['solver_options']['nlp_solver_tol_stat'], new['solver_options']['nlp_solver_tol_stat']],
                             [1e-8, 1e-11])
            for record in (old, new):
                self.assertEqual(record['solver_options']['hessian_approx'], 'EXACT')
                self.assertEqual(record['solver_options']['qp_solver_cond_ric_alg'], 0)
                self.assertEqual(record['solver_options']['regularize_method'], 'PROJECT')
                self.assertEqual(record['solver_options']['qp_solver_tol_stat'], None)
        elif regularizing:
            self.assertEqual(set(changed_options), {'regularize_method'})
            self.assertEqual([old['solver_options']['regularize_method'], new['solver_options']['regularize_method']],
                             ['NO_REGULARIZE', 'PROJECT'])
            for record in (old, new):
                self.assertEqual(record['solver_options']['hessian_approx'], 'EXACT')
                self.assertEqual(record['solver_options']['qp_solver_cond_ric_alg'], 0)
        elif condensing:
            self.assertEqual(old['solver_options']['hessian_approx'], 'EXACT')
            self.assertEqual(new['solver_options']['hessian_approx'], 'EXACT')
            self.assertEqual([old['solver_options']['qp_solver_cond_ric_alg'],
                              new['solver_options']['qp_solver_cond_ric_alg']], [1, 0])
            self.assertEqual(set(changed_options), {'qp_solver_cond_ric_alg'})
        elif not changed_options and old['solver_options']['hessian_approx'] == 'EXACT':
            for record in (old, new):
                self.assertEqual(record['solver_options']['qp_solver_cond_ric_alg'], 0)
                self.assertEqual(record['solver_options']['regularize_method'], 'PROJECT')
                self.assertEqual(record['solver_options']['nlp_solver_tol_stat'], 1e-8)
        else:
            self.assertEqual(old['solver_options']['hessian_approx'], 'GAUSS_NEWTON')
            self.assertEqual(set(changed_options), {'hessian_approx'} if
                             new['solver_options']['hessian_approx'] == 'EXACT' else set())
        print('ALL_EFFECTIVE_OPTION_DIFFS=' + json.dumps(changed_options, sort_keys=True))
        for record in (old, new):
            record.pop('code_export_directory'); record.pop('json_file')
        for key in changed_options:
            old['solver_options'][key] = new['solver_options'][key]
        self.assertEqual(old, new, 'extra OCP/model/options difference invalidates single-factor comparison')

    def test_common_generated_mathematical_functions_are_byte_identical(self):
        checked = []
        for folder in ('terminal_landing_model', 'terminal_landing_cost', 'terminal_landing_constraints'):
            for path in sorted((ARGS.comparison_landing / folder).glob('*.c')):
                relative = path.relative_to(ARGS.comparison_landing)
                self.assertEqual(path.read_bytes(), (ARGS.landing / relative).read_bytes(), str(relative))
                checked.append(str(relative))
        self.assertGreaterEqual(len(checked), 18)
        print('COMMON_GENERATED_C_BYTE_IDENTICAL=' + json.dumps(checked))

    def test_manifest_and_default_config_identity(self):
        manifest = json.loads((ARGS.landing / 'manifest.json').read_text())
        generated = json.loads((ARGS.landing / 'terminal_landing.json').read_text())
        self.assertEqual(manifest['effective_solver_options'], generated['solver_options'])
        self.assertEqual(manifest['config_sha256'], '13a2814305960fe762735dce970ee5d38a4abc44bba0e83b984f79002be31466')
        self.assertEqual(hashlib.sha256(ARGS.config.read_bytes()).hexdigest(), manifest['config_sha256'])
        self.assertEqual(manifest['hessian_approx'], generated['solver_options']['hessian_approx'])
        if 'cond_ric_alg' in manifest:
            self.assertEqual(manifest['cond_ric_alg'], generated['solver_options']['qp_solver_cond_ric_alg'])
        if 'regularize_method' in manifest:
            self.assertEqual(manifest['regularize_method'], generated['solver_options']['regularize_method'])
        if 'stationarity_tol' in manifest:
            self.assertEqual(manifest['stationarity_tol'], generated['solver_options']['nlp_solver_tol_stat'])
        self.assertEqual(manifest['acados_commit'], landing.EXPECTED_ACADOS_COMMIT)
        for relative, digest in manifest['generated_files'].items():
            self.assertEqual(hashlib.sha256((ARGS.landing / relative).read_bytes()).hexdigest(), digest, relative)


class HessianEvaluationTest(unittest.TestCase):
    """同一已验证primal/dual，实际零次solve的完整QP Hessian/梯度资格门。"""
    @classmethod
    def setUpClass(cls):
        cls.source = json.loads((ARGS.hessian_evaluation / 'source_sample.json').read_text())
        cls.backend = json.loads((ARGS.hessian_evaluation / 'evaluation.json').read_text())
        generated = json.loads((ARGS.landing / 'terminal_landing.json').read_text())['solver_options']
        if ARGS.curvature_guard:
            assert cls.backend['curvature_guard_enabled']
            assert cls.backend['curvature_guard_bindings_verified']
            assert len(cls.backend['curvature_events']) == 1
            assert cls.backend['curvature_events'][0]['valid']
        if generated['nlp_solver_tol_stat'] == 1e-11:
            assert {'runtime_cond_ric_alg', 'runtime_nlp_tolerances', 'runtime_qp_tolerances',
                    'regularized_hessian_by_stage'} <= cls.backend.keys()
        if 'runtime_cond_ric_alg' in cls.backend:
            assert cls.backend['runtime_cond_ric_alg'] == generated['qp_solver_cond_ric_alg']
            assert cls.backend['runtime_qp_ric_alg'] == generated['qp_solver_ric_alg']
            assert cls.backend['runtime_cond_N'] == generated['qp_solver_cond_N']
            assert cls.backend['runtime_regularization'] == {'NO_REGULARIZE': 0, 'PROJECT': 2}[generated['regularize_method']]
            if generated['nlp_solver_tol_stat'] == 1e-11 or 'runtime_nlp_tolerances' in cls.backend:
                expected = [generated['nlp_solver_tol_' + name] for name in ('stat', 'eq', 'ineq', 'comp')]
                assert cls.backend['runtime_nlp_tolerances'] == expected
                assert cls.backend['runtime_qp_tolerances'] == expected

            if generated['regularize_method'] == 'PROJECT' or 'regularization_callbacks_bound' in cls.backend:
                assert cls.backend['regularization_callbacks_bound']
                assert cls.backend['regularization_preserves_non_hessian_data']
            if generated['regularize_method'] == 'PROJECT':
                assert cls.backend['runtime_reg_epsilon'] == generated['reg_epsilon']
            assert len(cls.backend['runtime_cond_blocks']) == generated['qp_solver_cond_N'] + 1
            assert all(block['square_root_alg'] == generated['qp_solver_cond_ric_alg']
                       for block in cls.backend['runtime_cond_blocks'])

        cls.proof = json.loads(ARGS.hessian_sample_result.read_text())
        cls.canonical = CanonicalStationarity(selected_ocp())
        cls.mode = cls.canonical.ocp.solver_options.hessian_approx
        captured = cls.source['initialization']
        cls.rows, cls.actual_blocks, cls.expected_blocks, cls.gn_blocks, cls.lm_blocks = [], [], [], [], []
        cls.jacobians = []
        cls.stat_blocks, cls.backend_stat_blocks = [], []
        for k, stage in enumerate(cls.backend['stages']):
            z = np.asarray(captured['z'][k]); p = np.asarray(captured['submitted_runtime_parameters'][k])
            lam = np.asarray(captured['lam'][k]); nb = 14 if k == 0 else 0
            nh = 39 if k < 20 else 42
            if len(lam) != 2*(nb+nh): raise ValueError('unexpected actual multiplier layout')
            lower, upper = lam[:nb+nh], lam[nb+nh:]
            mu = upper[nb:] - lower[nb:]
            if k < 20:
                u = np.asarray(captured['u'][k]); pi = np.asarray(captured['pi'][k])
                _, grad, hc, gn, _, jh, _, jf, hd, hi = [np.asarray(v) for v in
                    cls.canonical.stage(z, u, p, pi, mu)]
                dyn = jf.T @ pi
                if k: dyn[4:] -= np.asarray(captured['pi'][k-1])
                cls.jacobians.append(jf)
            else:
                _, grad, hc, gn, _, jh, hi = [np.asarray(v) for v in cls.canonical.terminal(z, p, mu)]
                dyn = -np.asarray(captured['pi'][19]); hd = np.zeros((14, 14))
            grad = grad.reshape(-1); ineq = jh.T @ mu; bound = np.zeros(len(grad))
            if k == 0: bound[4:] = upper[:14] - lower[:14]
            stat = grad + dyn + ineq + bound
            lm = np.eye(len(grad)) * 1e-6 * (.05 if k < 20 else 1.)
            expected = (hc + hd + hi if cls.mode == 'EXACT' else gn) + lm
            actual = np.asarray(stage['hessian_with_lm_column_major']).reshape(expected.shape, order='F')
            backend_stat = np.asarray(stage['stationarity'])
            scale = np.maximum(1., np.abs(grad) + np.abs(dyn) + np.abs(ineq) + np.abs(bound))
            cls.rows.append({'stage': k,
                'matrix_tolerance_ratio': matrix_tolerance_ratio(expected, actual),
                'matrix_max_abs_error': maximum_absolute(expected-actual),
                'stationarity_tolerance_ratio': maximum_absolute((stat-backend_stat)/(STATIONARITY_ATOL+64*np.finfo(float).eps*scale)),
                'stationarity_max_abs_error': maximum_absolute(stat-backend_stat),
                'actual_min_eigenvalue': float(np.linalg.eigvalsh(actual)[0]),
                'dynamics_second_order_norm': maximum_absolute(hd),
                'constraint_second_order_norm': maximum_absolute(hi),
                'cost_non_gn_norm': maximum_absolute(hc-gn)})
            cls.actual_blocks.append(actual); cls.expected_blocks.append(expected)
            cls.gn_blocks.append(gn); cls.lm_blocks.append(lm)
            cls.stat_blocks.append(stat); cls.backend_stat_blocks.append(backend_stat)
        cls.tangent, cls.tangent_error = feasible_tangent(cls.jacobians)
        cls.actual = block_diagonal(cls.actual_blocks)
        cls.projected = cls.tangent.T @ cls.actual @ cls.tangent
        output = ARGS.hessian_evaluation / ('hessian_contract_' + str(time.time_ns()) + '.json')
        arrays = output.with_suffix('.npz')
        with arrays.open('xb') as stream:
            np.savez_compressed(stream, actual=cls.actual, expected=block_diagonal(cls.expected_blocks),
                gn=block_diagonal(cls.gn_blocks), lm=block_diagonal(cls.lm_blocks), tangent=cls.tangent,
                projected_actual=cls.projected, stationarity=np.concatenate(cls.stat_blocks),
                backend_stationarity=np.concatenate(cls.backend_stat_blocks))
        with output.open('x') as stream:
            json.dump({'schema': 'terminal-hessian-zero-solve-qualification-v1', 'hessian_approx': cls.mode,
                'solver_calls': cls.backend['solver_calls'], 'rows': cls.rows,
                'projected_actual_min_eigenvalue': float(np.linalg.eigvalsh(cls.projected)[0]),
                'matrix_archive': str(arrays), 'matrix_archive_sha256': hashlib.sha256(arrays.read_bytes()).hexdigest(),
                'loaded_library': cls.backend['loaded_landing_library']}, stream, indent=2, allow_nan=False)
        print('HESSIAN_PREFLIGHT_REPORT=' + str(output))
        print('HESSIAN_PREFLIGHT_MAX_ERRORS=' + json.dumps({
            'matrix': max(row['matrix_max_abs_error'] for row in cls.rows),
            'stationarity': max(row['stationarity_max_abs_error'] for row in cls.rows),
            'actual_full_min_eigenvalue': float(np.linalg.eigvalsh(cls.actual)[0]),
            'actual_projected_min_eigenvalue': float(np.linalg.eigvalsh(cls.projected)[0])}))

    def test_sample_is_real_validated_prefix_and_no_solve_or_mutation(self):
        SameInputQualificationTest.assert_complete_candidate(self, self.proof)
        self.assertEqual(self.proof['attempts'][-1]['final_iterate'], self.source['initialization'])
        self.assertEqual(self.proof['candidate'], self.source['prefix'][0]['validated_candidate'])
        self.assertEqual(self.backend['solver_calls'], 0)
        self.assertEqual(self.backend['iterate_updates'], 0)
        self.assertTrue(self.backend['primal_dual_bitwise_unchanged'])
        self.assertEqual(Path(self.backend['loaded_landing_library']).resolve(),
                         (ARGS.landing / 'libacados_ocp_solver_terminal_landing.so').resolve())

    def test_actual_module_flags_and_all_constraint_layouts(self):
        exact = self.mode == 'EXACT'
        for k, stage in enumerate(self.backend['stages']):
            self.assertEqual(stage['cost_gauss_newton_hess'], not exact)
            self.assertEqual(stage['constraint_compute_hess'], int(exact))
            self.assertEqual(stage['constraint_hessian_bound'], exact)
            if k < 20: self.assertEqual(stage['dynamics_compute_hess'], int(exact))
            self.assertEqual(stage['nh'], 39 if k < 20 else 42)
            self.assertEqual(stage['nbx'], 14 if k == 0 else 0)
            self.assertEqual(stage['lambda_order'], 'lb_z,lh,ub_z,uh')
            self.assertEqual(stage['lm_scaling'], .05 if k < 20 else 1.)

    def test_full_selected_hessian_including_lagrangian_and_actual_lm(self):
        for row in self.rows:
            self.assertLessEqual(row['matrix_tolerance_ratio'], 1., row)
        self.assertEqual(self.actual.shape, (374, 374))
        self.assertTrue(np.isfinite(self.actual).all())
        # EXACT may be indefinite; no positive-definiteness qualification is inferred.

    def test_post_regularization_qp_matches_independent_projection(self):
        if 'regularized_hessian_by_stage' not in self.backend:
            return  # Historical immutable artifacts did not capture this additional field.
        generated = json.loads((ARGS.landing / 'terminal_landing.json').read_text())['solver_options']
        applies_project = generated['regularize_method'] == 'PROJECT'
        if ARGS.curvature_guard:
            applies_project = self.backend['curvature_events'][0]['projected']
        projected = []
        for before, actual in zip(self.actual_blocks, self.backend['regularized_hessian_by_stage']):
            actual = np.asarray(actual).reshape(before.shape, order='F')
            if applies_project:
                eigen, vectors = np.linalg.eigh(before)
                expected = (vectors * np.maximum(eigen, generated['reg_epsilon'])) @ vectors.T
            else:
                expected = before
            self.assertLessEqual(matrix_tolerance_ratio(actual, expected), 1.)
            projected.append(actual)
        if applies_project:
            self.assertGreater(np.linalg.eigvalsh(self.tangent.T @ block_diagonal(projected) @ self.tangent)[0], 0.)

    def test_full_stationarity_and_control_memory_tangent(self):
        for row in self.rows:
            self.assertLessEqual(row['stationarity_tolerance_ratio'], 1., row)
        self.assertLessEqual(self.tangent_error, 1e-10)
        self.assertEqual(self.tangent.shape, (374, 80))
        projected_lm = self.tangent.T @ block_diagonal(self.lm_blocks) @ self.tangent
        self.assertGreater(maximum_absolute(projected_lm - 1e-6*np.eye(80)), 0.)


class HessianSameInputTest(unittest.TestCase):
    """同NH0基线的固定输入/初始化比较；正常策略历史单独检查。"""
    @classmethod
    def setUpClass(cls):
        cls.directory = ARGS.same_input_replay
        cls.original = json.loads(ARGS.snapshot.read_text())
        cls.comparison = ARGS.comparison_replay

    def test_frozen_binary_and_request_metadata_are_unchanged(self):
        binary = ARGS.snapshot.with_suffix('')
        self.assertEqual(binary.read_bytes(), (self.directory / 'original_snapshot_roundtrip.bin').read_bytes())
        self.assertEqual(self.original, json.loads((self.directory / 'original_snapshot.json').read_text()))

    def test_identical_cold_initialization_and_reset_determinism(self):
        fresh = json.loads((self.directory / 'C_fresh_cold.json').read_text())['attempts'][0]
        reset = json.loads((self.directory / 'B_reset_cold.json').read_text())['attempts'][0]
        other = json.loads((self.comparison / 'C_fresh_cold.json').read_text())['attempts'][0]
        for record in (reset, other):
            for key in ('z', 'u', 'pi', 'lam', 'submitted_runtime_parameters'):
                for a, b in zip(fresh['initial'][key], record['initial'][key]):
                    np.testing.assert_array_equal(np.asarray(a, dtype=np.float64).view(np.uint64),
                                                  np.asarray(b, dtype=np.float64).view(np.uint64))
        for key in ('raw', 'sqp_iterations', 'residuals', 'statistics', 'evaluated_cost', 'final_iterate'):
            self.assertEqual(fresh[key], reset[key], key)
        self.assertEqual(len(fresh['initial']['lam'][0]), 106)
        if len(self.original['initialization']['lam'][0]) == 106:
            for key in ('z', 'u', 'pi', 'lam', 'submitted_runtime_parameters'):
                for a, b in zip(fresh['initial'][key], self.original['initialization'][key]):
                    np.testing.assert_array_equal(np.asarray(a, dtype=np.float64).view(np.uint64),
                                                  np.asarray(b, dtype=np.float64).view(np.uint64))

    def test_normal_history_uses_only_validated_prefix_and_original_previous_control(self):
        for i, prefix in enumerate(self.original['prefix']):
            label = f'CURRENT_prefix_{i}'
            result = json.loads((self.directory / (label + '.json')).read_text())
            if result['candidate'] is None:
                self.assertTrue((self.directory / 'normal_policy_not_reached.json').is_file())
                self.assertFalse((self.directory / 'CURRENT_policy.json').exists())
                break
            SameInputQualificationTest.assert_complete_candidate(self, result)
            checked = json.loads((self.directory / (label + '_candidate_validation.json')).read_text())
            SameInputQualificationTest.assert_complete_candidate(self, checked)
            difference = json.loads((self.directory / (label + '_difference.json')).read_text())
            for key in ('z', 'u'):
                np.testing.assert_array_equal(difference[key + '_new_minus_old'],
                    np.asarray(result['candidate'][key]) - np.asarray(prefix['validated_candidate'][key]))
            next_label = f'CURRENT_prefix_{i+1}' if i+1 < len(self.original['prefix']) else 'CURRENT_policy'
            next_req = self.original['prefix'][i+1]['request'] if i+1 < len(self.original['prefix']) else self.original['request']
            next_result = json.loads((self.directory / (next_label + '.json')).read_text())
            delta = maximum_absolute(np.asarray(result['candidate']['u'][0]) - next_req['previous_control'])
            expected_mode = 'RESET_COLD' if delta > 1e-8 else 'EXISTING_WARM'
            self.assertEqual(next_result['attempts'][0]['initialization_mode'], expected_mode)
            print(label, 'original_previous_control_delta=', delta, 'natural_mode=', expected_mode)


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--curvature-guard', action='store_true', help='Require real per-capsule guard evidence')
    parser.add_argument('--config', required=True, type=Path)
    parser.add_argument('--snapshot', required=True, type=Path)
    parser.add_argument('--landing', required=True, type=Path)
    parser.add_argument('--diagnostic-iterate', type=Path)
    parser.add_argument('--emit-cpp-samples', type=Path)
    parser.add_argument('--stationarity-replay', type=Path, help='Read-only current-policy C++ replay evidence')
    parser.add_argument('--stationarity-output', type=Path, help='New report path; existing evidence is never overwritten')
    parser.add_argument('--initial-constraint-coverage', action='store_true', help='Strict initial path39 binding gate')
    parser.add_argument('--same-input-replay', type=Path, help='Repaired original-input evidence, NOT closed loop')
    parser.add_argument('--legacy-landing', type=Path, help='Read-only original generated landing artifact')
    parser.add_argument('--legacy-replay', type=Path, help='Separately captured legacy same-input evidence')
    parser.add_argument('--comparison-landing', type=Path, help='Read-only bound GN comparison arm')
    parser.add_argument('--comparison-replay', type=Path, help='Read-only bound-GN fixed-input evidence')
    parser.add_argument('--hessian-evaluation', type=Path, help='Same validated sample, independent zero-solve capsule')
    parser.add_argument('--hessian-sample-result', type=Path, help='Saved real successful prefix result proving sample identity')
    ARGS = parser.parse_args()
    suite_type = (HessianEvaluationTest if ARGS.hessian_evaluation else
                  HessianSameInputTest if ARGS.same_input_replay and ARGS.comparison_replay else
                  HessianConfigurationTest if ARGS.comparison_landing else
                  InitialConstraintCoverageGate if ARGS.initial_constraint_coverage else
                  SameInputQualificationTest if ARGS.same_input_replay else
                  StationarityContractTest if ARGS.stationarity_replay else LandingContractTest)
    result = unittest.TextTestRunner(verbosity=2).run(unittest.defaultTestLoader.loadTestsFromTestCase(suite_type))
    raise SystemExit(0 if result.wasSuccessful() else 1)

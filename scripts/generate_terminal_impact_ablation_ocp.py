#!/usr/bin/env python3
"""Explicit offline objective/capture ablations; the canonical generator stays unchanged."""
import argparse
import json
import os
from pathlib import Path

import casadi as ca
from acados_template import AcadosOcpSolver
import generate_terminal_landing_ocp as full

VARIANTS = ('FULL', 'TRACKING_ONLY', 'IMPACT_CAPTURE_ONLY')


def build_ocp(config, output, variant, *, common_terminal_constraints=False):
    if variant not in VARIANTS:
        raise ValueError('unknown explicit ablation')
    ocp = full.build_ocp(config, output, 'EXACT', 0, 'PROJECT', 1e-8)
    model = ocp.model
    if variant == 'TRACKING_ONLY':
        model.cost_y_expr_e = ca.vertcat(model.cost_y_expr_e[:12], ca.SX.zeros(3))
        if not common_terminal_constraints:
            model.con_h_expr_e = ca.vertcat(model.con_h_expr_e[:24], ca.SX.ones(18))
    elif variant == 'IMPACT_CAPTURE_ONLY':
        model.cost_y_expr = ca.vertcat(ca.SX.zeros(12), model.cost_y_expr[12:])
        model.cost_y_expr_e = ca.vertcat(ca.SX.zeros(12), model.cost_y_expr_e[12:])
    return ocp


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--acados-source', type=Path, required=True)
    parser.add_argument('--variant', choices=VARIANTS, required=True)
    parser.add_argument('--common-terminal-constraints', action='store_true',
                        help='Cost-only comparison; retain canonical constraints for every objective')
    parser.add_argument('--output', type=Path, required=True); args = parser.parse_args()
    output = args.output.resolve(); output.mkdir(parents=True, exist_ok=False)
    config = json.loads(args.config.read_text()); acados = args.acados_source.resolve()
    if config['evidence'] != 'SYNTHETIC_DEVELOPMENT' or config['prediction_contract'] != 'EXACT_SYNTHETIC_NODES':
        raise ValueError('only explicit known-synthetic offline config')
    if ca.__version__ != full.EXPECTED_CASADI or full.git_head(acados) != full.EXPECTED_ACADOS_COMMIT:
        raise RuntimeError('pinned toolchain mismatch')
    if config['offline_backend']['acados_commit'] != full.EXPECTED_ACADOS_COMMIT:
        raise RuntimeError('config acados commit mismatch')
    os.environ['ACADOS_SOURCE_DIR'] = str(acados)
    ocp = build_ocp(config, output, args.variant,
                    common_terminal_constraints=args.common_terminal_constraints)
    json_file = output/'terminal_landing.json'
    AcadosOcpSolver.generate(ocp, json_file=str(json_file)); AcadosOcpSolver.build(str(output), verbose=True)
    manifest = {'purpose': ('ROS_FREE_SYNTHETIC_COST_ONLY_COMMON_CONSTRAINTS' if args.common_terminal_constraints
                            else 'ROS_FREE_SYNTHETIC_INNER_ABLATION_FULL_OUTER_GATES_UNCHANGED'),
                'common_terminal_constraints': args.common_terminal_constraints,
                'variant': args.variant, 'acados_commit': full.git_head(acados), 'casadi': ca.__version__,
                'config_sha256': full.sha256(args.config), 'generator_sha256': full.sha256(Path(__file__)),
                'canonical_generator_sha256': full.sha256(Path(full.__file__)),
                'math_generator_sha256': full.sha256(Path(full.frozen.__file__)),
                'solver_options': json.loads(json_file.read_text())['solver_options'],
                'files': {str(p.relative_to(output)): full.sha256(p) for p in sorted(output.rglob('*'))
                          if p.is_file() and p.suffix in ('.c', '.h', '.json', '.so')},
                'dependency_libraries': {p.name: full.sha256(p) for p in sorted((acados/'lib').glob('*.so'))},
                'real_H_s': 0, 'runtime': False, 'formal': False}
    (output/'manifest.json').write_text(json.dumps(manifest, indent=2)+'\n')
    print(json.dumps({k: v for k, v in manifest.items() if k not in ('files', 'solver_options')}))


if __name__ == '__main__':
    main()

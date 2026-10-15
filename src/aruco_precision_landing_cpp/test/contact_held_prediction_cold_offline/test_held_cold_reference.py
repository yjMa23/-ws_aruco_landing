"""Reuse independent variant/coverage math and replay the unchanged cold seed formula."""
import argparse
import importlib.util
import json
import math
from pathlib import Path
import numpy as np


def main():
    parser = argparse.ArgumentParser(); parser.add_argument('--frozen', type=Path, required=True)
    parser.add_argument('--build', type=Path, required=True); parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args(); assert not args.output.exists()
    path = Path(__file__).resolve().parents[1]/'contact_variant_reservation_offline/test_variant_reservation_reference.py'
    spec = importlib.util.spec_from_file_location('held_cold_independent_variant', path)
    variant = importlib.util.module_from_spec(spec); spec.loader.exec_module(variant)
    output = args.output; args.output = output.with_name(output.stem+'_outer.json'); variant.replay(args)
    maximum = 0.; seeds = []
    for path in sorted((args.build/'cases').glob('*_seed.json')):
        stem = path.name.removesuffix('_seed.json'); seed = json.loads(path.read_text())
        q = json.loads(path.with_name(stem+'_request.json').read_text())['request']; assert q['variant'] in (1, 2)
        fields = stem.split('_'); source = json.loads((args.frozen/f'common_scene_{fields[3]}_tick_{fields[5]}.json').read_text())
        n = q['active_steps']; tau = n*.05; h = .01; allowance = math.ceil(tau/h)*1e-10
        ball = np.asarray(seed['uav']); u = np.asarray(seed['uav_motion']); d = np.asarray(seed['deck_motion']); physics = np.asarray(q['physical33'])
        theta = min(math.pi, ball[2]+seed['rate_error']*tau+allowance)
        acceleration = (seed['thrust_error']+(30+seed['thrust_error'])*min(2, theta))/physics[0]
        ep = ball[0]+ball[1]*tau+.5*acceleration*tau*tau+allowance*(1+tau)
        expected_path = np.zeros((n, 39)); expected_terminal = np.zeros(42)
        held = np.asarray(q.get('input_deck_nodes', q['deck_nodes'])[0]); w, x, y, z = held[6:10]
        normal = np.array([2*(x*z+w*y), 2*(y*z-w*x), 1-2*(x*x+y*y)])
        normal_motion = max(abs(normal@(np.asarray(row[2:5])-held[:3])) for row in source['points']
                            if q['request_time_s'] <= row[0] <= q['fixed_terminal_time_s'])
        rotating = any(np.linalg.norm(row[12:15]) > row[18] for row in source['points']
                       if q['request_time_s'] <= row[0] <= q['fixed_terminal_time_s'])
        for foot in range(4):
            arm = np.linalg.norm(physics[17+3*foot:20+3*foot]-physics[8:11]); rho = displacement = 0.
            for row in map(np.asarray, source['points']):
                if row[0] < q['request_time_s'] or row[0] > q['fixed_terminal_time_s']: continue
                radius = np.linalg.norm(np.asarray(q['x0'][:3])-row[2:5])+arm+u[0]*tau
                rho = max(rho, radius)
                displacement = max(displacement, ep+row[15]+2*math.sin(theta/2)*arm+2*math.sin(row[17]/2)*radius)
            speed = u[0]+d[0]+u[2]*arm
            curvature = (d[3]+d[2]**2)*(rho+speed*h/2)+2*d[2]*speed+u[1]+d[1]+(u[3]+u[2]**2)*arm
            if q['variant'] == 2 and normal_motion > displacement and not rotating: continue
            expected_path[:, 5*foot] = (displacement+curvature*h*h/8)/.2+1e-7
            if q['variant'] == 1 or normal_motion <= displacement:
                expected_terminal[5*foot] = displacement/.2+1e-7; expected_terminal[20+foot] = displacement/.01+1e-7
        maximum = max(maximum, variant.close(expected_path, seed['path'], 1e-12), variant.close(expected_terminal, seed['terminal'], 1e-12))
        result = json.loads(path.with_name(stem+'_result.json').read_text()); lower = result['attempts'][0].get('constraint_lower_bounds')
        if lower is None:
            assert not expected_path.any() and not expected_terminal.any()
        else:
            maximum = max(maximum, variant.close(lower['path'], expected_path, 1e-12), variant.close(lower['terminal'], expected_terminal, 1e-12))
        seeds.append(stem)
    assert len(seeds) in (5, 10)
    result = json.loads(args.output.read_text()); result.update(passed=True, seed_count=len(seeds), max_seed_error=maximum, noncertifying_seed=True)
    output.open('x').write(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k: result[k] for k in ('requests_identical', 'actual_bound', 'coverage_cells', 'max_independent_error', 'seed_count', 'max_seed_error')}, indent=2))


if __name__ == '__main__': main()

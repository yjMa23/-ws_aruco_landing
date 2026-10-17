"""Independent Decimal slew dual and exact small-polytope vertex checks; no solver input."""
from pathlib import Path
from decimal import Decimal, localcontext
from fractions import Fraction as F
from itertools import combinations
import argparse, importlib.util, json, hashlib
spec = importlib.util.spec_from_file_location('coupled_vertical', Path(__file__).with_name('test_vertical_reference.py'))
v = importlib.util.module_from_spec(spec); spec.loader.exec_module(v)
D = v.D

def support(phi, lower, upper, slew):
    remaining = list(phi); pairs = []
    for i in range(len(phi)-1, -1, -1):
        for j in range(i+1, len(phi)):
            if remaining[i] >= 0 or remaining[j] <= 0 or upper[j]-lower[i] <= (j-i)*slew:
                continue
            amount = min(-remaining[i], remaining[j])
            remaining[i] += amount; remaining[j] -= amount; pairs.append((i, j, amount))
    # Check the nonnegative combination identity, not just the reported objective.
    reconstructed = list(remaining)
    for i, j, amount in pairs:
        assert amount >= 0 and i < j
        reconstructed[i] -= amount; reconstructed[j] += amount
    assert all(abs(a-b) < F(1, 10**55) for a, b in zip(phi, reconstructed))
    bound = sum(a*(hi if a >= 0 else lo) for a, lo, hi in zip(remaining, lower, upper))
    bound += sum(amount*(j-i)*slew for i, j, amount in pairs)
    return bound, pairs

def reference(req, uav_ball=(.0001,)*4, deck_ball=(.0001,)*4,
              previous_thrust_error=0., previous_rate_error=0., *, certificate=False):
    required, velocity, old, _ = v.reference(req, uav_ball, deck_ball,
        previous_thrust_error, previous_rate_error)
    x = list(map(D, req['x0'])); p = list(map(D, req['physical33']))
    previous = list(map(D, req['previous_control'])); n = req['active_steps']
    dt = Decimal('.05'); h = n*dt; epsilon = Decimal('3e-7'); slew = 3+Decimal('4e-8')
    qw, qx, qy, qz = x[6:10]; qnorm = sum(a*a for a in x[6:10])
    initial_cos = (qw*qw+qz*qz-qx*qx-qy*qy)/qnorm
    initial_sin = 2*((qw*qw+qz*qz)*(qx*qx+qy*qy)).sqrt()/qnorm
    turn = D(uav_ball[2]); cosine = []; lower = []; upper = []
    for k in range(n):
        rates = [min(Decimal('1.5')+Decimal('1.5e-8'), abs(a)+D(previous_rate_error)+(k+1)*(Decimal('.15')+Decimal('1.15e-8'))) for a in previous[1:]]
        turn += dt*v.norm(rates); sn, cs = v.sincos(turn+(k+1)*Decimal('16e-8'))
        cosine.append(initial_cos*cs-initial_sin*sn)
        lower.append(max(Decimal(0), previous[0]+epsilon-D(previous_thrust_error)-(k+1)*slew))
        upper.append(min(30+2*epsilon, previous[0]+epsilon+D(previous_thrust_error)+(k+1)*slew))
    candidates = []
    for grid in range(4*n+1):
        lam = grid*dt/4; phi = []; offset = Decimal(0)
        for k in range(n):
            weights = [dt*Decimal(w)/6*(h-(k+fraction)*dt-lam)
                       for w, fraction in zip((1, 2, 2, 1), (Decimal(0), Decimal('.5'), Decimal('.5'), Decimal(1)))]
            phi.append(-sum(w*(cosine[k] if w >= 0 else 1)/p[0] for w in weights))
            offset += sum(w*(p[1]+(epsilon/p[0] if w >= 0 else 0)) for w in weights)
        value, pairs = support(phi, lower, upper, slew)
        bound = x[2]+D(uav_ball[0])+lam*velocity+(h-lam)*(x[5]+D(uav_ball[1]))+offset+value
        candidates.append((bound, lam, pairs))
    best, lam, pairs = min(candidates, key=lambda x: x[0]); reachable = min(old, best)
    result = (required, velocity, reachable, required-reachable)
    if certificate:
        return result, dict(lambda_s=str(lam),coupled_upper=str(best),pairs=[[i,j,str(a)] for i,j,a in pairs])
    return result

def self_check():
    checked = 0
    # Enumerate every vertex of two thrusts with box bounds and both slew directions.
    for previous in (F(1), F(15), F(29)):
        lo = [max(F(0),previous-3*(k+1)) for k in range(2)]
        hi = [min(F(30),previous+3*(k+1)) for k in range(2)]
        constraints = [(F(1),F(0),hi[0]),(-F(1),F(0),-lo[0]),(F(0),F(1),hi[1]),(F(0),-F(1),-lo[1]),(-F(1),F(1),F(3)),(F(1),-F(1),F(3))]
        vertices = []
        for a, b in combinations(constraints, 2):
            det = a[0]*b[1]-a[1]*b[0]
            if not det: continue
            z = ((a[2]*b[1]-a[1]*b[2])/det,(a[0]*b[2]-a[2]*b[0])/det)
            if all(c[0]*z[0]+c[1]*z[1] <= c[2] for c in constraints): vertices.append(z)
        for a in range(-4,5):
            for b in range(-4,5):
                phi = [F(a,7),F(b,11)]; actual, _ = support(phi,lo,hi,F(3))
                assert actual >= max(sum(c*x for c,x in zip(phi,z)) for z in vertices); checked += 1
    return checked

def main():
    p = argparse.ArgumentParser(); p.add_argument('--frozen',type=Path,required=True)
    p.add_argument('--bounds',type=Path,required=True); p.add_argument('--output',type=Path,required=True)
    a = p.parse_args(); assert not a.output.exists(); rows = []; checked = self_check()
    with localcontext() as context:
        context.prec = 70
        for line in a.bounds.open():
            observed = json.loads(line); assert observed['valid']
            if not observed['applicable']: continue
            request = a.frozen/(observed['stem']+'_request.json'); q = json.loads(request.read_text())['request']
            result, cert = reference(q, observed['initial_ball'], observed['terminal_ball'],
                observed['previous_thrust_error'], observed['previous_rate_error'],certificate=True)
            required, velocity, reachable, separation = result
            assert D(observed['required']) <= required and D(observed['terminal_velocity']) >= velocity
            if observed['reachable'] is not None:
                assert D(observed['reachable']) >= reachable,(observed['stem'],'reachable')
                assert D(observed['separation']) <= separation,(observed['stem'],'separation')
            rows.append(dict(stem=observed['stem'],request_sha256=hashlib.sha256(request.read_bytes()).hexdigest(),excluded=not observed['not_excluded'],reference_separation=str(separation),actual_separation=observed['separation'],certificate=cert))
    excluded = [r['stem'] for r in rows if r['excluded']]
    assert set(excluded) == {'method_7_scene_3_tick_276_attempt_1','method_7_scene_3_tick_277_attempt_0','method_7_scene_3_tick_277_attempt_1','method_7_scene_3_tick_278_attempt_0'}
    assert sum(1 for _ in a.bounds.open()) == 121
    out = dict(pass_=True,rows=rows,actual_rows=121,applicable_rows=len(rows),decimal_digits=70,exact_two_thrust_vertex_cases=checked,excluded=excluded,solver_called=False,actual_touchdown=False)
    a.output.write_text(json.dumps(out,indent=2)+'\n'); print({k:v for k,v in out.items() if k!='rows'})
if __name__ == '__main__': main()

"""Independent NumPy contact/tube reference; explicit synthetic input only, no solver."""
import argparse
import hashlib
import json
import math
from pathlib import Path
import subprocess
import time
import numpy as np

PI = math.pi
MAX_ERROR = 0.0


def rotate(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def multiply(a, b):
    return np.r_[a[0]*b[0]-np.dot(a[1:], b[1:]),
                 a[0]*b[1:]+b[0]*a[1:]+np.cross(a[1:], b[1:])]


def axis_quaternion(v):
    angle = np.linalg.norm(v)
    return np.r_[math.cos(angle/2), v*(math.sin(angle/2)/angle if angle else 0.5)]


def nominal(row):
    x, u, a, d, p = row[:10], row[10:14], row[14:18], row[18:37], row[37:70]
    rb, rd = rotate(x[6:10]), rotate(d[6:10])
    inertia = np.array([[p[2], p[5], p[6]], [p[5], p[3], p[7]], [p[6], p[7], p[4]]])
    inverse = np.linalg.inv(inertia)
    arms = np.vstack([p[17:29].reshape(4, 3), p[11:14]])-p[8:11]
    rhos = np.array([rd.T@(x[:3]+rb@arm-d[:3]) for arm in arms])
    bs = np.array([rd.T@(x[3:6]+rb@np.cross(u[1:], arm)-d[3:6]) for arm in arms])
    velocities = np.array([b-np.cross(d[10:13], np.r_[rho[:2], 0]) for b, rho in zip(bs, rhos)])
    re = rd.T@rb@np.diag([1, -1, -1])
    vee = np.array([re[2, 1]-re[1, 2], re[0, 2]-re[2, 0], re[1, 0]-re[0, 1]])/2
    angle = math.atan2(np.linalg.norm(vee), (np.trace(re)-1)/2)
    angular = np.linalg.norm(rd.T@rb@u[1:]-d[10:13])
    ep = rhos[4]-p[14:17]
    h = np.cross(arms[4], rb.T@rd[:, 2])
    mass = 1/(1/p[0]+h@inverse@h)
    vn = velocities[4, 2]
    approach = (math.hypot(vn, p[32])-vn)/2
    separating = (math.hypot(vn, p[32])+vn)/2
    geom = np.array([[rho[2]/.2, (p[29]-rho[0])/p[29], (p[29]+rho[0])/p[29],
                      (p[30]-rho[1])/p[30], (p[30]+rho[1])/p[30]] for rho in rhos[:4]]).ravel()
    lower, upper, scale, slew = np.array([0, -1.5, -1.5, -1.5]), np.array([30, 1.5, 1.5, 1.5]), np.array([30, 1.5, 1.5, 1.5]), np.array([3, .15, .15, .15])
    path = np.r_[geom, np.column_stack([(u-lower)/scale, (upper-u)/scale]).ravel(),
                 np.column_stack([1-(u-a)/slew, 1+(u-a)/slew]).ravel(),
                 1-(angle/(2*PI/3))**2, np.dot(x[6:], x[6:])-.25, 2.25-np.dot(x[6:], x[6:])]
    terminal = np.r_[geom, (.01-rhos[:4, 2])/.01,
                     np.column_stack([(velocities[:4, 2]+.05)/.05, (.02-velocities[:4, 2])/.05]).ravel(),
                     1-np.sum(velocities[:4, :2]**2, axis=1)/.15**2,
                     1-np.dot(ep[:2], ep[:2])/.15**2, 1-(angle/.1)**2, 1-(angular/.2)**2,
                     1-(1+p[31])*mass*approach/.1, 1-.5*mass*approach**2/.005,
                     1-(separating+p[31]*approach)/.02]
    return path, terminal, (rhos, bs, velocities, arms, angle, angular, ep, h, mass, inverse)


def expanded(row):
    errors = row[70:78].reshape(2, 4).copy()
    envelope = row[82:90].reshape(2, 4)
    errors += envelope*row[81]
    errors[:, 2] = np.minimum(PI, errors[:, 2])
    return errors


def reference(row):
    path, term, data = nominal(row)
    nominal_p, nominal_t = path.copy(), term.copy()
    rho, bs, vs, arms, angle, angular, ep, h, mass, inverse = data
    bu, bd = expanded(row)
    ch = lambda t: 2*math.sin(min(PI, t)/2)
    dp = bu[0]+bd[0]+ch(bu[2])*np.linalg.norm(arms, axis=1)+ch(bd[2])*np.linalg.norm(rho, axis=1)
    dv = bu[1]+bd[1]+ch(bu[2])*np.linalg.norm(np.cross(row[11:14], arms), axis=1)+bu[3]*np.linalg.norm(arms, axis=1)+ch(bd[2])*np.linalg.norm(bs, axis=1)
    dv += np.linalg.norm(row[28:31])*dp+bd[3]*(np.linalg.norm(rho[:, :2], axis=1)+dp)
    p = row[37:70]
    geom_delta = np.array([[r/.2, r/p[29], r/p[29], r/p[30], r/p[30]] for r in dp[:4]]).ravel()
    path[:20] -= geom_delta; term[:20] -= geom_delta
    term[20:24] -= dp[:4]/.01
    term[24:32] -= np.repeat(dv[:4]/.05, 2)
    term[32:36] = 1-((np.linalg.norm(vs[:4, :2], axis=1)+dv[:4])/.15)**2
    att = min(PI, angle+bu[2]+bd[2])
    ang = angular+ch(bu[2]+bd[2])*np.linalg.norm(row[11:14])+bu[3]+bd[3]
    path[36] = 1-(att/(2*PI/3))**2
    term[36:39] = [1-((np.linalg.norm(ep[:2])+dp[4])/.15)**2, 1-(att/.1)**2, 1-(ang/.2)**2]
    dh = np.linalg.norm(arms[4])*ch(bu[2]+bd[2])
    mass_upper = max(mass, 1/max(1/p[0], 1/p[0]+h@inverse@h-np.linalg.eigvalsh(inverse)[-1]*(2*np.linalg.norm(h)*dh+dh*dh)))
    l, r = vs[4, 2]-dv[4], vs[4, 2]+dv[4]
    s, sep = (math.hypot(l, p[32])-l)/2, (math.hypot(r, p[32])+r)/2
    term[39:] = [1-(1+p[31])*mass_upper*s/.1, 1-.5*mass_upper*s*s/.005, 1-(sep+p[31]*s)/.02]
    current = np.r_[row[78], np.repeat(bu[3], 3)]
    previous = np.r_[row[79], np.repeat(row[80], 3)]
    path[20:28] -= np.repeat(current/np.array([30, 1.5, 1.5, 1.5]), 2)
    path[28:36] -= np.repeat((current+previous)/np.array([3, .15, .15, .15]), 2)
    path, term = np.minimum(path, nominal_p), np.minimum(term, nominal_t)
    margins = np.r_[path, term]; budget = 1e-9+2e-12*np.abs(margins)
    feasible = bool(np.all(margins > budget))
    resolved = feasible or bool(np.any(margins < -budget))
    return np.r_[int(feasible), path, term, dp, dv, att, ang, mass_upper, l, r, int(resolved)]


def probe(executable, rows, allow_invalid=False):
    start = time.monotonic()
    s = '\n'.join(' '.join(format(float(v), '.17g') for v in row) for row in rows)+'\n'
    p = subprocess.run([str(executable)], input=s, text=True, stdout=subprocess.PIPE, stderr=subprocess.PIPE, check=True)
    lines = p.stdout.splitlines()
    assert len(lines) == len(rows), (len(lines), len(rows), p.stderr)
    out = []
    for line in lines:
        if line.startswith('INVALID'):
            assert allow_invalid, line
            out.append(line); continue
        v = np.fromstring(line, sep=' '); assert v.shape == (98,) and np.isfinite(v).all(); out.append(v)
    return (out if allow_invalid else np.array(out)), time.monotonic()-start


def compare(got, expected, tag):
    global MAX_ERROR
    err = np.abs(got-expected)
    MAX_ERROR = max(MAX_ERROR, float(err.max()))
    assert np.all(err <= 1e-9+2e-12*np.abs(expected)), (tag, float(err.max()), int(np.argmax(err)))
    assert int(got[0]) == int(expected[0]), (tag, 'feasibility')


def ball(rng, radius):
    v = rng.normal(size=3); return radius*rng.random()**(1/3)*v/np.linalg.norm(v)


def perturb(row, rng, extreme=False):
    v = row.copy(); bu, bd = expanded(row)
    for offset, bound in [(0, bu), (18, bd)]:
        v[offset:offset+3] += ball(rng, bound[0])
        v[offset+3:offset+6] += ball(rng, bound[1])
        v[offset+6:offset+10] = multiply(v[offset+6:offset+10], axis_quaternion(ball(rng, bound[2])))
    v[11:14] += ball(rng, bu[3]); v[28:31] += ball(rng, bd[3])
    v[10] += rng.uniform(-row[78], row[78]); v[14] += rng.uniform(-row[79], row[79])
    v[15:18] += ball(rng, row[80])
    if extreme:
        # 四足/等效点的位置与速度坐标极值；不把随机样本数当作证明。
        v = row.copy(); axis = int(rng.integers(3)); sign = rng.choice([-1, 1])
        v[axis] += sign*bu[0]; v[18+axis] -= sign*bd[0]
        v[3+axis] += sign*bu[1]; v[21+axis] -= sign*bd[1]
        turn = np.zeros(3); turn[axis] = sign*bu[2]
        v[6:10] = multiply(v[6:10], axis_quaternion(turn))
        turn[axis] = -sign*bd[2]; v[24:28] = multiply(v[24:28], axis_quaternion(turn))
        v[11+axis] += sign*bu[3]; v[28+axis] -= sign*bd[3]
        v[10] += sign*row[78]; v[14] -= sign*row[79]; v[15+axis] -= sign*row[80]
    return v


def development(executable):
    rng = np.random.default_rng(20261011)
    rows = []
    p = np.r_[1.5, 9.81, .025, .03, .045, 0, 0, 0, .02, -.01, .03,
              0, 0, .227, 0, 0, 0, -.125, -.132, .227, .125, -.132, .227,
              -.125, .132, .227, .125, .132, .227, 1.2, 1.2, .15, .0001]
    for k in range(200):
        x = np.r_[rng.uniform(-.3, .3, 3), rng.uniform(-.4, .4, 3), axis_quaternion(ball(rng, .5))]
        u = np.r_[rng.uniform(1, 29), rng.uniform(-.5, .5, 3)]
        a = u+np.r_[rng.uniform(-2, 2), rng.uniform(-.1, .1, 3)]
        d = np.r_[rng.uniform(-.2, .2, 3), rng.uniform(-.3, .3, 3),
                  multiply(np.array([0., 1., 0., 0.]), axis_quaternion(ball(rng, .4))),
                  rng.uniform(-.4, .4, 3), rng.uniform(-.05, .05, 2), 0, 0, 0, 0]
        physical = p.copy(); physical[11:13] = rng.uniform(-.1, .1, 2)
        if k % 3 == 0:
            a_spd = rng.normal(size=(3, 3))*.03
            inertia = a_spd.T@a_spd+np.diag([.02, .03, .04])
            physical[2:8] = inertia[0, 0], inertia[1, 1], inertia[2, 2], inertia[0, 1], inertia[0, 2], inertia[1, 2]
        error = np.r_[rng.uniform(0, .01, 8), .05, .03, .004, rng.uniform(0, .002)]
        rows.append(np.r_[x, u, a, d, physical, error, 5, 12, 3, 4, 5, 2, 3, 1])
    output, elapsed = probe(executable, rows)
    dominance = 0
    for index, (row, got) in enumerate(zip(rows, output)):
        compare(got, reference(row), f'nonzero reference {index}')
        for j in range(50):
            actual_p, actual_t, _ = nominal(perturb(row, rng, extreme=(j % 10 == 0)))
            assert np.all(got[1:82] <= np.r_[actual_p, actual_t]+1e-10), (index, j, 'not conservative')
            dominance += 1
    wide_rows = []
    for k, row in enumerate(rows[:20]):
        v = row.copy(); v[72] = (k+1)*PI/20; v[76] = (20-k)*PI/20
        wide_rows.append(v)
    wide, _ = probe(executable, wide_rows)
    for index, (row, got) in enumerate(zip(wide_rows, wide)):
        compare(got, reference(row), f'wide SO3 reference {index}')
        for j in range(50):
            actual_p, actual_t, _ = nominal(perturb(row, rng, extreme=(j % 10 == 0)))
            assert np.all(got[1:82] <= np.r_[actual_p, actual_t]+1e-10), (index, j, 'wide SO3 not conservative')
            dominance += 1
    # 所有半径独立逐级增加；固定mean/envelope，不能把新集合可行性放宽。
    monotone_rows = []
    for row in rows[:20]:
        for channel in range(12):
            for level in range(6):
                v = row.copy(); v[70:82] = 0; v[70+channel] = level*.001
                monotone_rows.append(v)
    mono, _ = probe(executable, monotone_rows)
    for k, (row, got) in enumerate(zip(monotone_rows, mono)):
        compare(got, reference(row), f'monotonic reference {k}')
        if k % 6:
            assert np.all(got[1:82] <= mono[k-1, 1:82]+1e-14)
            assert not (got[0] and not mono[k-1, 0])
    zero = [row.copy() for row in rows]
    for row in zero:row[70:82] = 0
    zeros, _ = probe(executable, zero)
    for row, got in zip(zero, zeros):
        pp, tt, _ = nominal(row); assert np.max(np.abs(got[1:82]-np.r_[pp, tt])) <= 1e-12
    return {'schema':'contact-tube-independent-reference-v1', 'pass':True,
            'random_seed':20261011, 'nonzero_reference_means':200, 'wide_orientation_means':20, 'expanded_set_dominance_samples':dominance,
            'monotonic_reference_rows':len(monotone_rows), 'zero_reference_means':200,
            'maximum_formula_abs_difference':MAX_ERROR, 'probe_batch_elapsed_s':elapsed,
            'scope':'development numerical verification, no calibration/heldout/safety probability/formal roundoff proof'}


def synthetic_deck(config, t):
    mode = config['motion']; ah, wh, ph, ar, wr, pr, ap, wp, pp = config['heave_roll_pitch_amplitude_frequency_phase']
    v = np.array(config['translation_velocity_ned_mps'], dtype=float) if mode in [1, 4] else np.zeros(3)
    pos = np.array(config['origin_ned_m'], dtype=float)+v*t
    if mode in [2, 4]:pos[2] += ah*math.sin(wh*t+ph); v[2] += ah*wh*math.cos(wh*t+ph)
    roll = ar*math.sin(wr*t+pr) if mode in [3, 4] else 0
    pitch = ap*math.sin(wp*t+pp) if mode in [3, 4] else 0
    dr = ar*wr*math.cos(wr*t+pr) if mode in [3, 4] else 0
    dp = ap*wp*math.cos(wp*t+pp) if mode in [3, 4] else 0
    q = multiply(multiply(axis_quaternion(np.array([roll, 0, 0])),
                          axis_quaternion(np.array([0, -pitch, 0]))), np.array([0., 1., 0., 0.]))
    return np.r_[pos, v, q, dr*math.cos(pitch), dp, dr*math.sin(pitch), np.zeros(6)]


def integration(executable, directory):
    scenes = ['SYN_STATIC', 'SYN_TRANSLATION', 'SYN_HEAVE', 'SYN_ROLLPITCH', 'SYN_COMBINED', 'SYN_INFEASIBLE', 'A-FULL', 'A-CP', 'A-PRED', 'A-ATT']
    records, rows, inputs = [], [], {}
    small = np.array([.0001, .0001, .0001, .0001, .0001, .0001, .0001, .0001, .001, .001, .0001, 0])
    large = small*100
    def register(row, scene, kind, when, terminal=False):
        start = len(rows)
        for bound in [np.zeros(12), small, large]:
            v = np.r_[row, bound, 5, 20, 3, 4, 5, 2, 3, 1]; rows.append(v)
        records.append({'scene':scene,'kind':kind,'time':when,'terminal_required':terminal,'row_start':start})
    for scene in scenes:
        base = directory/scene; episode = json.loads((base/'episode.json').read_text())
        inputs[str(base/'episode.json')] = hashlib.sha256((base/'episode.json').read_bytes()).hexdigest()
        physical = None
        requests = sorted(base.glob('request_*/result.json'), key=lambda p:int(p.parent.name.split('_')[-1]))
        if not requests:
            # 原不可行证书无request文件，输入取原同物理参数，actual t0仍显式synthetic。
            template = json.loads((directory/'SYN_STATIC/request_0/request.json').read_text())['request']
            physical = np.array(template['physical33'])
        for resultfile in requests:
            reqfile = resultfile.parent/'request.json'
            for f in [resultfile, reqfile]:inputs[str(f)] = hashlib.sha256(f.read_bytes()).hexdigest()
            request = json.loads(reqfile.read_text())['request']; result = json.loads(resultfile.read_text())
            physical = np.array(request['physical33'])
            candidate = result['candidate']
            if candidate is None:
                records.append({'scene':scene,'kind':'failed_no_candidate','time':request['request_time_s'], 'semantic':result['semantic']})
                continue
            n = request['active_steps']
            if 'active_steps' not in candidate:
                assert n == 20, 'missing legacy metadata permitted only for original N20 layout'
            else:
                assert candidate['active_steps'] == n
            assert len(candidate['z']) == n+1 and len(candidate['u']) == n
            for k in range(n+1):
                z = np.array(candidate['z'][k]); control = np.array(candidate['u'][min(k, n-1)])
                register(np.r_[z[:10], control, z[10:14], request['deck_nodes'][k], physical], scene, 'candidate_node',
                         request['request_time_s']+.05*k, terminal=k == n)
        for k, sample in enumerate(episode['samples']):
            state = sample['state']; x = np.r_[state['p'], state['v'], state['q_wxyz']]
            deck = synthetic_deck(episode['synthetic_config'], sample['time'])
            row = np.r_[x, sample['u'], sample['a'], deck, physical]
            pp, tt, _ = nominal(row)
            assert np.max(np.abs(pp-np.array(sample['evaluation']['path39']))) < 1e-9
            assert np.max(np.abs(tt-np.array(sample['evaluation']['terminal42']))) < 1e-9
            register(row, scene, 'actual_sample', sample['time'], terminal=episode['success'] and k == len(episode['samples'])-1)
    values, elapsed = probe(executable, rows, allow_invalid=True)
    decisions = []
    for record in records:
        if 'row_start' not in record:decisions.append(record); continue
        j = record.pop('row_start'); group = values[j:j+3]
        if any(isinstance(g, str) for g in group):
            assert all(isinstance(g, str) for g in group), 'inconsistent invalid-set decisions'
            for row in rows[j:j+3]:
                assert np.linalg.norm(row[21:24])+row[75] > row[86], 'unexpected invalid deck envelope contract'
            assert record['scene'] == 'SYN_INFEASIBLE', 'unregistered invalid historical input'
            record['pointwise_pass_zero_small_large'] = [False]*3
            record['minimum_path_zero_small_large'] = [None]*3
            record['minimum_terminal_zero_small_large'] = [None]*3
            record['invalid_input_reasons'] = group
            decisions.append(record); continue
        group = np.array(group)
        for k in range(3):compare(group[k], reference(rows[j+k]), f'history {j+k}')
        assert np.all(group[1, 1:82] <= group[0, 1:82]+1e-14)
        assert np.all(group[2, 1:82] <= group[1, 1:82]+1e-14)
        # approach只需要path39，终端才要求terminal42；保留全部负值而不强制PASS。
        end = 82 if record['terminal_required'] else 40
        valid = [bool(np.all(g[1:end] > 1e-9+2e-12*np.abs(g[1:end]))) for g in group]
        assert not (valid[1] and not valid[0]) and not (valid[2] and not valid[1])
        record['pointwise_pass_zero_small_large'] = valid
        record['all_81_margins_numerically_resolved_zero_small_large'] = [bool(g[-1]) for g in group]
        record['minimum_path_zero_small_large'] = [float(g[1:40].min()) for g in group]
        record['minimum_terminal_zero_small_large'] = [float(g[40:82].min()) for g in group]
        decisions.append(record)
    summaries = {}
    for scene in scenes:
        relevant = [v for v in decisions if v['scene'] == scene and 'pointwise_pass_zero_small_large' in v]
        summaries[scene] = {'records':len(relevant),'all_actual_path_and_actual_final_terminal':[
            all(v['pointwise_pass_zero_small_large'][k] for v in relevant if v['kind'] == 'actual_sample') for k in range(3)],
            'rejected_nodes_zero_small_large':[sum(not v['pointwise_pass_zero_small_large'][k] for v in relevant) for k in range(3)],
            'actual_final_terminal':[v for v in relevant if v['kind'] == 'actual_sample' and v['terminal_required']],
            'failed_candidate_null':[v for v in decisions if v['scene'] == scene and v['kind'] == 'failed_no_candidate']}
    return {'schema':'contact-tube-readonly-full-duration-integration-v1','pass':True,'source_evidence_sha256':inputs,
            'distinct_point_records':len(records),'probe_rows':len(rows),'probe_batch_elapsed_s':elapsed,
            'maximum_formula_abs_difference':MAX_ERROR,'bounds_small':small.tolist(),'bounds_large':large.tolist(),
            'scenes':summaries,'decisions':decisions,'new_solves':0,'new_commands':0,'new_plant_advances':0,
            'scope':'pointwise lower-bound audit of frozen synthetic witnesses/actual samples; no continuous robust window or COMMIT qualification'}


def main():
    p = argparse.ArgumentParser(); p.add_argument('--probe', type=Path, required=True)
    p.add_argument('--output', type=Path, required=True); p.add_argument('--evidence', type=Path)
    args = p.parse_args()
    if args.output.exists():raise FileExistsError('exclusive evidence output already exists')
    result = integration(args.probe, args.evidence) if args.evidence else development(args.probe)
    result['source_sha256'] = hashlib.sha256(Path(__file__).read_bytes()).hexdigest()
    with args.output.open('x') as f:json.dump(result, f, indent=2, allow_nan=False); f.write('\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ['source_evidence_sha256', 'decisions', 'scenes']}, indent=2))
    if 'scenes' in result:
        print(json.dumps({k:{a:b for a,b in v.items() if a not in ['actual_final_terminal', 'failed_candidate_null']} for k,v in result['scenes'].items()}, indent=2))


if __name__ == '__main__':main()

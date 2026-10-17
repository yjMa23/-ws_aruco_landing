"""Full literal continuous-source replay; truth is used only by this evaluator."""
from pathlib import Path
import csv, hashlib, importlib.util, json, math, struct, sys
import numpy as np
from scipy.spatial.transform import Rotation

_path = Path(__file__).resolve().parents[1] / 'contact_singer_calibration_offline/episode_evaluation.py'
_spec = importlib.util.spec_from_file_location('independent_grid_evaluation', _path)
_grid = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_grid)


def sha(p):
    return hashlib.sha256(Path(p).read_bytes()).hexdigest()


def rotations(q):
    return Rotation.from_quat(np.asarray(q)[..., [1, 2, 3, 0]])


def distance(a, b):
    return (rotations(a).inv() * rotations(b)).magnitude()


def flow(left, d):
    """Closed form of Singer integration, independent of the C++ Van Loan code."""
    d = np.asarray(d)
    out = np.broadcast_to(left, (*d.shape, 20)).copy()
    decay = np.exp(-4. * d)
    out[..., 0] = left[0] + d
    out[..., 1:4] = left[1:4] + d[..., None] * left[4:7] + (
        .25 * (d - .25 * (1. - decay)))[..., None] * left[7:10]
    out[..., 4:7] = left[4:7] + (.25 * (1. - decay))[..., None] * left[7:10]
    out[..., 7:10] = decay[..., None] * left[7:10]
    q = Rotation.from_rotvec(d[..., None] * left[14:17] +
                            .5 * d[..., None] ** 2 * left[17:20]) * rotations(left[10:14])
    out[..., 10:14] = q.as_quat()[..., [3, 0, 1, 2]]
    out[..., 14:17] = left[14:17] + d[..., None] * left[17:20]
    return out


def bounds(left, right, L, R, d):
    end = flow(left, np.array(.05))
    anchor = np.array([np.linalg.norm(end[1:4] - right[1:4]),
                       np.linalg.norm(end[4:7] - right[4:7]),
                       distance(end[10:14], right[10:14]),
                       np.linalg.norm(end[14:17] - right[14:17])])
    d = np.asarray(d); e = .05 - d
    B = 5. + np.linalg.norm(left[7:10]); C = 1. + np.linalg.norm(left[17:20])
    path = lambda a, b: .5 * (b-a) * (np.linalg.norm(left[14:17]+np.asarray(a)[..., None]*left[17:20], axis=-1) +
                                    np.linalg.norm(left[14:17]+np.asarray(b)[..., None]*left[17:20], axis=-1))
    return np.stack([(e*L[0]+d*(R[0]+anchor[0]))/.05 + .5*B*d*e+2e-12,
                     np.minimum(L[1]+B*d, R[1]+anchor[1]+B*e)+2e-12,
                     np.minimum(L[2]+3*d+path(0., d), R[2]+anchor[2]+3*e+path(d, .05))+2e-12,
                     np.minimum(L[3]+C*d, R[3]+anchor[3]+C*e)+2e-12], axis=-1)


def expected_reason(meta, coarse, grid):
    if float(meta['age']) < 0:
        return 'INVALID_TIME'
    if not int(meta['valid']):
        return 'INVALID_PREDICTION'
    if float(meta['age']) != 0.:
        return 'STALE_OBSERVATION'
    if not int(meta['supported']):
        return 'UNSUPPORTED_ORIGIN'
    for m, b in zip(coarse, grid):
        if (np.linalg.norm(m[4:7])+b[1] > 2 or np.linalg.norm(m[7:10]) > 5 or
            np.linalg.norm(m[17:20]) > 1 or
            np.linalg.norm(m[14:17])*(1+2*np.sin(.5*b[2]))+b[3] > 3):
            return 'MEAN_OR_BALL_OUTSIDE_WHOLE_MOTION'
    for j in range(20):
        m, right = coarse[j:j+2]; end = flow(m, np.array(.05))
        V = max(np.linalg.norm(m[4:7]), np.linalg.norm(end[4:7]))
        W = max(np.linalg.norm(m[14:17]), np.linalg.norm(end[14:17]))
        rv = max(grid[j,1], grid[j+1,1]+np.linalg.norm(end[4:7]-right[4:7])) + (5+np.linalg.norm(m[7:10]))*.025+2e-12
        rw = max(grid[j,3], grid[j+1,3]+np.linalg.norm(end[14:17]-right[14:17])) + (1+np.linalg.norm(m[17:20]))*.025+2e-12
        rr = max(grid[j,2], grid[j+1,2]+distance(end[10:14], right[10:14]))+(3+W)*.025+2e-12
        if V+rv > 2 or rr > math.pi or W+rw+2*np.sin(.5*rr)*W > 3:
            return 'CONTINUOUS_BALL_OUTSIDE_WHOLE_MOTION'
    return 'ACCEPTED_OFFLINE_SINGER_CONTINUOUS'


def initial_margins(mean):
    """Original path39 at the explicitly frozen COM=(0,0,-5), identity, hover probe."""
    rd = rotations(mean[10:14]).as_matrix(); p = mean[1:4]
    body = np.array([-.02,.01,-5.03]); margins = []
    for x, y in [(-.125,-.132),(.125,-.132),(-.125,.132),(.125,.132)]:
        d = rd.T @ (body+np.array([x,y,.227])-p)
        margins.extend([d[2]/.2,(1.2-d[0])/1.2,(1.2+d[0])/1.2,(1.2-d[1])/1.2,(1.2+d[1])/1.2])
    angle = Rotation.from_matrix(rd.T @ np.diag([1.,-1.,-1.])).magnitude()
    margins.extend([14.715/30,(30-14.715)/30,1.,1.,1.,1.,1.,1.])
    margins.extend([1.]*8); margins.extend([1-angle**2/(2*math.pi/3)**2,.75,1.25])
    return np.array(margins)


def evaluate(case, artifact, write_errors=False):
    case = Path(case); grid = np.array(json.load(open(artifact))['global_bounds'])
    meta = list(csv.DictReader(open(case/'input/frame_meta.csv')))
    primary = list(csv.DictReader(open(case/'primary/frames.csv')))
    profile = json.load(open(case/'input/profile.json'))
    assert len(meta) == len(primary) == 601
    for name in ['continuous.bin', 'frames.csv', 'summary.json', 'probe_inputs.csv', 'probe_constraints.bin']:
        assert sha(case/'primary'/name) == sha(case/'reproduced'/name), name
    ep = list(csv.DictReader(open(case/'primary/endpoints.csv')))
    er = list(csv.DictReader(open(case/'reproduced/endpoints.csv')))
    assert len(ep) == len(er) == 12020
    for x, y in zip(ep, er):
        assert {k:v for k,v in x.items() if k != 'elapsed_s'} == {k:v for k,v in y.items() if k != 'elapsed_s'}
    max_delta = 0.; max_bound_delta = 0.; accepted = points = attempts = 0
    max_path_delta = 0.; geometry_rejections = wire_exclusions = 0
    reasons = {}; errors = []; radii = []; error_hash = hashlib.sha256(b'SINGER_CONTINUOUS_ERRORS_V1\n')
    output = (case/'continuous_errors.bin').open('xb') if write_errors else None
    if output: output.write(b'SINGER_CONTINUOUS_ERRORS_V1\n')
    probe_inputs = list(csv.DictReader(open(case/'primary/probe_inputs.csv'))); assert len(probe_inputs)==601
    with (case/'input/coarse.bin').open('rb') as raw, (case/'primary/continuous.bin').open('rb') as dense, (case/'primary/probe_constraints.bin').open('rb') as path_stream:
        assert raw.readline() == b'SINGER_COARSE_V1\n'
        assert dense.readline() == b'SINGER_JOINT_CONTINUOUS_V1\n'
        assert path_stream.readline() == b'SINGER_PROBE_PATH39_V1\n'
        for tick, (m, result) in enumerate(zip(meta, primary)):
            t, n = struct.unpack('<II', raw.read(8)); assert t == tick
            c = np.frombuffer(raw.read(n*160), '<f8').reshape(n, 20)
            t, count = struct.unpack('<II', dense.read(8)); assert t == tick
            value = np.frombuffer(dense.read(count*192), '<f8').reshape(count, 24)
            pt, pn = struct.unpack('<II',path_stream.read(8)); assert pt==tick and pn==(39 if n else 0)
            actual_path = np.frombuffer(path_stream.read(pn*8),'<f8')
            probe_values = np.array([float(probe_inputs[tick]['value'+str(j)])for j in range(14)])
            np.testing.assert_array_equal(probe_values,np.array([0.,0.,-5.,0.,0.,0.,1.,0.,0.,0.,14.715,0.,0.,0.]))
            margins = initial_margins(c[0]) if n else np.empty(0)
            if n:
                pd = float(np.max(abs(margins-actual_path))); max_path_delta=max(max_path_delta,pd); assert pd<=2e-9
            geometry_rejected = bool(n and margins.min()<0)
            reason = expected_reason(m, c, grid); reasons[reason] = reasons.get(reason, 0)+1
            ok = reason == 'ACCEPTED_OFFLINE_SINGER_CONTINUOUS'
            assert result['reason'] == reason and int(result['accepted']) == ok
            assert float(result['H']) == int(ok) and int(result['command']) == 0
            assert count == (201 if ok else 0)
            err = np.empty((0, 4))
            if ok:
                means = np.empty((201,20)); radius = np.empty((201,4))
                means[::10] = c; radius[::10] = grid
                for j in range(20):
                    d = np.arange(1,10)*.005; idx = j*10+np.arange(1,10)
                    means[idx] = flow(c[j], d); means[idx,0] = idx*.005
                    radius[idx] = bounds(c[j], c[j+1], grid[j], grid[j+1], d)
                # Quaternion sign is representation only, while actual anchors retain exact bytes.
                dots = np.sum(means[:,10:14]*value[:,10:14], axis=1)
                means[dots < 0,10:14] *= -1
                delta = float(np.max(abs(means-value[:,:20])))
                bdelta = float(np.max(abs(radius-value[:,20:])))
                max_delta = max(max_delta, delta); max_bound_delta = max(max_bound_delta, bdelta)
                assert delta <= 2e-9 and bdelta <= 2e-9
                assert np.array_equal(value[::10,:20], c) and np.array_equal(value[::10,20:], grid)
                p,v,q,w = _grid._math.profile_truth(profile, (float(m['time'])-1000)+value[:,0])
                err = np.c_[np.linalg.norm(value[:,1:4]-p, axis=1), np.linalg.norm(value[:,4:7]-v, axis=1),
                            distance(value[:,10:14],q), np.linalg.norm(value[:,14:17]-w, axis=1)]
                assert np.all(err <= radius+2e-9), (profile['episode'],tick,(err-radius).max())
                now = float(m['time'])
                eligible = [j for j in range(20) if (now+(j+1)*.05)-now <= 1.]
                errors.append(err); radii.append(radius); accepted += 1; points += count
                assert int(result['source_guard_status'])==0
                if geometry_rejected:
                    attempts+=1;geometry_rejections+=1
                    assert int(result['opportunity_status'])==2 and int(result['opportunities'])==0 and int(result['attempts'])==1
                    assert result['state']=='RECOVER_ISOLATED_REQUEST_REJECTION'
                    assert result['opportunity_reason']=='invalid current opportunity input: initial fixed state/control violates frozen hard path geometry/bounds'
                else:
                    attempts+=len(eligible);wire_exclusions+=20-len(eligible)
                    assert int(result['opportunities']) == int(result['attempts']) == len(eligible)
                    assert result['state'] == 'WAIT_ISOLATED_PROBE'
            else:
                assert int(result['attempts']) == 0 and result['state'] == 'NOT_EXECUTED_H0'
            for j, e in enumerate(ep[tick*20:(tick+1)*20]):
                assert e['episode'] == profile['episode'] and int(e['tick']) == tick
                assert float(e['tau']) == (j+1)*.05 and float(e['position_radius']) == grid[j+1,0]
                covered = ok and not geometry_rejected and (float(m['time'])+(j+1)*.05)-float(m['time']) <= 1.
                attempted = covered or (ok and geometry_rejected and j==0)
                assert int(e['attempted']) == int(attempted) and int(e['eligible']) == int(covered)
                if covered: assert e['reason'] == 'ROBUST_GAP_NECESSARY_SET_EMPTY'
                if ok and geometry_rejected:
                    assert 'initial fixed state/control violates frozen hard path geometry/bounds' in e['reason'] if j==0 else e['reason']=='REQUEST_GEOMETRY_OR_STATE_REJECTED'
                elif ok and not covered: assert e['reason'] == 'STRICT_WIRE_HORIZON_NOT_COVERED'
            encoded = struct.pack('<II',tick,count)+err.astype('<f8').tobytes()
            error_hash.update(encoded)
            if output: output.write(encoded)
        assert raw.read(1) == dense.read(1) == path_stream.read(1) == b''
    if output:
        import os
        output.flush(); os.fsync(output.fileno()); output.close()
    assert sha(case/'continuous_errors.bin') == error_hash.hexdigest()
    E = np.concatenate(errors); B = np.concatenate(radii)
    return dict(pass_=True, episode=profile['episode'], frames=601, accepted_origins=accepted,
                continuous_points=points, actual_original_binder_attempts=attempts, reasons=reasons,
                max_independent_mean_delta=max_delta, max_independent_bounds_delta=max_bound_delta,
                max_independent_path39_delta=max_path_delta, fixed_request_geometry_rejections=geometry_rejections,
                strict_wire_horizon_exclusions=wire_exclusions,
                error_stats=_grid.stats(E), radius_stats=_grid.stats(B), minimum_slack=(B-E).min(axis=0).tolist(),
                all_sampled_errors_inside=True, dense_sampling_is_not_the_continuous_proof=True,
                isolated_source_probes_not_controller_mission=True, GOAL='ACTIVE')


if __name__ == '__main__':
    result = evaluate(sys.argv[1], sys.argv[2], len(sys.argv)>3 and sys.argv[3]=='--write-errors')
    print(json.dumps(result, indent=2))

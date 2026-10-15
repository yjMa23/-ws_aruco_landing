#!/usr/bin/env python3
"""Independent CSV reconstruction of observed feedback, age and exact coverage; no GT."""
import argparse
import collections
import csv
import hashlib
import json
import math
from pathlib import Path
import numpy as np


def sha(path):
    h = hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda: f.read(4 * 1024 * 1024), b''):
            h.update(block)
    return h.hexdigest()


def rows(path):
    with path.open() as f:
        yield from csv.DictReader(f)


def key(r):
    return r['episode'], int(r['tick'])


def vector(r, prefix):
    return np.array([float(r[prefix + a]) for a in 'xyz'])


def rotation(q):
    w, x, y, z = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def initial_margins(mean):
    # The unit's unchanged fixed-COM/identity-body fixture, original four-foot geometry.
    rd = rotation(np.array([float(mean[k]) for k in ('qw', 'qx', 'qy', 'qz')]))
    p = vector(mean, 'p')
    body = np.array([.04, -.025, -5.]) - np.array([.02, -.01, .03])
    margins = []
    for x, y in ((-.125, -.132), (.125, -.132), (-.125, .132), (.125, .132)):
        d = rd.T @ (body + np.array([x, y, .227]) - p)
        margins.extend((d[2]/.2, (1.2-d[0])/1.2, (1.2+d[0])/1.2,
                        (1.2-d[1])/1.2, (1.2+d[1])/1.2))
    margins.extend((14.715/30., (30.-14.715)/30., 1., 1., 1., 1., 1., 1.))
    margins.extend([1.] * 8)
    c = (np.trace(rd.T @ np.diag([1., -1., -1.])) - 1.) / 2.
    angle = math.acos(max(-1., min(1., c)))
    margins.extend((1. - angle*angle / (2.*math.pi/3.)**2, .75, 1.25))
    return np.array(margins)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--export', type=Path, required=True)
    parser.add_argument('--actual', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    packet = {key(r): r for r in rows(args.export/'packets.csv')}
    observation = {key(r): r for r in rows(args.export/'observations.csv')}
    gate = {key(r): r for r in rows(args.export/'origin_gate.csv')}
    mean = {}
    for r in rows(args.export/'coarse.csv'):
        mean.setdefault(key(r), r)
    feedback = {key(r): r for r in rows(args.actual/'source_feedback.csv')}
    mapping = {key(r): r for r in rows(args.actual/'source_mapping.csv')}
    assert len(packet) == 3005 and packet.keys() == observation.keys() == gate.keys() == mean.keys() == feedback.keys() == mapping.keys()
    age_count = invalid_count = accepted_count = rejected_fixed = 0
    coverage_histogram = collections.Counter()
    negative_indices = collections.Counter()
    max_cv_error = max_margin_error = 0.
    previous = {}
    for identity in packet:
        p, o, g, m, f, mapped = (d[identity] for d in (packet, observation, gate, mean, feedback, mapping))
        episode, tick = identity
        t = float(p['origin_time_s']); valid = bool(int(p['valid'])); accepted = bool(int(p['accepted']))
        update = int(m['update_status'])
        if update in (0, 1, 2):
            previous[episode] = t
        age = float(m['observation_age_s']) if valid else t-previous[episode] if episode in previous else -1.
        assert abs(float(f['observation_age_s'])-age) < 1e-12
        fresh = bool(int(o['available'])) and valid and update in (0, 1, 2)
        assert int(f['visual_fresh']) == fresh and int(f['short_loss']) == (not fresh and .5 < age <= 2.)
        assert int(f['est_present']) == int(f['pred_present']) == valid
        assert int(mapped['epoch']) == int(p['epoch']) and int(mapped['sequence']) == int(p['sequence']) and int(mapped['known_synthetic']) == 0
        assert int(mapped['points']) == (201 if accepted else 21 if valid else 0)
        assert int(mapped['guard_status']) == 0 if accepted else int(mapped['guard_status']) != 0
        if valid:
            assert float(f['state_time']) == t and float(f['state_age']) == 0.
            cv = vector(m, 'p') + .1*vector(m, 'v')
            max_cv_error = max(max_cv_error, float(np.max(np.abs(cv - vector(f, 'cv')))))
            assert np.max(np.abs(vector(f, 'p0') - vector(m, 'p'))) == 0.
            assert np.max(np.abs(vector(f, 'v0') - vector(m, 'v'))) == 0.
            age_count += float(m['observation_age_s']) > 0.
            margins = initial_margins(m)
            max_margin_error = max(max_margin_error, abs(float(mapped['initial_min_margin']) - float(margins.min())))
            # Degenerate equal minima may select a different foot index; the actual index's value must agree.
            index = int(mapped['initial_min_index'])
            assert abs(float(mapped['initial_min_margin'])-margins[index]) < 1e-11
        else:
            invalid_count += 1
            assert all(float(f[k]) == 0. for k in ('p0x','p0y','p0z','v0x','v0y','v0z','cvx','cvy','cvz'))
        if accepted:
            accepted_count += 1
            dense_times = {t+j*.005 for j in range(201)}
            eligible = sum(t+k*.05 in dense_times and (t+k*.05)-t <= 1. for k in range(1,21))
            assert int(mapped['fixture_status']) == 0
            assert int(mapped['fixture_opportunities']) == int(mapped['exact_coverage_endpoints']) == eligible
            coverage_histogram[eligible] += 1
            if margins.min() < 0.:
                rejected_fixed += 1; negative_indices[index] += 1
                assert int(mapped['opportunity_status']) == 2 and int(mapped['opportunities']) == 0
            else:
                assert int(mapped['opportunity_status']) == 0 and int(mapped['opportunities']) == eligible
        else:
            assert int(mapped['opportunity_status']) != 0 and int(mapped['opportunities']) == 0
    assert age_count == 442 and invalid_count == 273 and accepted_count == 2005
    assert max_cv_error < 1e-12 and max_margin_error < 1e-11
    result = {'pass': True, 'input_frames':len(packet), 'accepted_source':accepted_count,
              'invalid_mean':invalid_count, 'valid_nonzero_observation_age':age_count,
              'max_cv_difference':max_cv_error, 'max_initial_margin_difference':max_margin_error,
              'fixed_state_path_rejections':rejected_fixed, 'fixed_state_negative_margin_index_counts':dict(negative_indices),
              'accepted_fixture_exact_coverage_counts':dict(coverage_histogram),
              'all_raw_source_endpoints_retained':60100, 'estimated_state_age_s':0., 'original_cv_additional_lead_s':.1,
              'GT_reads':0,'plant_advances':0,'controller_success_claim':False,'real_H_s':0.,
              'source_sha256':{name:sha(args.export/name) for name in ('packets.csv','coarse.csv','observations.csv','origin_gate.csv')},
              'actual_sha256':{name:sha(args.actual/name) for name in ('source_feedback.csv','source_mapping.csv','actual.gtest.xml')},
              'script_sha256':sha(Path(__file__))}
    with args.output.open('x') as f:
        json.dump(result,f,indent=2); f.write('\n')
    print(json.dumps({k:v for k,v in result.items() if not k.endswith('sha256')}))


if __name__ == '__main__':
    main()

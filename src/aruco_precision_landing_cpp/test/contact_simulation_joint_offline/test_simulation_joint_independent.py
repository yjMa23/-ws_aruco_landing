#!/usr/bin/env python3
"""Independent frame/ball, original39/42 and exact gap-interval verification."""
import argparse
import csv
import hashlib
import importlib.util
import json
import math
from collections import Counter
from fractions import Fraction
from pathlib import Path
import numpy as np


def sha(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def rotation(q):
    w, x, y, z = q
    return np.array([[1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
                     [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
                     [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)]])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--export", type=Path, required=True)
    parser.add_argument("--actual", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--fixture", choices=("fixed_first_state", "estimated_current_mean_math"), required=True)
    args = parser.parse_args()
    source_origins = list(csv.DictReader((args.export / "packets.csv").open()))
    actual_origins = list(csv.DictReader((args.actual / "origins.csv").open()))
    assert len(source_origins) == len(actual_origins) == 3005
    accepted = 0
    for source, actual in zip(source_origins, actual_origins):
        for name in ("episode", "tick", "epoch", "sequence"):
            assert source[name] == actual[name]
        expected = source["accepted"] == "1"
        assert expected == (actual["has_payload"] == "1") == (actual["guard_status"] == "0")
        assert actual["source_reason"] == source["status"]
        assert float(actual["H_s"]) == float(source["H_s"])
        assert actual["endpoints"] == "20" and actual["runtime"] == actual["commands"] == actual["plant_advance"] == "0"
        accepted += expected
    assert accepted == 2005
    maximum = 0.
    count = 0
    current = {}; coarse = {}
    with (args.export / "dense.csv").open() as source, (args.actual / "converted.csv").open() as actual:
        for a, b in zip(csv.DictReader(source), csv.DictReader(actual), strict=True):
            assert a["episode"] == b["episode"] and a["tick"] == b["tick"]
            q = np.array([float(a[x]) for x in ("qw", "qx", "qy", "qz")])
            w = np.array([float(a[x]) for x in ("wx", "wy", "wz")])
            expected = rotation(q).T @ w
            got = np.array([float(b[x]) for x in ("wx_deck", "wy_deck", "wz_deck")])
            radius = float(a["angular_velocity_radps"]) + 2*math.sin(float(a["orientation_rad"])/2)*np.linalg.norm(w)
            error = max(float(np.max(np.abs(expected-got))), abs(radius-float(b["omega_radius_deck"])))
            maximum = max(maximum, error)
            assert error <= 1e-12 and b["inverse_exact"] == "1"
            for left, right in (("position_m", "position_radius"), ("velocity_mps", "velocity_radius"), ("orientation_rad", "orientation_radius")):
                assert float(a[left]) == float(b[right])
            assert float(b["position_radius"]) >= .05199825531284588
            key = (a["episode"], a["tick"])
            index = int(b["index"])
            if index == 0:
                current[key] = (np.array([float(a[x]) for x in ("px", "py", "pz")]),
                                np.array([float(a[x]) for x in ("vx", "vy", "vz")]), q, w)
                coarse[key] = []
            if index % 10 == 0:
                coarse[key].append(float(a["tau_s"]))
            count += 1
    assert count == 403005
    source_endpoints = list(csv.DictReader((args.export / "endpoints.csv").open()))
    actual_endpoints = list(csv.DictReader((args.actual / "endpoints.csv").open()))
    assert len(source_endpoints) == len(actual_endpoints) == 60100
    origins = {(x["episode"], x["tick"]): x for x in source_origins}
    empty = 0
    for a, b in zip(source_endpoints, actual_endpoints):
        key = (a["episode"], a["tick"])
        assert key == (b["episode"], b["tick"]) and a["index"] == b["index"]
        assert float(a["H_s"]) == float(b["H_s"])
        assert float(b["time_s"]) == float(origins[key]["origin_time_s"]) + float(a["tau_s"])
        if float(a["H_s"]) > 0:
            assert float(a["position_radius_m"]) > .005 and b["reason"] == "ROBUST_GAP_NECESSARY_SET_EMPTY"
            empty += 1
        else:
            assert b["reason"] == a["status"]
    assert empty == 40100
    # Reuse the previously qualified independent NumPy39/42 reference, not the new C++ helper.
    reference_path = Path(__file__).resolve().parents[1]/"contact_uncertainty_offline/test_contact_uncertainty_reference.py"
    spec = importlib.util.spec_from_file_location("independent_existing_contact_reference", reference_path)
    reference = importlib.util.module_from_spec(spec); spec.loader.exec_module(reference)
    margin_max = 0.; rows = 0
    generated = {}
    for value in csv.DictReader((args.actual/"generated_endpoints.csv").open()):
        generated.setdefault((value["episode"],value["tick"]),[]).append(float(value["time_s"]))
    actual_lookup = {(x["episode"],x["tick"]):x for x in actual_origins}
    fixture_max = 0.; physical_rejections = 0
    counts = Counter()
    with (args.actual/"current_anchor_inputs.csv").open() as inputs, (args.actual/"current_anchor_margins.csv").open() as margins:
        for a, b in zip(csv.DictReader(inputs), csv.DictReader(margins), strict=True):
            assert (a["episode"],a["tick"]) == (b["episode"],b["tick"])
            row = np.array([float(a[f"input_{k}"]) for k in range(90)])
            got = np.array([float(b[f"path_{k}"]) for k in range(39)]+[float(b[f"terminal_{k}"]) for k in range(42)])
            expected = reference.reference(row)[1:82]
            error = np.abs(expected-got); margin_max=max(margin_max,float(error.max()))
            assert np.all(error <= 1e-9+2e-12*np.abs(expected))
            key = (a["episode"],a["tick"]); origin = actual_lookup[key]
            assert origin["fixture"] == args.fixture
            p,v,q,w = current[key]
            if args.fixture == "estimated_current_mean_math":
                offset = rotation(q)@np.array([0.,0.,.202])
                body = reference.multiply(q,np.array([0.,1.,0.,0.]))
                expected_state = np.r_[p+offset,v+np.cross(w,offset),body]
                expected_rate = rotation(body).T@w
            else:
                first_p,first_v,_,_ = next(iter(current.values()))
                expected_state = np.r_[first_p+np.array([0.,0.,-.202]),first_v,[1.,0.,0.,0.]]
                expected_rate = np.zeros(3)
            fixture_error = max(float(np.abs(row[:10]-expected_state).max()),float(np.abs(row[11:14]-expected_rate).max()),float(np.abs(row[15:18]-expected_rate).max()))
            fixture_max=max(fixture_max,fixture_error); assert fixture_error <= 1e-12
            path = reference.nominal(row)[0]
            is_rejected = origin["generator_status"] != "0"
            if is_rejected:
                assert float(path.min()) < 1e-12 and origin["generated_endpoints"] == "0"
                assert "initial fixed state/control violates frozen hard path geometry/bounds" in origin["generator_reason"]
                physical_rejections += 1
                expected_times=[]
            else:
                assert float(path.min()) >= -1e-12
                now = float(origins[key]["origin_time_s"])
                expected_times = [now+tau for tau in coarse[key][1:] if now+tau>now and (now+tau)-now <= 1.]
            assert generated.get(key,[]) == expected_times
            assert int(origin["generated_endpoints"]) == len(expected_times)
            counts[str(len(expected_times))] += 1
            rows += 1
    assert rows == 2005
    # This is a scalar necessary-set lemma, not an invented smaller qualified statistical packet.
    half = .005
    lemma = []
    for rho in (0., np.nextafter(half,0.), half, np.nextafter(half,math.inf), .05199825531284588):
        width = 2*Fraction.from_float(float(rho))
        exact_interval = Fraction.from_float(.010)
        necessary_empty = width > exact_interval
        assert necessary_empty == (rho > half)
        lemma.append({"rho_m":float(rho),"necessary_empty":necessary_empty})
    result={"pass":True,"origins":3005,"accepted":accepted,"H0_retained":1000,"converted_points":count,
            "all_endpoints":60100,"accepted_empty_endpoints":empty,"current_anchor_original39_42_rows":rows,
            "maximum_frame_ball_difference":maximum,"maximum_original_margin_difference":margin_max,
            "fixture":args.fixture,"maximum_fixture_difference":fixture_max,
            "initial_hard_path_rejections_retained":physical_rejections,"generated_endpoint_count_distribution":dict(counts),
            "exact_scalar_gap_lemma":lemma,"independent_original_reference_sha256":sha(reference_path),
            "commands":0,"plant_advance":0,"real_H_s":0,"runtime":False,
            "scope":"conditional simulation source/forecast conversions and explicit current-anchor fixture only; no actual execution/landing claim"}
    with args.output.open("x") as stream: json.dump(result,stream,indent=2,allow_nan=False)
    print(json.dumps(result))


if __name__ == "__main__":
    main()

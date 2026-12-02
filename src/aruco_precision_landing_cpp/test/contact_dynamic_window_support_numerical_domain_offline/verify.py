"""Independent high-precision point evaluation of the frozen necessary conditions."""
import collections
import copy
from fractions import Fraction
import itertools
import json
import math
from pathlib import Path
import random
import subprocess
import sys

import mpmath as mp

mp.mp.dps = 100
M = mp.mpf
ROOT = Path("build/contact_dynamic_window_support_readiness_20261202/adoption_validation/rebuild")
REVIEW = Path("../ws_aruco_landing-bfd6d961/build/chatgpt_codex/reviews")
NEGATIVE = REVIEW / "dynamic-window-support-readiness-independent-negative-20261202.json"
MARGIN = M(1e-9)
FEET = [(M(x), M(y), M(.227)) for x, y in itertools.product([-.125, .125], [-.132, .132])]
GRID = [float(M(1000) + M(i)/20) for i in range(41)]
EXTREMA = collections.defaultdict(lambda: [M(0), M(0)])
COUNTS = collections.Counter()


def read(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def length(v):
    return mp.sqrt(mp.fsum(x*x for x in v))


def unit(raw):
    q = list(map(M, raw))
    return [x/length(q) for x in q]


def matrix(q):
    w, x, y, z = q
    return mp.matrix([
        [1-2*(y*y+z*z), 2*(x*y-w*z), 2*(x*z+w*y)],
        [2*(x*y+w*z), 1-2*(x*x+z*z), 2*(y*z-w*x)],
        [2*(x*z-w*y), 2*(y*z+w*x), 1-2*(x*x+y*y)],
    ])


def angle(a, b):
    # Stable scalar/vector decomposition of the relative rotation, independent of chord test.
    w, x, y, z = a
    p, i, j, k = b
    return 2*mp.atan2(length([w*i-x*p-y*k+z*j, w*j+x*k-y*p-z*i, w*k-x*j+y*i-z*p]),
                      abs(w*p+x*i+y*j+z*k))


def enclose(label, pair, value):
    lo, hi = map(M, pair)
    # Guard only the 100-decimal oracle calculation, never the binary64 decision.
    slack = M("1e-95")
    assert lo-slack <= value <= hi+slack, (label, pair, str(value))
    sizes = EXTREMA[label]
    sizes[0] = max(sizes[0], value-lo)
    sizes[1] = max(sizes[1], hi-value)
    COUNTS[label] += 1


def enclose_vector(label, box, values):
    assert len(box) == len(values)
    for pair, value in zip(box, values):
        enclose(label, pair, value)


def wave(f, t):
    a, omega, phase = map(M, f["roll"])
    theta = omega*(t-1000)+phase
    roll = a*mp.sin(theta)
    return theta, roll, [mp.cos(roll/2), mp.sin(roll/2), M(0), M(0)]


def deck_at(f, t, trace, output):
    if f["source"] == "KNOWN_MOTION_SYNTHETIC":
        theta, roll, deck = wave(f,t)
        enclose("phase",trace["phase_rad"],theta)
        enclose("roll",trace["roll_rad"],roll)
    else:
        assert not trace
        deck = unit(f["deck_frd_q_wxyz"])
    enclose_vector("deck_q",output,deck)
    return deck


def command_box(u, k):
    lows = [max(M(0 if i == 0 else -1.5), x-k*M(3 if i == 0 else .15)) for i,x in enumerate(u)]
    highs = [min(M(30 if i == 0 else 1.5), x+k*M(3 if i == 0 else .15)) for i,x in enumerate(u)]
    return lows, highs


def reference(r, u, command, k):
    lo, hi = command_box(u,k)
    enclose_vector("command_lower_endpoint",r["lower_endpoint_intervals"],lo)
    enclose_vector("command_upper_endpoint",r["upper_endpoint_intervals"],hi)
    violation = max(M(0), *(a-x for a,x in zip(lo,command)), *(x-b for x,b in zip(command,hi)))
    assert M(r["violation_lower"]) <= violation
    if r["status"] == "EXCLUDED":
        assert violation > MARGIN
        COUNTS["command_witness"] += 1


def verify(q, out):
    assert out["status"] == "SCREENED", (q["decision_s"],out)
    assert out["numeric_domain"] == "FROZEN_BINARY64_1000_1002"
    now = M(q["decision_s"])
    body = unit(q["state"]["q_wxyz"])
    enclose_vector("body_q",out["body_q_wxyz"],body)
    f = q["forecast"]
    analytic = f["source"] == "KNOWN_MOTION_SYNTHETIC"
    deck = deck_at(f,now,out["current_analytic"],out["current_deck_aligned_q_wxyz"])
    omega = abs(M(f["roll"][0])*M(f["roll"][1])) if analytic else M(f["omega_bound_radps"])
    enclose("deck_rate",out["deck_rate_bound_radps"],omega)
    normal = -(matrix(body).T*matrix(deck))[:,2]
    enclose_vector("normal",out["body_normal_frd"],list(normal))
    initial_angle = angle(body,deck)
    u = list(map(M,q["previous"]["u"]))
    index = GRID.index(q["next_adoption_s"])
    schedule = list(map(M,GRID[index:]))
    if "reference_command" in q:
        r = q["reference_command"]
        command = list(map(M,r["u"]))
        reference(out["same_reference_vector_at_next_adoption"],u,command,1)
        if r["adoption_s"] in GRID[index:]:
            reference(out["reference_command"],u,command,GRID.index(r["adoption_s"])-index+1)
        else:
            assert out["reference_command"]["status"] == "UNKNOWN"

    assert len(q["candidates"]) == len(out["candidates"])
    witnesses = []
    for request, c in zip(q["candidates"],out["candidates"]):
        assert request["s"] == c["s"]
        t = M(request["s"])
        if t < now or t > 1002 or t > M(f["valid_to_s"]):
            assert c["status"] == ("REJECT" if t < now or t > 1002 else "UNKNOWN")
            continue
        assert c["status"] == "SCREENED"
        quiet = M("1001.9")-t
        for label, value in {
            "lead_s":t-now, "contact_reserve_s":1002-t, "quiet_reserve_s":quiet,
            "one_second_time_reserve_s":1001-t, "to_tc_s":M(q["tc_s"])-t,
            "from_search_start_s":t-M(q["nominal_search_window_s"][0]),
            "to_search_end_s":M(q["nominal_search_window_s"][1])-t,
            "to_nominal_touch_s":M(q["nominal_touch_s"])-t,
        }.items():
            enclose(label,c[label],value)
        expected_segments = []
        for k, (left,right) in enumerate(zip([now]+schedule,schedule)):
            hi = min(t,right)
            if left >= hi:
                continue
            if k == 0:
                speed = length(u[1:])
            else:
                lo, high = command_box(u,k)
                speed = length([max(abs(a),abs(b)) for a,b in zip(lo[1:], high[1:])])
            expected_segments.append((k,left,hi,speed))
        assert len(c["segments"]) == len(expected_segments)
        for seg,(k,left,right,speed) in zip(c["segments"],expected_segments):
            assert (seg["k"],M(seg["start_s"]),M(seg["end_s"])) == (k,left,right)
            enclose("duration",seg["duration_s"],right-left)
            enclose("worst_rate",seg["worst_rate_radps"],speed)
        body_path = mp.fsum((b-a)*speed for _,a,b,speed in expected_segments)
        deck_path = (t-now)*omega
        path = body_path+deck_path
        enclose("body_path",c["body_path_rad"],body_path)
        enclose("deck_path",c["deck_path_rad"],deck_path)
        enclose("relative_path",c["relative_path_rad"],path)
        assert M(c["relative_path_upper_rad"]) >= path
        delta = 2*mp.sin(min(mp.pi,path)/2)
        assert M(c["normal_change_upper"]) >= delta
        spread = M(0)
        for row in c["pairs"]:
            # Match the archived FRD ordering (y outer, x inner).
            feet = [FEET[i] for i in (0,2,1,3)]
            d = [x-y for x,y in zip(feet[row["i"]],feet[row["j"]])]
            gap = mp.fdot(normal,d)
            enclose("gap",row["gap_difference_m"],gap)
            distance = length(d)
            enclose("foot_distance",row["distance_m"],distance)
            assert M(row["change_upper_m"]) >= distance*delta
            remaining = max(M(0),abs(gap)-distance*delta)
            assert M(row["remaining_lower_m"]) <= remaining
            spread = max(spread,remaining)
        assert M(c["spread_lower_m"]) <= spread
        fixed = c["fixed_deck_aligned"]
        enclose("initial_chord",fixed["initial_chord"],2*mp.sin(initial_angle/4))
        target_angle = M(0)
        if analytic or t == now:
            target = deck_at(f,t,fixed["target_analytic"],fixed["target_q_wxyz"])
            target_angle = angle(body,target)
            enclose("target_chord",fixed["target_chord"],2*mp.sin(target_angle/4))
        else:
            assert "target_chord" not in fixed and "target_q_wxyz" not in fixed
        assert M(fixed["allowed_chord_upper"]) >= 2*mp.sin(min(mp.pi,path+MARGIN)/4)
        proof = {}
        checks = [
            ("four_gaps_4mm",c["four_gaps_4mm"],spread-M(.004)-MARGIN),
            ("four_positive_loads_2mm",c["four_positive_loads_2mm"],spread-M(.002)-MARGIN),
            ("fixed_attitude_only",fixed["status"],max(initial_angle,target_angle)-path-MARGIN),
            ("quiet_clock",c["quiet_clock"],-quiet-MARGIN),
        ]
        for key,status,excess in checks:
            if status == "EXCLUDED":
                assert excess > 0, (key,q["decision_s"],c["s"],str(excess))
                proof[key] = mp.nstr(excess,32)
                COUNTS["witness_"+key] += 1
            else:
                assert status == "NOT_EXCLUDED"
        witnesses.append((c,proof))
    return witnesses


def run_cases(cli, q0, output):
    seed = 20261202
    rng = random.Random(seed)
    cases = []
    def add(name, mutate, expected="SCREENED"):
        q = copy.deepcopy(q0)
        mutate(q)
        cases.append((name,q,expected))

    negative = json.loads(NEGATIVE.read_text())["counterexample"]
    target = M(negative["candidates"][0]["s"])
    n_theta,n_roll,_ = wave(negative["forecast"],target)
    _,initial_roll,_ = wave(negative["forecast"],M(1001))
    nr = negative["state"]["q_wxyz"]
    body_roll = 2*mp.atan2(M(nr[1]),M(nr[0]))
    assert abs(n_roll-body_roll) < M("1e-17")
    cases.append(("old_exact",negative,"UNSUPPORTED_NUMERIC_DOMAIN"))
    domain = "UNSUPPORTED_NUMERIC_DOMAIN"
    add("huge_frequency",lambda q:q["forecast"].update(roll=[.03,1e16,0]),domain)
    add("zero_amplitude_huge_phase",lambda q:q["forecast"].update(roll=[0,1,1e16]),domain)
    add("one_ulp_above_frequency",lambda q:q["forecast"].update(roll=[.01,math.nextafter(1,2),0]),domain)
    add("one_ulp_above_phase",lambda q:q["forecast"].update(roll=[.01,1,math.nextafter(1,2)]),domain)
    add("one_ulp_above_amplitude",lambda q:q["forecast"].update(roll=[math.nextafter(.1,1),1,1]),domain)
    add("origin_mismatch",lambda q:q.update(origin_s=1000.001),domain)
    add("integer_conversion",lambda q:q.update(decision_s=2**53+1),domain)
    add("integer_parser_promotion",lambda q:q.update(decision_s=2**80+1),domain)
    add("clock_outside",lambda q:q["forecast"].update(issued_s=998.999),domain)
    add("candidate_outside",lambda q:q.update(candidates=[{"s":1004}]),domain)
    add("reference_outside",lambda q:q["reference_command"].update(u=[0,101,0,0]),domain)
    add("invalid_quaternion",lambda q:q["state"].update(q_wxyz=[0,0,0,0]),domain)
    add("rate_mismatch",lambda q:q["state"].update(omega_body_frd_radps=[0,0,0]),"ACTUAL_BODY_RATE_MISMATCH")
    add("missing_rate",lambda q:q["state"].pop("omega_body_frd_radps"),"MISSING_ACTUAL_BODY_RATE")
    add("missing_previous",lambda q:q.pop("previous"),"MISSING_PREVIOUS")
    add("wrong_previous",lambda q:q["previous"].update(identity="bad"),"PREVIOUS_IDENTITY_OR_ADOPTION_TIME")
    add("wrong_epoch",lambda q:q["state"].update(epoch=0),"STATE_IDENTITY_OR_TIME")
    add("wrong_forecast",lambda q:q["forecast"].update(identity="bad"),"FORECAST_IDENTITY")
    add("future_forecast",lambda q:q["forecast"].update(issued_s=math.nextafter(1000,1001)),"FUTURE_FORECAST")
    add("unissued",lambda q:q["forecast"].pop("issued_s"),"UNISSUED_FORECAST")
    add("already_contacted",lambda q:q["state"].update(contacted=True),"ALREADY_CONTACTED_FREE_FLIGHT_INAPPLICABLE")
    add("target_strict_time",lambda q:q.update(candidates=[{"s":s} for s in
        [math.nextafter(1000,999),1000,1000.05,math.nextafter(1002,1003)]]))
    add("forecast_horizon",lambda q:q["forecast"].update(valid_to_s=1000.1))
    add("phase_positive_edge",lambda q:q["forecast"].update(roll=[.1,1,1]))
    add("phase_negative_edge",lambda q:q["forecast"].update(roll=[-.1,-1,-1]))
    add("quaternion_sign",lambda q:q["state"].update(q_wxyz=[-x for x in q["state"]["q_wxyz"]]))
    def partial(q):
        q.update(decision_s=1000.02,next_adoption_s=1000.05,candidates=[
            {"s":x} for x in (1000.021,1000.05,1000.051,1001.9,1002)])
        q["previous"].update(adopted_s=1000.)
        q["state"].update(sample_s=1000.02)
        q["forecast"].update(node_s=1000.02)
    add("partial_hold",partial)
    def fixed(q):
        q["state"].update(q_wxyz=[-1,0,0,0],omega_body_frd_radps=[0,0,0])
        q["previous"].update(u=[15,0,0,0])
        q["forecast"].update(roll=[0,1,1])
        q["reference_command"].update(adoption_s=1000,u=[18,.15,-.15,0])
    add("zero_rate_fixed_attainable",fixed)
    def published(q, rate):
        q["forecast"].update(source="PUBLISHED_NODE",deck_frd_q_wxyz=[1,0,0,0],
                             omega_bound_radps=rate)
    add("published",lambda q:published(q,10))
    add("published_bad_bound",lambda q:published(q,math.nextafter(10,11)),domain)
    add("published_negative",lambda q:published(q,-1),"INVALID_DECK_RATE_BOUND")
    for threshold in (.002,.004):
        def gap_boundary(q, threshold=threshold):
            fixed(q)
            a = mp.asin(M(threshold)/(2*M(.132)))/2
            q["state"]["q_wxyz"] = [float(mp.cos(a)),float(mp.sin(a)),0,0]
            q["candidates"] = [{"s":1000}]
        add("gap_equal_"+str(threshold),gap_boundary)
    def unattainable_command(q):
        fixed(q)
        q["reference_command"].update(u=[19,.15,-.15,0])
    add("reference_excluded",unattainable_command)
    for j in range(48):
        def random_case(q):
            q["state"]["q_wxyz"] = [float(v) for v in unit([rng.uniform(-1,1) for _ in range(4)])]
            q["forecast"]["roll"] = [rng.uniform(-.1,.1),rng.uniform(-1,1),rng.uniform(-1,1)]
            q["candidates"] = [{"s":t} for t in [1000,1000+rng.random()/10,1000+rng.random()*2,1002]]
        add("seeded_"+str(j),random_case)

    requests = [q for _,q,_ in cases]
    (output/"adversarial-requests.jsonl").write_text("".join(json.dumps(q)+"\n" for q in requests))
    with (output/"adversarial-requests.jsonl").open() as stdin:
        raw = subprocess.check_output([cli],stdin=stdin,text=True,timeout=60)
    (output/"adversarial-results.jsonl").write_text(raw)
    results = [json.loads(line) for line in raw.splitlines()]
    assert len(results)==len(cases)
    case_report = []
    for (name,q,expected),result in zip(cases,results):
        assert expected == result.get("reason",result["status"]), (name,result)
        if expected == "SCREENED":
            verify(q,result)
        if name == "zero_rate_fixed_attainable":
            assert all(c["fixed_deck_aligned"]["status"] == "NOT_EXCLUDED" for c in result["candidates"])
            assert result["reference_command"]["status"] == "NOT_EXCLUDED"
            assert next(c for c in result["candidates"] if c["s"] == 1001.9)["quiet_clock"] == "NOT_EXCLUDED"
        if name.startswith("gap_equal"):
            key = "four_gaps_4mm" if name.endswith("0.004") else "four_positive_loads_2mm"
            assert result["candidates"][0][key] == "NOT_EXCLUDED"
        if name == "reference_excluded":
            assert result["reference_command"]["status"] == "EXCLUDED"
        if name == "quaternion_sign":
            base = results[[entry[0] for entry in cases].index("target_strict_time")]
            assert result["candidates"][0]["fixed_deck_aligned"]["status"] == base["candidates"][1]["fixed_deck_aligned"]["status"]
        case_report.append({"name":name,"expected":expected,"result":result["status"]})
    invalid = subprocess.check_output([cli],input='NaN\n{"decision_s":1e999}\n',text=True,timeout=5)
    assert all(json.loads(line)["status"]=="REJECT" for line in invalid.splitlines())
    return {"seed":seed,"cases":case_report,"invalid_line_cases":2,"old_counterexample":{
        "phase_at_target":mp.nstr(n_theta,45),"target_roll":mp.nstr(n_roll,45),
        "initial_roll":mp.nstr(initial_roll,45),"body_roll":mp.nstr(body_roll,45),
        "target_body_difference":mp.nstr(n_roll-body_roll,45),
    }}


def main(output):
    # Verify the stated Lagrange remainder budgets with exact rational arithmetic.
    for n in (32,33):
        assert Fraction(3000001,1000000)**n / math.factorial(n) < Fraction.from_float(1e-18)
    q_rows, old_rows, new_rows = read(ROOT/"requests.jsonl"),read(ROOT/"grid.jsonl"),read(output/"grid.jsonl")
    assert len(q_rows)==len(old_rows)==len(new_rows)==82
    differences, preparation = [], []
    counts = collections.defaultdict(collections.Counter)
    witness_file = output/"frozen-witnesses.jsonl"
    with witness_file.open("x") as proofs:
        for q, old, new in zip(q_rows,old_rows,new_rows):
            arm, now = q["arm"],q["decision_s"]
            for field in ("status","reason"):
                assert new.get(field)==old.get(field),(arm,now,field)
            counts[arm]["requests"] += 1
            if q["state"]["contacted"]:
                assert new["reason"] == "ALREADY_CONTACTED_FREE_FLIGHT_INAPPLICABLE"
                counts[arm]["contacted"] += 1
                continue
            checks = verify(q,new)
            assert len(checks)==len(old["candidates"])==len(q["candidates"])
            for key,previous in (("reference_command","reference_command"),
                                  ("same_reference_vector_at_next_adoption","same_reference_vector_at_next_adoption")):
                a,b = old[previous]["status"],new[key]["status"]
                counts[arm][key+":"+b] += 1
                if a!=b:
                    differences.append({"arm":arm,"decision_s":now,"condition":key,"old":a,"new":b,
                                        "new_bounds":new[key]})
            for before,(after,proof) in zip(old["candidates"],checks):
                t = after["s"]
                assert t==before["s"] and after["status"]==before["status"]
                assert after["inside_nominal_search_window"]==before["inside_nominal_search_window"]
                counts[arm]["candidates"] += 1
                if proof:
                    proofs.write(json.dumps({"arm":arm,"decision_s":now,"target_s":t,"positive_excess":proof})+"\n")
                before["fixed_attitude_only"] = before["fixed_deck_aligned"]["status"]
                after["fixed_attitude_only"] = after["fixed_deck_aligned"]["status"]
                for key in ("four_gaps_4mm","four_positive_loads_2mm","fixed_attitude_only","quiet_clock"):
                    a,b = before[key],after[key]
                    counts[arm][key+":"+b] += 1
                    if a != b:
                        differences.append({"arm":arm,"decision_s":now,"target_s":t,"condition": key,
                            "old":a,"new":b,"old_path_upper":before["relative_path_upper_rad"],
                            "new_path_upper":after["relative_path_upper_rad"],
                            "new_spread_lower":after["spread_lower_m"],"new_fixed":after["fixed_deck_aligned"],
                            "independent_positive_excess":proof.get(key)})
                if now in (1001.7,1001.75) and t>=1001.795:
                    preparation.append({"arm":arm,"decision_s":now,"target_s":t,
                        "contact_reserve_s":after["contact_reserve_s"],"quiet_reserve_s":after["quiet_reserve_s"],
                        "spread_lower_m":after["spread_lower_m"],"four_gaps_4mm":after["four_gaps_4mm"],
                        "four_positive_loads_2mm":after["four_positive_loads_2mm"],
                        "fixed_attitude_only":after["fixed_attitude_only"],"quiet_clock":after["quiet_clock"]})
    assert len(counts)==2 and all((c["requests"],c["candidates"],c["contacted"])==(41,954,5)
                                  for c in counts.values())
    adversarial = run_cases(str(output/"query"),q_rows[0],output)
    observations = archived_observations(counts)
    report = {"precision_decimal":mp.mp.dps,"counts":counts,"changed_classifications":len(differences),
        "mismatches":0,"oracle_checks":COUNTS,
        "worst_outward_slack":{k:[mp.nstr(a,12),mp.nstr(b,12)] for k,(a,b) in EXTREMA.items()},
        "adversarial":adversarial}
    for file,obj in (("differences.json",differences),("preparation.json",preparation),
                     ("verification.json",report),("sealed-contact-observations.json",observations)):
        (output/file).write_text(json.dumps(obj,indent=2)+"\n")
    print("Verified 82 requests, 1908 frozen precontact candidates,",len(differences),"classification changes,",
          len(adversarial["cases"]),"adversarial requests and 2 invalid JSON lines")


def archived_observations(arms):
    result = {}
    for arm in arms:
        source = Path("build/contact_dynamic_causal_pair_20261201") / (arm+".jsonl")
        rows = read(source)
        touch, = [(i,r["event"]) for i,r in enumerate(rows,1) if r.get("event")]
        line,event = touch
        adoption_line,adoption = next((i,r) for i,r in enumerate(rows,1)
                                       if i>line and r["kind"]=="ADOPT")
        cutoff_line,cutoff = next((i,r) for i,r in enumerate(rows,1) if r.get("end_abs_s")==1001.9)
        at = event["time_abs_s"]
        def metric(row):
            return {k:row["metrics"][k] for k in ("gap_m","vn_mps")}
        result[arm] = {"source":str(source),"first_touch":{"line":line,"s":at,"foot":event["foot"],
            **metric(event),"contact_reserve_s":mp.nstr(1002-M(at),30),
            "quiet_reserve_s":mp.nstr(M("1001.9")-M(at),30)},
            "post_touch_adoption":{"line":adoption_line,"s":adoption["time_abs_s"],
                "u":adoption["u"],"previous":adoption["old"],
                "roll_slew_radps":adoption["u"][1]-adoption["old"][1],**metric(adoption)},
            "quiet_cutoff":{"line":cutoff_line,"s":cutoff["end_abs_s"],**metric(cutoff)}}
    return result


if __name__ == "__main__":
    main(Path(sys.argv[1]))

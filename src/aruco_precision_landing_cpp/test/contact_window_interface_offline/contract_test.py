"""Bounded standalone JSONL protocol regression."""
from copy import deepcopy
import json
import math
from pathlib import Path
import subprocess
import sys
import tempfile

binary, library, digest, request = sys.argv[1:]
init = json.loads(Path(request).read_text())
expected = json.loads(Path(__file__).with_name("example_expected.json").read_text())
assert init["action"] == "init"
proc = subprocess.Popen([binary, library, digest], stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE, text=True)
def call(record):
    proc.stdin.write(json.dumps(record) + "\n")
    proc.stdin.flush()
    line = proc.stdout.readline()
    assert line, "missing response"
    return json.loads(line)

def verify(response, name):
    assert {k: response[k] for k in expected[name]} == expected[name], name


def reject_conflicts(q):
    identity = {key: q[key] for key in (
        "episode_id", "decision_time_abs_s", "forecast_sequence", "configuration_fingerprint")}
    for request in ({"action": "query"},
                    {"action": "execute", "decision": "WAIT", "query_id": q["query_id"]}):
        for key, mismatch, wrong_type in (
            ("episode_id", q["episode_id"] + "-other", None),
            ("decision_time_abs_s", q["decision_time_abs_s"] + .05, str(q["decision_time_abs_s"])),
            ("forecast_sequence", q["forecast_sequence"] + 1, float(q["forecast_sequence"])),
            ("configuration_fingerprint", "0" * 64, False),
        ):
            for value, status in ((mismatch, "STALE_QUERY"), (wrong_type, "INVALID_INPUT")):
                rejected = call(dict(request, **dict(identity, **{key: value})))
                assert rejected["status"] == status, (request["action"], key, value, rejected["status"])
                assert call({"action": "query"}) == q
    assert call(dict(identity, action="query")) == q
    return identity


def main(check_conflicts):
    invalid = dict(init, aircraft=dict(init["aircraft"], quaternion_wxyz=[0, 0, 0, 0]))
    assert call(invalid)["status"] == "INVALID_INPUT"
    future = dict(init, forecast=dict(init["forecast"], available_at=1000.01))
    assert call(future)["status"] == "NOT_QUALIFIED"
    assert call(dict(init, forecast=dict(init["forecast"], source="REAL")))["status"] == "NOT_QUALIFIED"
    verify(call(init), "init")
    q = call({"action": "query"})
    verify(q, "initial_query")
    assert q == call({"action": "query"})
    assert q["wait_feasible"] and not q["commit_ready"]
    assert q["touchdown_window_abs_s"] is None
    assert q["nominal_touchdown_time_abs_s"] is None
    verify(call({"action":"execute", "decision":"COMMIT", "query_id":q["query_id"]}),
           "early_commit")
    assert call({"action":"query"}) == q
    t = q["decision_time_abs_s"] - init["epoch_origin_s"]
    a, f, p = init["scene"]["roll"]
    h, hf, hp = init["scene"]["heave"]
    roll, rate = a * math.sin(f*t+p), a*f*math.cos(f*t+p)
    x, y, _ = init["target_offset_deck_m"]
    for actual, expected in (
        (q["material"]["normal_ned"], [0., math.sin(roll), -math.cos(roll)]),
        (q["material"]["p_ned_m"], [x, -y*math.cos(roll), h*math.sin(hf*t+hp)-y*math.sin(roll)]),
        (q["material"]["v_ned_mps"], [0., y*math.sin(roll)*rate,
                                     h*hf*math.cos(hf*t+hp)-y*math.cos(roll)*rate])):
        assert max(abs(j-k) for j, k in zip(actual, expected)) < 1e-12
    alignment = json.loads(Path(__file__).with_name("material_at_epoch.json").read_text())
    assert alignment["sample_time_abs_s"] == q["decision_time_abs_s"]
    assert alignment["target_offset_deck_m"] == init["target_offset_deck_m"]
    for key, vector in alignment["expected_query_material"].items():
        assert max(abs(a-b) for a, b in zip(q["material"][key], vector)) < 1e-15
    command = {"action": "execute", "decision": "WAIT", "query_id": q["query_id"]}
    assert call(dict(command, query_id="incorrect"))["status"] == "STALE_QUERY"
    if check_conflicts:
        reject_conflicts(q)
    result = call(command)
    verify(result, "first_wait")
    assert result["actual_state"]["p_com_ned_m"] != init["aircraft"]["p_com_ned_m"]
    assert result["decision_time_abs_s"] == 1000.05
    assert result["mission_deadline_abs_s"] == init["mission_deadline_abs_s"]
    assert result["previous_control"] == init["previous_control"]["value"]
    verify(call(command), "stale_execute")
    assert result["next_query"] == call({"action": "query"})
    assert result["next_query"]["forecast_sequence"] == q["forecast_sequence"] + 1
    second_q = result["next_query"]
    verify(second_q, "query_after_wait")
    assert second_q["commit_ready"] and second_q["commit_feasible"]
    identity = reject_conflicts(second_q) if check_conflicts else {}
    second = call(dict(command, query_id=second_q["query_id"], **identity))
    assert second["status"] == "WAIT_ADVANCED"
    assert second["next_query"]["commit_ready"], "qualified external WAIT lost the existing confirmation"
    assert second["trace"][0]["kind"] == "WAIT_PRESERVED_CONFIRMATION"
    assert not second["trace"][0]["owner_terminal_eligible"]
    assert second["decision_time_abs_s"] == 1000.1
    assert second["previous_adopted_s"] == 1000.05
    assert second["mission_deadline_abs_s"] == init["mission_deadline_abs_s"]
    finite_wait(second["next_query"], command)
    return [{k: response[k] for k in ("actual_state", "previous_control", "previous_identity",
                                      "previous_adopted_s", "decision_time_abs_s")}
            for response in (result, second)]

def finite_wait(q, command):
    for tick in range(3, 11):
        assert q["wait_feasible"], (tick, q["wait_reason"])
        result = call(dict(command, query_id=q["query_id"]))
        assert result["decision_time_abs_s"] == 1000.0 + tick * .05
        assert result["mission_deadline_abs_s"] == init["mission_deadline_abs_s"]
        if tick < 10:
            assert result["status"] == "WAIT_ADVANCED"
            q = result["next_query"]
    assert result["status"] == "RECOVER", (result["status"], result.get("next_query", {}).get("status"))
    assert result["reason"] == "finite wait deadline"
    assert result["trace"][-1]["attempts"] == []
    assert result["trace"][-1]["time_s"] == result["decision_time_abs_s"]
    assert not result["trace"][-1]["owner_terminal_eligible"]
    assert "query_id" not in result
    assert "next_query" not in result
    check_terminal(result, command, q)


def check_terminal(result, command, active):
    assert call({"action": "query"}) == result
    assert call(dict(command, query_id=active["query_id"])) == result
    identity = {key: result[key] for key in (
        "episode_id", "decision_time_abs_s", "forecast_sequence", "configuration_fingerprint")}
    for request in ({"action": "query"}, dict(command, query_id=active["query_id"])):
        assert call(dict(request, **identity)) == result
        assert call(dict(request, **dict(identity,
                    decision_time_abs_s=active["decision_time_abs_s"])))["status"] == "STALE_QUERY"
    assert call({"action": "query"}) == result


def sampled_interval_gate():
    # Level, zero-rate hover leaves every foot at constant gap through a 5 ms sample.
    # The original bound subtracts (g + T/m) dt²/8 and its own 1e-10 m budget.
    dt = init["scene"]["plant_step_s"]
    budget = (9.81 + 14.715 / 1.5) * dt**2 / 8 + 1e-10
    for residual, feasible in ((5e-11, True), (-5e-11, False)):
        q = [1., 0., 0., 0.]
        scenario = dict(init,
            scene=dict(init["scene"], heave=[0., 0., 0.], roll=[0., 0., 0.]),
            aircraft=dict(init["aircraft"], p_com_ned_m=[.02, -.01, -(.227-.03+budget+residual)],
                          quaternion_wxyz=q, v_com_ned_mps=[0.] * 3, omega_body_frd_radps=[0.] * 3),
            previous_control=dict(init["previous_control"], value=[14.715, 0., 0., 0.]),
            reference=dict(init["reference"], quaternion_wxyz=q))
        requests = "\n".join(map(json.dumps, (scenario, {"action": "query"}))) + "\n"
        completed = subprocess.run([binary, library, digest], input=requests,
                                   text=True, capture_output=True, timeout=3, check=True)
        state, result = map(json.loads, completed.stdout.splitlines())
        assert state["status"] == "INITIALIZED"
        if feasible:
            assert result["status"] == "QUERY" and result["wait_feasible"], result
        else:
            assert result["status"] == "ABORT" and result["reason"] == "no safe supported action"
            assert result["decision_time_abs_s"] == init["decision_time_abs_s"]
            assert result["actual_state"] == scenario["aircraft"]
            assert not result["trace"] and "query_id" not in result



def boundary_probes():
    fractional = deepcopy(init)
    for record, keys in (
        (fractional, ("epoch_origin_s", "decision_time_abs_s",
                      "precontact_terminal_time_abs_s", "mission_deadline_abs_s")),
        (fractional["forecast"], ("issued_at", "available_at", "valid_from", "valid_to")),
        (fractional["previous_control"], ("adoption_time_abs_s",)),
        (fractional["reference"], ("sample_time_abs_s",)),
    ):
        for key in keys:
            record[key] = .08 + (record[key] - 1000.)
    failures = []
    for scenario, origin, limit in (
        (fractional, .08, 10),
        (dict(init, precontact_terminal_time_abs_s=1000.4), 1000., 8),
    ):
        with tempfile.TemporaryFile(mode="w+t") as stderr:
            with subprocess.Popen([binary, library, digest], stdin=subprocess.PIPE,
                                  stdout=subprocess.PIPE, stderr=stderr, text=True) as child:
                noise = []

                def probe(request):
                    child.stdin.write(json.dumps(request) + "\n")
                    child.stdin.flush()
                    for _ in range(16):
                        line = child.stdout.readline()
                        assert line, "missing boundary response"
                        try:
                            return json.loads(line)
                        except ValueError:
                            noise.append(line.rstrip())
                    raise AssertionError("too many non-JSON lines")

                initial = probe(scenario)
                query = {"action": "query"}
                if origin == .08 and initial["status"] == "UNSUPPORTED_TIMEBASE":
                    assert probe(query)["status"] == "INVALID_ACTION_OR_STATE"
                    assert probe(init)["status"] == "INITIALIZED"
                else:
                    assert initial["status"] == "INITIALIZED", initial
                    q = probe(query)
                    seen = [q]
                    for _ in range(12):
                        if q["status"] != "QUERY" or not q["wait_feasible"]:
                            break
                        reply = probe(dict(action="execute", decision="WAIT", query_id=q["query_id"]))
                        if "next_query" in reply:
                            assert reply["next_query"]["status"] == "QUERY"
                        q = reply.get("next_query", reply)
                        seen.append(q)
                    if (q["status"] not in ("ABORT", "RECOVER") or
                        q["decision_time_abs_s"] != origin + limit * .05 or
                        len(seen) != limit + 1 or probe(query) != q or
                        "actual_state" not in q or "query_id" in q):
                        failures.append(("unclosed boundary", origin, len(seen)-1,
                                         q["status"], q["decision_time_abs_s"]))
                    if origin == 1000. and digest.startswith("b73525a8"):
                        stderr.seek(0)
                        diagnostic = stderr.read()
                        if not any(q.get("candidate_raw_backend_status") == 4 and
                                   "non-success" in q["candidate_solver_failure"] and
                                   "non-success" in q["candidate_reason"] for q in seen):
                            failures.append("missing raw status and preview failure reason")
                        if "QP solver returned error status 3" not in diagnostic:
                            failures.append("missing backend diagnostic on stderr")
                child.stdin.close()
                assert child.wait(timeout=3) == 0
                noise.extend(child.stdout.read().splitlines())
                if noise:
                    failures.append(("stdout contamination", origin, noise))
    assert not failures, failures


boundary_probes()

sampled_interval_gate()

try:
    observed = main(check_conflicts=True)
finally:
    proc.stdin.close()
    assert proc.wait(timeout=3) == 0

proc = subprocess.Popen([binary, library, digest], stdin=subprocess.PIPE,
                        stdout=subprocess.PIPE, text=True)
try:
    assert main(check_conflicts=False) == observed, "rejected requests changed WAIT execution"
finally:
    proc.stdin.close()
    assert proc.wait(timeout=3) == 0
print("PASS invalid input, provenance, query, analytic material point, identity, token, WAIT, confirmation, finite WAIT, terminal identity, sampled interval, fractional epoch, fixed Tc expiry, JSONL stderr")

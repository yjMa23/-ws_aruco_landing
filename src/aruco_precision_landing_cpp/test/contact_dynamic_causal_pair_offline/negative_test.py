"""Mutations of registered input and small readback fixtures. No pair integration."""
import copy
import json
import subprocess

from readback import dwell_status, sample_status


def test(runner, valid):
    cases = [
        (("epoch_origin_s",), 1001, "TIMEBASE"),
        (("epoch",), 1, "TIMEBASE"),
        (("scene", "seed"), 1, "SCENE"),
        (("scene", "plant_step_s"), 0.006, "SCENE"),
        (("mission_deadline_abs_s",), 1002.05, "TIMEBASE"),
        (("schedule", 0, "old_id"), "stale", "ADOPTION"),
        (("schedule", 0, "sequence"), 21, "ADOPTION"),
        (("schedule", 0, "u", 1), 1.6, "COMMAND"),
        (("schedule", 0, "u", 1), 0.5, "COMMAND"),
        (("first_contact",), {"kind": "PREDICTED_ROOT"}, "INPUT_SCHEMA"),
    ]
    for path, value, reason in cases:
        bad = copy.deepcopy(valid)
        parent = bad
        for key in path[:-1]:
            parent = parent[key]
        parent[path[-1]] = value
        result = subprocess.run([runner, "check"], input=json.dumps(bad), text=True,
                                capture_output=True, timeout=5)
        assert result.returncode == 2 and reason in result.stderr, (path, result.stderr)
    assert dwell_status(None, 1002, 0, .1) == "NOT_OBSERVED"
    assert dwell_status(1001.8, 1002, .1, .1) == "OBSERVED"
    assert dwell_status(1001.8, 1002, 0, .1) == "NOT_MET"
    assert dwell_status(1001.8, 1002, .1, 1.) == "NOT_OBSERVED"
    sample = dict(fn_model_n=[0]*4, gap_m=[.001]*4, vn_mps=[.01]*4)
    assert sample_status(sample, False) == ((), False, False)
    assert sample_status(sample, True) == ((), True, True)
    sample["vn_mps"] = [-.01]*4
    assert sample_status(sample, True) == ((), True, False)
    print("PASS 10 input mutations and 7 dwell/support cases")

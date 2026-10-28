"""独立核验接触前实际命令与来源输入的因果轨迹；不授来源或着陆资格。"""
import argparse
import csv
import hashlib
import importlib.util
import json
import math
from pathlib import Path
import numpy as np

REFERENCE = Path(__file__).resolve().parents[1] / "contact_postcapture_offline/test_postcapture_reference.py"
_spec = importlib.util.spec_from_file_location("observed_static_independent_plant", REFERENCE)
ref = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ref)


def close(a, b, budget=2e-9):
    a, b = np.asarray(a, float), np.asarray(b, float)
    assert a.shape == b.shape and np.isfinite(a).all() and np.isfinite(b).all()
    error = float(np.max(np.abs(a - b)))
    assert error <= budget, (error, budget)
    return error


def require_diagnostic_prefix(result):
    assert result["zero_compute_delay_assumption"] is True
    assert result["qualified_command_adopted_count"] == 0
    assert result["diagnostic_command_applied_count"] == 0
    assert result["terminal_commands"] == 0 and result["consumer_chain_executed"] is False


def check_frame(frame, state, control, parameters, now):
    close(frame["request_model_time"], now, 1e-10)
    assert frame["return_model_time"] == frame["request_model_time"]
    wall = frame["compute_wallclock_s"]
    assert math.isfinite(wall) and wall >= 0.
    close(frame["plant_state"], state[:10])
    close(frame["actual_previous"], control, 0.)
    r = ref.rotation(state[6:10])
    arm = -parameters[8:11]
    close(frame["body_position"], state[:3] + r @ arm)
    close(frame["body_velocity"], state[3:6] + r @ np.cross(control[1:], arm))


def check_step(row, state, control, previous, parameters, now, adoption, cache_time):
    assert row["ok"] and not row["failure"]
    assert not row["pre_contacted"] and not row["next_contacted"] and not row["first"]
    close(row["a"], now, 1e-10)
    dt = row["b"] - row["a"]
    assert 0. < dt <= .001 + 1e-12
    assert row["adoption"] == adoption and row["cache_time"] == cache_time
    close(row["before_rate_adoption"], state)
    close(row["u"], control, 0.)
    close(row["old"], previous, 0.)
    adopted = state.copy()
    adopted[10:] = control[1:]
    close(row["x"], adopted)
    predicted = ref.free_step(adopted, control, parameters, dt)
    error = close(row["next"], predicted)
    return predicted, row["b"], error


def command_stages(events, initial, initial_previous, initial_adoption, initial_cache_time):
    """独立重建实际采用/保持历史；窗口和solver资格须另验。"""
    cache, previous = np.array(initial, float), np.array(initial_previous, float)
    adoption, cache_time, time, stage = initial_adoption, initial_cache_time, 1000., 0
    stages, adopted = {}, []
    for event in events:
        if event["kind"] == "ADOPT":
            close(event["time"], time, 1e-10)
            close(event["previous"], cache, 0.)
            assert event["sequence"] == adoption + 1
            new = np.asarray(event["u"], float)
            assert new.shape == (4,) and np.isfinite(new).all()
            assert 0. <= new[0] <= 30. and np.all(np.abs(new[1:]) <= 1.5)
            previous, cache = cache.copy(), new
            adoption, cache_time = event["sequence"], event["time"]
            adopted.append(event)
        elif event["kind"] == "ACTUAL_HOLD_BEGIN":
            assert event["stage"] == stage + 1
            close(event["time"], time, 1e-10)
            assert event["end"] >= time and event["adoption"] == adoption
            assert event["cache_time"] == cache_time
            close(event["u"], cache, 0.); close(event["previous"], previous, 0.)
            stage += 1
            stages[stage] = dict(a=time, b=event["end"], u=cache.copy(), old=previous.copy(),
                                 adoption=adoption, cache_time=cache_time)
        elif event["kind"] == "ACTUAL_HOLD_END":
            assert event["stage"] == stage and event["adoption"] == adoption
            assert stages[stage]["a"] <= event["time"] <= stages[stage]["b"] + 1e-10
            stages[stage]["b"] = time = event["time"]
            previous = cache.copy()
    return stages, adopted


def records(path):
    with path.open() as stream:
        for line in stream:
            yield json.loads(line)


def statistics(values):
    if not values:
        return dict(count=0, mean_ms=None, p95_ms=None, p99_ms=None, max_ms=None, miss_50ms=0)
    a = np.asarray(values, float) * 1000.
    assert np.isfinite(a).all() and np.all(a >= 0)
    return dict(count=len(a), mean_ms=float(a.mean()), p95_ms=float(np.quantile(a, .95)),
                p99_ms=float(np.quantile(a, .99)), max_ms=float(a.max()),
                miss_50ms=int(np.sum(a > 50.)))


def nmpc_statistics(case, events, result):
    """事件与原请求/结果导出共同证明未到达；存在调用证据时不推断求解次数或延迟。"""
    request_files = list(case.glob("method_3_scene_0_tick_*_request.json"))
    result_files = list(case.glob("method_3_scene_0_tick_*_result.json"))
    related_events = sum(
        event["kind"] in ("PLAN", "RECEIPT", "DISPATCH", "BODY_REQUEST_ACCEPTED") or
        (event["kind"] == "ADOPT" and event.get("producer") == "TERMINAL") or
        (event["kind"] == "CONTROL_PERIOD" and event.get("terminal", False))
        for event in events)
    evidence = dict(request_file_count=len(request_files), result_file_count=len(result_files),
                    related_event_count=related_events)
    if (request_files or result_files or related_events or result.get("plan_count", 0) != 0 or
            result.get("terminal_commands", 0) != 0):
        return dict(status="REQUIRES_REQUEST_RESULT_READER", count=None, mean_ms=None,
                    p95_ms=None, p99_ms=None, max_ms=None, miss_50ms=None, **evidence)
    return dict(status="NOT_REACHED", **statistics([]), **evidence)


def evaluate(case):
    result = json.loads((case / "runner_result.json").read_text())
    executed = result.get("consumer_chain_executed", False)
    if not executed:
        require_diagnostic_prefix(result)
    else:
        assert result["zero_compute_delay_assumption"] is True
        assert result["qualified_command_adopted_count"] == 0
    name = "method_3_scene_0"
    data = json.loads((case / (name + "_contact_input.json")).read_text())
    summary = json.loads((case / (name + "_contact_summary.json")).read_text())
    state = np.asarray(data["initial"], float)
    control = np.asarray(data["initial_control"], float)
    previous = np.asarray(data["initial_previous"], float)
    parameters = np.asarray(data["physical"], float)
    close(state[:3], [.04, -.025, -5.], 0.)
    close(control, [14.715, 0., 0., 0.], 0.)
    assert data["time_origin"] == 1000. and data["motion"]["mode"] == 0
    assert summary["capture_Tc"] < 0 and summary["first_contact"] < 0
    events = list(records(case / (name + "_events.jsonl")))
    stages, adopted = command_stages(events, control, previous,
                                      data["initial_adoption"], data["initial_cache_time"])
    assert len(adopted) == result["diagnostic_command_applied_count"]
    rows = iter(records(case / (name + "_contact_steps.jsonl")))
    pending = next(rows, None)
    now, count, max_error, frame_count = 1000., 0, 0., 0
    source_cost = []

    def advance(row, state, now):
        held = stages[row["hold_stage"]]
        assert held["a"] - 1e-10 <= row["a"] < row["b"] <= held["b"] + 1e-10
        return check_step(row, state, held["u"], held["old"], parameters, now,
                          held["adoption"], held["cache_time"])

    for frame in records(case / "source_frames.jsonl"):
        sample_time = frame["request_model_time"]
        assert frame["tick"] == frame_count
        close(sample_time, 1000. + .05 * frame_count, 1e-10)
        while pending is not None and pending["b"] <= sample_time + 1e-10:
            state, now, error = advance(pending, state, now)
            count += 1
            max_error = max(max_error, error)
            pending = next(rows, None)
        frame_control = control
        for adoption in adopted:
            if adoption["time"] < sample_time - 1e-10:
                frame_control = adoption["u"]
        check_frame(frame, state, frame_control, parameters, now)
        source_cost.append(frame["compute_wallclock_s"])
        frame_count += 1
    while pending is not None:
        state, now, error = advance(pending, state, now)
        count += 1
        max_error = max(max_error, error)
        pending = next(rows, None)
    assert frame_count == result["source_request_count"]
    assert count == summary["actual_steps"]
    close(now, summary["end_time"], 1e-10)
    close(now, result["model_time"], 1e-10)
    close(state, summary["final"])
    assert not summary["settled"] and not summary["continuous_dwell_qualified"]
    timing_rows = list(records(case / "source_timing.jsonl"))
    assert len(timing_rows) == frame_count
    for index, timing_row in enumerate(timing_rows):
        assert timing_row["tick"] == index
        close(timing_row["model_time"], 1000. + .05 * index, 1e-10)
        close(timing_row["step_wallclock_s"], source_cost[index], 0.)
        assert timing_row["complete_source_wallclock_s"] >= timing_row["step_wallclock_s"]
    source_cost = [r["complete_source_wallclock_s"] for r in timing_rows]
    whole_cost = []
    timing = case / (name + "_contact_cycle_timing.csv")
    if timing.exists():
        with timing.open() as stream:
            whole_cost = [float(r["whole_s"]) for r in csv.DictReader(stream)]
    return dict(
        causal_prefix_replay_pass=True, scope="PRECONTACT_ACTUAL_COMMAND_PREFIX_ONLY" if executed else "PRECONSUMER_DIAGNOSTIC_PREFIX_ONLY",
        model_time_begin=1000., model_time_end=now, frames=frame_count, plant_steps=count,
        maximum_independent_state_error=max_error, source_mathematics_independently_verified=None,
        offline_static_diagnostic_complete=True, offline_static_functional_pass=False,
        strict_timing_run_complete=False, static_realtime_gate_pass=None,
        capture_pass=False, first_contact_window_pass=False, continuous_dwell_pass=False,
        source=statistics(source_cost), nmpc=nmpc_statistics(case, events, result),
        whole=statistics(whole_cost),
        diagnostic_command_applied_count=len(adopted), qualified_command_adopted_count=0,
        first_blocker=result["first_blocker"], full_offline_goal_pass=False,
        independent_plant_sha256=hashlib.sha256(REFERENCE.read_bytes()).hexdigest(),
        reader_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--case", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    result = evaluate(args.case)
    with args.output.open("x") as stream:
        json.dump(result, stream, indent=2)
        stream.write("\n")
    print(json.dumps(result))


if __name__ == "__main__":
    main()

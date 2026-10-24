"""Observation, send, native receive/work and complete parent publication clocks."""
import math


def need(ok, reason):
    if not ok:
        raise ValueError(reason)


def integer(x):
    need(type(x) is int and 0 <= x < 2**63, 'CLOCK_INTEGER'); return x


def clock_sample(start, frame, received_complete_ns):
    need(type(frame['id']) is int and start['id'] == frame['id'], 'FRAME_ID')
    for key in ('scheduled_ns', 'send_start_ns', 'receive_ns'):
        need(integer(start[key]) == integer(frame[key]), 'UNCHANGED_CLOCK')
    scheduled, sent, received, completed, published = [integer(x) for x in (frame['scheduled_ns'], frame['send_start_ns'], frame['receive_ns'], frame['completed_ns'], received_complete_ns)]
    need(scheduled <= sent <= received <= completed <= published, 'CAUSAL_CLOCK_ORDER')
    need(type(frame['native_work_miss']) is bool and frame['native_work_miss'] == (completed-scheduled > 50_000_000), 'NATIVE_DEADLINE_FLAG')
    need(all(frame[k] is False for k in ('source_gate_pass', 'adoptable', 'full_offline_goal_pass')) and type(frame['H_s']) is int and frame['H_s'] == 0, 'NO_SOURCE_OR_ADOPTION')
    need(type(frame['slice_steps']) is int and frame['slice_steps'] >= 0 and type(frame['active_init_ns']) is int and type(frame['max_step_ns']) is int and 0 <= frame['max_step_ns'] <= frame['active_init_ns'] <= completed-received, 'STEP_TIMES')
    return dict(id=frame['id'], observation_to_publication_ns=published-scheduled, send_to_publication_ns=published-sent,
                observation_miss=published-scheduled > 50_000_000, send_miss=published-sent > 50_000_000,
                all_initialization_and_slow_samples_retained=True)

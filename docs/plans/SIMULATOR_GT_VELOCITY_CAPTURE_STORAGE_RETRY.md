# Simulator GT Velocity Capture Storage Recovery / Retry Plan

## Trigger

The first formal clean-commit `combined seed1` GT-velocity capture from implementation commit `d4cdf8a` did not reach qualification because rosbag aborted with:

```text
rosbag2_storage_plugins::SqliteException
SQLite error (13): database or disk is full
```

At diagnosis time `/home` had about `2.7 MB` free (`100%` used), while `/tmp` had about `69 GB` free. The failed partial capture occupied about `4.8 GB` under `results/simulator_gt_velocity_capture_20260903`.

This is infrastructure failure, not a GT contract PASS/FAIL.

## Frozen recovery action

1. Preserve the failed run provenance in docs/log summary, but do not score its partial Bag.
2. Remove only the newly generated failed partial capture directory `results/simulator_gt_velocity_capture_20260903` after this plan is committed.
3. Do not delete historical project evidence or unrelated user files.
4. Retry the exact same formal command parameters and frozen gates, changing only output storage to `/tmp/simulator_gt_velocity_capture_20260903_retry` where sufficient free space exists.
5. Keep `--require-clean-git`, implementation commit, scenario, seed, controller settings, camera-debug flag, GT-velocity flag, duration and all evaluation thresholds unchanged.
6. The retry is the only authorized infrastructure retry for this stage.

## Qualification boundary

- If the retry completes, validate the single `combined_s1` episode with the already committed native-GT validator.
- A validator exit code 2 with a complete JSON result is a valid NOT_SUPPORTED result, not infrastructure failure.
- Do not access rigid held-out regardless of design result.
- Do not tune 100 Hz plugin rate, frame identifiers, 30 ms derivative span, coverage, accuracy, or safety gates after the retry.

## Safety

No production source switch, no Landing Window change, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.

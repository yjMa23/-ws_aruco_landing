# Causal Multi-Frame Board-Orientation Held-Out Capture Infrastructure Recovery

## 1. Purpose

The source-complete held-out qualification plan authorizes one formal usable capture and explicitly permits a separately documented retry only when an infrastructure failure occurs before a usable Bag exists.

The first formal command at Git commit `54f360c` exited before launching the episode because the runner detected a pre-existing PX4/Gazebo/landing process:

```text
RuntimeError: refusing to start while matching PX4/Gazebo/landing processes exist
```

Post-failure inspection confirmed:

```text
formal output root                         absent
formal episode directory                   absent
Bag                                        absent
pre-existing PX4 process group             PGID 199975
PX4 model                                  gz_x500_mono_cam_down
PX4 process elapsed time at inspection      about 10 min
interactive parent zsh                     PID 199862 (must not be terminated)
```

Therefore this failure is classified as:

```text
SOURCE_COMPLETE_HELDOUT_CAPTURE_INFRASTRUCTURE_FAILED
```

It did not create a usable acquisition and does not consume the one-usable-Bag scientific budget.

## 2. Recovery scope

Before any retry:

1. Terminate only the stale PX4 process group `199975`; do not terminate its interactive zsh parent.
2. Verify no matching PX4/Gazebo/landing/ros2-bag process remains.
3. Verify the frozen formal output root is still absent.
4. Verify Git is clean.
5. Re-run the frozen command with `--dry-run`.

No experiment, estimator, evaluator, threshold, scenario, seed, controller, safety, or recording parameter may change.

## 3. Single retry authorization

If and only if all recovery preconditions pass, run exactly one retry of the frozen formal command from:

`CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_CAPTURE_QUALIFICATION.md`

with output root:

```text
/var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902
```

If this retry creates a usable Bag, no further acquisition is authorized regardless of qualification outcome.

If it again fails before a usable Bag exists, stop formal acquisition work and classify the stage as infrastructure blocked until a new separately committed recovery plan exists.

## 4. Safety boundary

Recovery must not enable relative descent, final descent, terminal contact, `NAV_LAND`, automatic Disarm, fixed-lag control authority, or any new control path. This remains a safe-altitude shadow capture only.

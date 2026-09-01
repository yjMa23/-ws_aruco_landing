# Raw Visual Matrix Runner Camera-Debug Pass-Through

## Result

`run_deck_motion_shadow_experiments.py` now exposes the existing `start_sitl.sh --record-camera-debug` switch without changing detector, estimator, controller, Safety/Planar evaluation, scenario, seed, or tracking behavior.

The runner records `record_camera_debug` in per-episode and aggregate manifests. `start_command()` appends `--record-camera-debug` exactly once only when requested.

Regression:

```text
test_deck_motion_shadow.py = 51/51 PASS
combined/rigid seed1 dry-run = PASS
```

Dry-run confirmed both commands retain:

```text
marine
PREDICTION_INFORMED_REFERENCE_MPC
7.0 m rendezvous altitude
ideal GNSS
fixed-lag control authority disabled for the formal raw-visual capture
velocity_ff_gain=0.25
prediction_reference_lookahead=0.45 s
--record-camera-debug
```

No SITL was run in this implementation step. Full workspace regression=`515 tests, 0 errors, 0 failures, 0 skipped`; `git diff --check=PASS`. The next allowed action is the pre-registered clean-commit combined/rigid seed1 raw-visual safe-altitude capture.

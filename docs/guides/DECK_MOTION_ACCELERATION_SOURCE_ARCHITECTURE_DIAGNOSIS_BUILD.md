# DeckMotionEstimator Acceleration Source Architecture Diagnosis Build & Validation

## 1. Allowed code changes

Only diagnostic/read-only changes are allowed:

1. add two const diagnostic accessors to `DeckMotionEstimator` for underlying KF acceleration and fitted acceleration;
2. extend `deck_motion_estimator_replay` with a new diagnostic record type carrying fit-valid/KF/fitted/selected acceleration;
3. extend Python replay parser/scorer or add a dedicated scorer;
4. add unit/replay regression tests.

No node control path, ROS topic, YAML parameter, state-machine or MPC behavior may change.

## 2. Replay contract

The new replay diagnostic record must be emitted at the same production event/query point as the existing replay prediction output. Existing output fields and parsers must remain backward compatible.

Suggested record semantic:

```text
ACCEL_SOURCE <index> <fit_valid> <kf_ax> <kf_ay> <kf_az> <fit_ax> <fit_ay> <fit_az> <selected_ax> <selected_ay> <selected_az>
```

The selected acceleration must remain exactly equal to existing replay prediction acceleration.

## 3. Tests

Required C++/Python tests:

- diagnostic getters return finite internal values after initialization/update;
- calling getters does not alter `estimate()`/`predict()` results;
- when fit is valid, selected acceleration remains fitted acceleration;
- replay existing prediction exactness remains unchanged;
- new parser rejects malformed diagnostic field counts/nonfinite values;
- production F0 baseline and full-future cohort exact reproduction.

## 4. Offline scorer

Planned scorer:

```text
scripts/diagnose_deck_motion_acceleration_source_architecture.py
```

It may read Ground Truth only after replay output is generated. It must not feed truth back to replay.

## 5. Completion gate

```text
git diff --check PASS
relevant unit/replay tests PASS
full colcon build/test PASS
docs synced
stage committed with clean tree
```

Negative architecture diagnosis is a valid completion and must not be rescued by parameter changes in the same stage.

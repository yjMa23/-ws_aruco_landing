# DeckMotionEstimator KF Acceleration Temporal Error Structure Diagnosis Build & Validation

## 1. Allowed implementation

Only add a Python offline scorer and regression tests. Reuse the committed read-only `ACCEL_SOURCE` replay query. No C++ production change is required.

Planned scorer:

```text
scripts/diagnose_deck_motion_kf_acceleration_temporal_error_structure.py
```

## 2. Frozen inputs

Exactly:

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

The scorer must fail closed for any other episode set.

## 3. Frozen lag grid

```text
0.00, 0.05, 0.10, 0.15, 0.20, 0.25, 0.30 s
```

No interpolation parameter search. For each K0 query sample, pair GT at `query_time-lag` by the existing physical-truth time interpolation/helper semantics. Missing GT pairs are exclusions and must be reported.

## 4. Required outputs

Per episode:

- strict replay equivalence;
- full-future cohort exactness;
- zero-lag K0 RMSE exact reproduction;
- per-lag count/RMSE/P95;
- best lag and best/zero RMSE ratio;
- zero/best-lag direction cosine summary;
- source/truth norm ratio summary;
- N/E signed bias;
- diagnostic scalar gain and before/after gain RMSE;
- frozen classification.

## 5. Tests

Regression tests must cover:

- lag grid exact contents;
- synthetic delayed signal selects the expected lag;
- scalar gain recovery on a synthetic attenuated signal;
- cosine handling near zero norm;
- frozen classification thresholds and mixed/provenance cases;
- invalid episode set rejection.

## 6. Completion gate

```text
python regression PASS
git diff --check PASS
formal two-episode diagnosis complete
full colcon build/test PASS
docs synced
stage committed with clean tree
```

A negative result is valid completion. Do not rescue it by adding another lag grid, gain family, filter, seed or parameter in the same stage.
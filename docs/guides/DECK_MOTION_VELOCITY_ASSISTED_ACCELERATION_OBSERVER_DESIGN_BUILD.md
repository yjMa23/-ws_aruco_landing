# DeckMotion Velocity-Assisted Acceleration Observer Build & Validation

## 1. Allowed C++ diagnostics

Add const/read-only accessors only:

```text
fitted_translation_velocity_ned_mps_for_diagnostics()
fitted_translation_velocity_variance_ned_mps2_for_diagnostics()
```

The variance accessor returns only the diagonal of the fitted velocity covariance block. These accessors must not change `estimate()/predict()` or source selection.

Extend replay with a new independent record:

```text
KINEMATIC_SOURCE <index>
```

Suggested output semantic:

```text
K <index> <valid> <sample_time> <fit_valid>
  <fit_vn> <fit_ve> <fit_vd>
  <var_vn> <var_ve> <var_vd>
```

Existing `P/C/G/A` formats must remain unchanged.

## 2. Offline observer

Implement VA0 in Python as a deterministic two-axis `[v,a]` Kalman observer using the equations in the reference document. Inputs are only replay `K` records, existing `A` K0 records, recorded sample times and controller config values.

No scipy optimizer or parameter fitting is allowed.

## 3. Required regression tests

C++:

- getters return finite values after fit-valid update;
- velocity variance diagonal is nonnegative;
- calling getters does not alter estimate/prediction;
- existing source selection remains exact.

Python:

- constant acceleration synthetic sequence converges correctly;
- Q construction matches white-jerk formula;
- velocity measurement update changes acceleration only through covariance coupling;
- malformed/nonfinite `K` record fails closed;
- fixed lag-grid scoring reuses frozen grid;
- promotion/mixed/provenance classification thresholds are exact.

## 4. Formal inputs

Exactly:

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

No seed2/3 in design stage.

## 5. Completion gate

```text
git diff --check PASS
relevant unit tests PASS
formal VA0 design diagnosis complete
full workspace build/test PASS
docs synced
stage committed with clean tree
```

Negative or mixed design results are valid completion and must not be rescued by Q/R scale, fit window, initialization or threshold tuning in the same stage.
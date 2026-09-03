# Causal VehicleOdometry Linear-Velocity Extrapolator Design and Qualification Plan

## Goal

Design the smallest runtime-only causal camera linear-velocity estimator that can close the remaining corrected-oracle source error without changing visual flow, angular rate, attitude, PnP geometry, or the instantaneous deck-velocity solver.

The predecessor stage froze:

```text
CORRECTED_CAMERA_LINEAR_RECORDED_RUNTIME_SOURCES_LIMITED
```

with corrected source scoring:

```text
VO0  source RMSE/P95 = 0.0830023430 / 0.1289937064 m/s
VLP0 source RMSE/P95 = 0.0831923968 / 0.1271278009 m/s
```

and measured-KLT deck branches:

```text
VO0  RMSE/P95/worst = 0.1057151098 / 0.2099790035 / 0.1240035651 m/s
VLP0 RMSE/P95/worst = 0.1059762974 / 0.2099790035 / 0.1236516596 m/s
```

The corrected physical linear-only positive control remains:

```text
L0 RMSE/P95/worst = 0.0631551324 / 0.1349026817 / 0.0701861566 m/s
lag               = 0 s
```

The current VehicleOdometry source is causal but held latest-prior at the image time; source-age P95 is approximately `13.9 ms`. The highest-value minimal hypothesis is therefore **short-history causal velocity extrapolation to the current image timestamp**, not a new sensor source.

## Frozen data and safety boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag. No rigid held-out access. No production implementation or parameter change in this stage.

Ground Truth is used only for offline post-hoc scoring after candidates have been constructed causally.

## Runtime inputs

Use only the existing recorded causal VehicleOdometry stream already consumed by B0:

```text
/fmu/out/vehicle_odometry
```

Per released sample use only:

```text
mapped sample_time_s
receipt/effective release ordering
velocity_ned_mps
rotation_ned_body
angular_velocity_body_frd_radps
reset_counter
quality/frame validity already enforced by existing loader
```

No Ground Truth, deck state, ArUco result, detector/KLT residual, evaluator score, or future VehicleOdometry record may enter candidate construction.

## Causal release contract

For image current time `t_I` and image receipt `r_I`, eligible odometry records satisfy both:

```text
release_ns <= r_I
sample_time_s <= t_I
```

The latest eligible record is `k=0`, with sample time `t_0` and body velocity `v_0`.

All history records must also be released by `r_I`, have sample time `<=t_0`, remain within the same reset counter, and be strictly time ordered.

No interpolation or regression may consume a sample newer than `t_I`.

## Candidate family

### H0 — predecessor hold baseline

```text
v_B,H0(t_I) = v_0
```

Camera linear velocity remains the current production formulation:

```text
v_C,H0^N = v_B,H0^N + R_NB,0 (omega_0 x r_BC^B)
```

with:

```text
r_BC^B = [0, 0, +0.14] m
```

H0 must exact replay VO0.

### E3 — latest-three-sample linear velocity extrapolator

Take the latest `N=3` eligible samples from the same reset segment and fit each NED velocity component to:

```text
v_j(t) = beta0_j + beta1_j * (t - t_0)
```

using ordinary least squares over the three sample timestamps.

Evaluate at current image time:

```text
v_B,E3(t_I) = beta0 + beta1 * (t_I - t_0)
```

### E5 — latest-five-sample linear velocity extrapolator

Same formulation with:

```text
N = 5
```

### E9 — latest-nine-sample linear velocity extrapolator

Same formulation with:

```text
N = 9
```

These three fixed history lengths are frozen before formal scoring. No coefficient/window tuning occurs after seeing corrected-oracle results.

## Estimator validity gates

For E3/E5/E9 candidate construction:

```text
history count exactly N
same reset_counter for all history samples
strictly increasing sample times
history span > 0
latest source age >= 0
latest source age <= 0.020 s
all velocities finite
least-squares rank = 2 per axis-equivalent shared design matrix
condition number <= 100
```

If a candidate is invalid for an origin, that candidate produces no estimate for that origin; no fallback is counted as candidate success during qualification.

The production implementation, if later authorized, may define a safe fallback in a separate implementation plan.

## Camera point construction

This stage changes only body linear velocity extrapolation. Camera angular/attitude inputs remain exactly those of the latest B0 VehicleOdometry record:

```text
v_C,EN^N = v_B,EN^N + R_NB,0 (omega_0 x r_BC^B)
```

where `EN` is one of `E3/E5/E9`.

This intentionally isolates body-linear timestamp prediction from angular or attitude changes already shown non-dominant.

## Corrected physical scoring reference

Use the authoritative corrected physical camera point velocity:

```text
v_C,GT^N = v_O^N + R_NB (omega_B x r_OC^B)
r_OC^B = [0, 0, -0.10] m
```

at the current image time.

## Frozen source-quality gates

For each candidate:

```text
coverage >= 99%
horizontal source RMSE <= 0.08 m/s
horizontal source P95  <= 0.15 m/s
future-use count = 0
latest source age P95 <= 0.020 s
reset/rank/condition/nonfinite failure reported explicitly
```

## Frozen measured-KLT deck gates

Inject only candidate camera linear velocity into the same B0 measured-KLT branch while keeping:

```text
runtime camera angular rate
runtime rotation_ned_camera
measured KLT previous/current endpoints
runtime PnP current metric geometry
runtime PnP Board origin
same instantaneous solver
```

A design candidate is eligible for later held-out planning only if:

```text
coverage >= 99%
RMSE <= 0.10 m/s
P95 <= 0.20 m/s
worst 5-block RMSE <= 0.12 m/s
best |lag| <= 0.05 s
future-use count = 0
construction/solve failures = 0
```

## Selection rule

Candidate selection is frozen before scoring:

1. discard any candidate failing source-quality or deck-velocity absolute gates;
2. among remaining candidates choose the lowest corrected source RMSE;
3. tie within `1e-6 m/s` chooses the smaller history length;
4. report but do not require the old `0.80 / 0.02 m/s` material gate versus H0, because the predecessor is already only `0.003 m/s` outside the absolute source gate and the purpose here is absolute design qualification, not causal attribution.

A selected candidate still cannot enter production or held-out until a separate plan is committed.

## Provenance replay

Before interpretation require:

```text
origin count = 982
H0 source RMSE/P95 = 0.08300234304730598 / 0.12899370635300483 m/s
H0 deck RMSE/P95/worst/lag = 0.10571510980393603 / 0.20997900353908514 / 0.12400356513940498 / -0.05
L0 corrected positive control = 0.06315513244815396 / 0.13490268169644953 / 0.07018615656882701 m/s, lag=0
corrected native reference-point qualification = PASS
```

Failure classification:

```text
CAUSAL_LINEAR_EXTRAPOLATOR_PROVENANCE_MISMATCH
```

## Classification precedence

1. provenance or positive control fails:

```text
CAUSAL_LINEAR_EXTRAPOLATOR_PROVENANCE_MISMATCH
```

2. at least one E3/E5/E9 candidate passes both absolute source and deck gates:

```text
CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_DESIGN_SUPPORTED
```

with `selected_candidate` set by the frozen rule.

3. one or more candidates improve source RMSE over H0 but none pass both absolute gates:

```text
CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_PARTIAL_IMPROVEMENT
```

4. no candidate improves H0 source RMSE:

```text
CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_NOT_SUPPORTED
```

No held-out access occurs in this stage.

## Test-first implementation

1. Commit this plan before any candidate scoring.
2. Add tests first for:
   - causal history selection and future-record rejection;
   - reset-segment isolation;
   - exact constant-acceleration extrapolation on synthetic velocity histories;
   - rank/condition/staleness rejection;
   - selection rule and classification precedence.
3. Preserve initial module-missing failure.
4. Reuse the existing VehicleOdometry loader/time mapper and B0 branch solver; do not create a second ROS timestamp mapper.
5. Run one formal design scoring invocation on `combined_s1` for H0/E3/E5/E9/L0.
6. Do not access rigid held-out regardless of outcome.
7. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
8. Run targeted regressions, fresh full workspace build/test, and `git diff --check`.
9. Commit completed stage and verify a clean worktree.

## Decision boundary after this stage

- If an estimator qualifies, save/commit a separate rigid held-out qualification plan before any held-out read or production implementation.
- If all extrapolators fail, next diagnose the residual runtime linear source error using only pre-registered causal alternatives such as same-stream smoothing/fusion; do not reopen KLT/angular/attitude or tune on held-out.

## Safety boundary

No Ground Truth in production, no held-out, no new SITL/Bag, no KLT/ArUco/PnP tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.

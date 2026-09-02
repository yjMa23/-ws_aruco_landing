# Causal Multi-Frame Raw-Image Board-Orientation Estimator Design Qualification Plan

## 1. Goal

The frozen diagnosis chain now states:

```text
VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT
RAW_BOARD_ORIENTATION_HISTORICAL_SAMPLE_ERROR_DOMINANT
HISTORICAL_RAW_BOARD_ORIENTATION_FRAMEWISE_DIFFERENTIAL_ERROR_DOMINANT
FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_NOT_SUPPORTED
```

Therefore the next admissible design is not another scalar quality threshold. It is a minimal causal multi-frame orientation estimator that directly averages/constrains the historical raw corner evidence in image space.

This stage asks one question:

> With one fixed causal model and no parameter search, can raw multi-frame corner reprojection produce a materially better historical Board-orientation sequence, and does that sequence materially recover the frozen VI0 historical camera-relative-rotation source?

If not, this exact endpoint-anchored constant-rate orientation-bundle route closes.

## 2. Frozen evidence and promotion order

Design episode only at first:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Held-out episode exists but is forbidden until the complete design gate passes:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No seed2/3 run, no new SITL Bag, no parameter sweep.

Promotion order:

```text
combined_s1 design
  -> complete design gate PASS
     -> rigid_body_motion_s1 held-out qualification
        -> held-out gate PASS
           -> later downstream CA/readiness plan may be authorized
```

Failure at any level stops the route. Held-out is not used to rescue design.

## 3. Fixed estimator structure

Use existing production-style raw corner frames from `load_corner_frames(...)`.

Freeze:

```text
history interval W = 0.15 s
current endpoint Board orientation = raw current PnP endpoint orientation
per-frame translation = raw same-frame PnP camera-relative translation
historical camera absolute rotation = production/P0 camera rotation already stored in CornerFrame
state = one constant deck angular velocity omega_NED in R^3
loss = linear least squares
initial omega = [0,0,0]
no robust loss
no frame weights
no quality thresholds
```

For an origin at `t_k`, define raw current deck orientation in local NED:

```text
R_ND,k = R_NC,k * R_CD,k^raw
```

For a historical frame `t_i <= t_k`:

```text
tau_i = t_i - t_k <= 0
R_ND,i(omega) = Exp(omega_NED * tau_i) * R_ND,k
R_CD,i(omega) = R_NC,i^T * R_ND,i(omega)
```

Keep the raw PnP camera-relative translation `p_CD,i^raw` fixed and project the known Board object points:

```text
X_C = R_CD,i(omega) * X_D + p_CD,i^raw
u_hat = project(K_i, dist_i, X_C)
```

Minimize all raw corner residuals in the causal window:

```text
omega* = argmin_omega sum_i sum_j ||u_ij - u_hat_ij(omega)||^2
```

Current-frame reprojection is allowed in the residual but has no orientation-state leverage because `tau_k=0`; it is retained only for common residual accounting.

The estimator output is the model-consistent visual Board orientation sequence `R_CD,i(omega*)` with the current endpoint kept exactly equal to the raw current Board orientation.

## 4. Why this is distinct from previous failed routes

This is not the previous joint 12-state constant-twist solver:

- no current position correction;
- no linear velocity state;
- no angular pose correction at the endpoint;
- no per-axis acceleration state;
- no window search;
- only 3 unknowns (`omega_NED`).

This is not VI0:

- VI0 fits constant deck rate to already-estimated per-frame PnP orientations;
- this candidate fits the same low-order angular model directly to all raw corner pixels before per-frame orientation noise is accepted as measurement truth.

This is not a G2 algebraic reconstruction:

- G2 is not used inside the orientation bundle optimizer;
- the optimizer uses production/P0 camera rotations plus raw corners;
- G2 is used only afterward in the unchanged VI0 reconstruction/scoring layer.

Therefore any recovery beyond B0 is not algebraically forced to equal G2.

## 5. Runtime/GT separation

The complete candidate orientation windows must be generated before physical Ground Truth is loaded.

Candidate generation may use only:

- raw image-derived object/image corners;
- camera intrinsics/distortion;
- raw current PnP endpoint orientation;
- raw per-frame PnP camera-relative translations;
- production/P0 camera rotation history;
- sample times;
- fixed static config.

Ground Truth is used only after candidate generation to score:

1. historical Board-orientation physical error;
2. downstream reconstructed camera-relative-rotation physical error.

No GT-derived initialization, frame weight, residual weight, solver prior or branch selection is permitted.

## 6. Candidate invariants

For every accepted origin require:

```text
current raw Board endpoint orientation exact
sample times exact
camera matrices exact
camera distortion exact
object points exact
image points exact
raw camera-relative translation unchanged
production/P0 camera pose inputs unchanged
nonfinite output count = 0
```

Improper rotation, nonfinite projection, negative/invalid depth, insufficient evidence or optimizer failure fails that origin closed.

## 7. Design cohort and predecessor reproduction

Reuse the frozen VI0 runtime family on `combined_s1`:

```text
eligible runtime windows = 981
B0 / VI0 origins         = 977
query mapping            = 100%
```

Require exact predecessor reproduction within existing frozen tolerance:

```text
B0 pooled camera-relative RMSE  = 0.004232124566851986 rad
B0 oldest camera-relative RMSE  = 0.004061139059675878 rad
```

Also reproduce the historical raw Board-orientation target:

```text
historical occurrences          = 3907
raw Board orientation RMSE      = 0.004469753098627027 rad
raw Board orientation P95       = 0.007280286890194448 rad
```

Any reproduction mismatch stops before classification.

## 8. Design source-quality gate

Candidate coverage:

```text
accepted candidate origins / B0 origins >= 99%
```

Historical Board-orientation source gate on the same frozen historical occurrences:

```text
candidate Board orientation RMSE <= 0.75 * raw Board RMSE
candidate Board orientation P95  <= raw Board P95
```

This reuses the established `0.75×` material-recovery standard rather than selecting a new threshold.

## 9. Downstream VI0 recovery gate

For each accepted origin, pass the candidate visual-orientation sequence into the unchanged frozen VI0 branch builder with:

```text
same G2 relative camera motion
same W = 0.15 s
same single constant deck-rate OLS fit
same production current camera-attitude endpoint anchor
same non-attitude inputs
```

Require:

```text
candidate VI0 pooled camera-relative RMSE <= 0.75 * B0 pooled RMSE
candidate VI0 oldest camera-relative RMSE <= 0.75 * B0 oldest RMSE
candidate VI0 pooled P95                  <= B0 pooled P95
```

The design gate passes only if both the Board-orientation source gate and downstream VI0 recovery gate pass.

## 10. Chronological stability gate

To avoid a pooled-only rescue, split accepted design origins by origin time into five contiguous equal-count blocks.

For each block compute candidate/B0 pooled camera-relative RMSE ratio.

Require:

```text
5/5 blocks evaluable
worst block candidate/B0 RMSE ratio <= 0.90
```

This is intentionally weaker than the pooled `0.75×` material gate but requires the improvement direction to remain stable across the design episode. The `0.90` no-material-regression margin is frozen before running the candidate.

If this gate fails, the candidate is not promoted to held-out even when pooled metrics pass.

## 11. Held-out qualification

Only after complete design PASS, run the exact same fixed implementation on:

```text
results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

No parameters or tolerances may change.

Held-out gates are relative to the held-out raw/B0 baselines computed in that first and only authorized evaluation:

```text
candidate origin coverage >= 99%
Board orientation RMSE <= 0.75 * held-out raw Board RMSE
Board orientation P95 <= held-out raw Board P95
candidate VI0 pooled RMSE <= 0.75 * held-out B0 pooled RMSE
candidate VI0 oldest RMSE <= 0.75 * held-out B0 oldest RMSE
candidate VI0 pooled P95 <= held-out B0 pooled P95
5/5 chronological blocks evaluable
worst block candidate/B0 RMSE ratio <= 0.90
```

Held-out failure closes promotion. Do not return to design to tune after seeing held-out.

## 12. Frozen classification

```text
design provenance/reproduction failure
-> CAUSAL_MULTIFRAME_BOARD_ORIENTATION_PROVENANCE_MISMATCH

design source/VI0/stability gate failure
-> CAUSAL_MULTIFRAME_BOARD_ORIENTATION_DESIGN_NOT_SUPPORTED

design PASS, held-out not yet run
-> CAUSAL_MULTIFRAME_BOARD_ORIENTATION_DESIGN_SUPPORTED_FOR_HELDOUT

design PASS, held-out FAIL
-> CAUSAL_MULTIFRAME_BOARD_ORIENTATION_HELDOUT_NOT_SUPPORTED

design PASS, held-out PASS
-> CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SUPPORTED_FOR_DOWNSTREAM_CA_QUALIFICATION
```

## 13. Stop rule

This stage does not:

- modify production detector/PnP;
- switch production camera attitude/history;
- run the downstream CA endpoint solver;
- change TargetStateEstimator or DeckMotionEstimator;
- change Landing Window/state machine;
- enable relative/final descent or contact;
- use `NAV_LAND` or automatic Disarm;
- run seed2/3;
- tune W/loss/weights after results.

Even a held-out PASS only authorizes a separately planned downstream CA/readiness qualification.

## 14. Implementation landing

Add only the offline evaluator and tests:

```text
scripts/evaluate_causal_multiframe_board_orientation_estimator.py
src/aruco_precision_landing_cpp/test/test_causal_multiframe_board_orientation_estimator.py
```

Register the Python test in CMake.

Reuse existing helpers for:

- `load_corner_frames`;
- causal window collection;
- `camera_relative_init`;
- SO(3) exp/log/geodesic;
- raw/GT Board orientation factor construction;
- G2 relative camera motion;
- frozen VI0 fitted branch;
- branch invariant scoring.

Do not duplicate the raw Bag image reader or detector.

## 15. Required tests

At minimum cover:

1. endpoint orientation remains exact;
2. constant-rate synthetic corner sequence recovers known omega;
3. framewise orientation perturbation is reduced on synthetic multi-frame data;
4. fixed raw translations are unchanged;
5. no G2 dependency inside the orientation optimizer;
6. improper/nonfinite/negative-depth input fails closed;
7. insufficient frame/span evidence fails closed;
8. predecessor reproduction gate;
9. Board source material boundary;
10. VI0 material boundary;
11. five-block stability boundary;
12. design failure prevents held-out loader call;
13. held-out parameters equal design parameters;
14. no CA solver dependency;
15. no production/landing-control dependency.

## 16. Validation

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_causal_multiframe_board_orientation_estimator.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_causal_multiframe_board_orientation_estimator.py \
  results/runtime_attitude_source_capture_20260902/combined_s1

colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

Held-out command is forbidden unless the design conclusion explicitly authorizes held-out.

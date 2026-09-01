# Raw-Image Multi-Frame Planar Board Twist Theory

## 1. Coordinate chain

For each raw image sample at header time `t`, Planar Board PnP estimates deck pose in camera optical coordinates:

```text
p_C = R_C_D p_D + t_C_D
```

where `t_C_D` is the deck origin expressed in camera optical coordinates and `R_C_D` maps deck coordinates to camera optical coordinates.

The saved controller configuration defines the fixed camera pose in body FRD:

```text
T_B_C = (R_B_C, t_B_C)
```

and PX4 vehicle odometry supplies the body pose in local NED at image sample time:

```text
T_N_B(t)
```

The reconstructed deck pose in local NED is therefore:

```text
T_N_D(t) = T_N_B(t) T_B_C T_C_D(t)
```

with the same frame/extrinsic semantics as the production coordinate-transform path.

Ground Truth is not part of this transform.

## 2. Planar Board reconstruction equivalence

Marine far-board calibration is frozen to IDs `4/5/6/7`, each `0.50 m`, centered at deck coordinates `(±0.78, ±0.78, 0.002) m` with zero RPY.

For every detected board marker, its four metric corners are generated from the saved calibration. All valid visible marker corners are concatenated. At least two unique board markers are required.

Because OpenCV IPPE expects a zero-z solver plane, the common physical board plane `z=z_p` is shifted only inside the solver:

```text
p'_D = p_D - [0, 0, z_p]^T
```

`solvePnPGeneric(..., SOLVEPNP_IPPE)` returns plane-pose candidates. Candidate translation is transformed back to the physical deck origin before scoring.

A candidate is legal only when:

```text
all values finite
all board object points have positive camera depth
deck normal faces the camera
reprojection RMSE <= 5 px
```

If a causal previous accepted pose exists, candidate score is the production-style soft continuity score:

```text
score = reprojection_rmse
      + 0.5 * ||t - t_prev||
      + 0.25 * rotation_distance(R_prev, R)
```

The lowest legal score is selected. `solvePnPRefineLM` then refines the selected pose using the same image/object points; refinement is accepted only if it remains physically legal, stays within the 5 px hard gate, and does not worsen reprojection RMSE beyond numerical tolerance. Otherwise the legal IPPE pose is retained.

This previous-pose dependency is causal: only already accepted earlier raw-image samples may affect the current selection.

## 3. Sample-time vehicle pose

PX4 vehicle odometry is a higher-rate runtime state stream. For image time `t_i`, body position is linearly interpolated between the bracketing valid odometry samples, while attitude is interpolated by normalized shortest-path quaternion interpolation consistent with the existing project replay semantics.

No endpoint sample later than the image time may be treated as a measurement available earlier than its timestamp; interpolation is an offline reconstruction of sample-time state from the recorded runtime stream, not a production latency claim.

If valid bracketing state is unavailable, the raw visual sample is excluded from candidate generation rather than filled from Ground Truth.

## 4. Causal local-linear velocity

Let accepted reconstructed deck-origin positions be:

```text
(t_j, p_j^N), j <= k
```

For a fixed trailing window `W`, retain only samples satisfying:

```text
t_k - W <= t_j <= t_k
```

and require at least three samples spanning at least `0.06 s`.

Define relative time:

```text
tau_j = t_j - t_k <= 0
```

For each position component, solve ordinary least squares:

```text
min_(a,v) sum_j [p_j - (a + v tau_j)]^2
```

The closed-form slope is the deck velocity estimate at the current origin:

```text
v = sum_j (tau_j - tau_bar)(p_j - p_bar)
    / sum_j (tau_j - tau_bar)^2
```

This source uses no future data. The four frozen window candidates are `0.08/0.12/0.16/0.20 s`.

## 5. Optional angular-velocity diagnostic

For diagnostic reporting only, let the current reconstructed deck orientation be `R_k`. For each earlier pose in the same trailing window compute the relative rotation:

```text
Delta R_j = R_k^T R_j
phi_j = Log(Delta R_j)
```

A causal least-squares slope of `phi_j` against `tau_j` gives a local angular-rate diagnostic. Its exact sign/frame must be stated in the evaluator output. It is not a promotion gate and cannot rescue horizontal velocity.

## 6. Scoring semantics

The candidate source is generated to completion before any Ground Truth value is read for scoring.

Ground Truth deck velocity is interpolated to candidate header time only in the scoring pass. Horizontal vector error is:

```text
e_v(t) = ||v_candidate,NE(t) - v_GT,NE(t)||_2
```

Report vector RMSE and P95.

Temporal lag uses the fixed nonnegative lag grid:

```text
L = {0.00,0.05,0.10,0.15,0.20,0.25,0.30} s
```

For lag `ell`, score candidate value at `t` against Ground Truth at `t-ell` (equivalently ask how much past physical velocity best matches the current estimate). The best lag minimizes horizontal vector RMSE on the fixed valid overlap. A positive best lag therefore indicates estimator delay.

## 7. Evaluation cohort and coverage

Coverage denominator is the set of raw-image origins for which:

- camera_info is contract-valid;
- sample-time vehicle odometry interpolation is available;
- at least two far-board markers are detected and yield a legal Planar Board pose;
- Ground Truth exists only for later scoring at the necessary lag-grid times.

Within that eligible reconstructed-pose cohort, velocity coverage is:

```text
velocity origins satisfying min-sample/min-span requirements
----------------------------------------------------------
eligible reconstructed-pose origins
```

Startup samples before sufficient history are therefore visible in coverage rather than silently removed.

## 8. Promotion meaning

A PASS means only that this runtime-observable raw-image source is sufficiently accurate/timely to justify a **separate offline CA-observation qualification**.

It does not authorize:

- replacing the production detector/estimator source;
- entering the Landing Window hard gate;
- changing MPC/state-machine behavior;
- dynamic descent/contact.

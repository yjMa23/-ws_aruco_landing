# Pose-Derived Physical Camera Linear-Velocity Oracle Architecture Plan

## Goal

Establish and qualify a high-coverage **offline-only physical current camera-linear-velocity oracle** from the recorded UAV Ground Truth pose sequence in `combined_s1`.

This stage does not score or promote VehicleOdometry, VehicleLocalPosition, or any production source. Its only question is whether recorded physical pose evidence can support a trustworthy current-time camera linear-velocity truth signal on the frozen visual-origin cohort.

## Motivation

The causal current-image linear-velocity source audit froze:

```text
CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT
```

because `/simulation/uav/ground_truth_pose` records valid pose at about 50 Hz but all Odometry linear/angular twist fields are zero. The next admissible step is therefore to derive physical camera velocity from pose itself under a pre-registered derivative contract, rather than using the invalid twist fields.

## Frozen input boundary

Read only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
/simulation/uav/ground_truth_pose
existing frozen camera extrinsic
existing frozen visual-origin timestamps
```

Reserved rigid held-out is forbidden.

Ground Truth remains offline evaluation evidence only and must never enter runtime candidate generation, production source selection, Landing Window, state machine, or control.

## Frozen coordinate construction

For each GT UAV pose sample:

1. convert Gazebo world ENU body-FLU pose to local NED body-FRD using the already validated project conversion;
2. compose the frozen camera extrinsic `T_BC`;
3. retain the resulting physical camera position `p_C^N(t)`.

The oracle derives camera linear velocity directly from `p_C^N(t)`. It does **not** use the recorded zero twist fields and does not require a separate GT angular-rate estimate for lever-arm correction, because camera position already includes the lever arm geometrically.

## Frozen derivative estimator

At each query time `t_q` use exactly the nearest **five** GT camera-position samples subject to:

```text
at least 2 samples strictly before t_q
at least 2 samples strictly after t_q
all five finite and strictly time ordered
full 5-sample support span <= 0.100 s
max |t_i - t_q| <= 0.060 s
```

Fit each NED camera-position axis independently with the unregularized quadratic model centered at the query:

```text
p(t_i) = a0 + a1 * tau_i + a2 * tau_i^2
tau_i = t_i - t_q
```

The current-time physical camera velocity is:

```text
v_C^N(t_q) = [a1_N, a1_E, a1_D]
```

No derivative window, polynomial order, weights, smoothing constant, gain, bias, or time offset may be changed after `combined_s1` is scored.

## Frozen comparison sanity estimator

For every query with a valid quadratic derivative, independently construct the nearest bracketing GT camera-position chord:

```text
v_chord = (p_C^N(t_hi) - p_C^N(t_lo)) / (t_hi - t_lo)
```

with:

```text
t_lo <= t_q <= t_hi
0 < t_hi - t_lo <= 0.025 s
```

This chord is not the promoted oracle; it is only an independent local first-derivative sanity reference.

## Frozen oracle qualification gates

On the committed visual-origin cohort (`983` origins), require all:

```text
quadratic oracle coverage                 >= 99%
finite velocity coverage                  = 100% of produced candidates
future/held-out/production use            = 0
5-sample support span P95                  <= 0.090 s
5-sample support span max                  <= 0.100 s
quadratic fit position residual P95        <= 0.005 m
quadratic fit position residual max        <= 0.015 m
quadratic-vs-chord horizontal RMSE         <= 0.10 m/s
quadratic-vs-chord horizontal P95          <= 0.20 m/s
quadratic-vs-chord common coverage         >= 95%
5 chronological blocks evaluable          = 5/5
worst block quadratic-vs-chord RMSE        <= 0.12 m/s
```

The chord common-coverage gate is intentionally lower than oracle coverage because it uses a stricter 25 ms two-sided bracket.

## Decision rules

If every mandatory gate passes, freeze:

```text
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_SUPPORTED
```

This only authorizes a **separate** runtime-source scoring plan on the design Bag. It does not authorize held-out access or production use.

If any mandatory gate fails, freeze:

```text
POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED
```

and stop before comparing VehicleOdometry/VLP accuracy. A new GT velocity capture contract would then be the next admissible direction.

## Anti-tuning / safety rules

Do not:

- inspect VehicleOdometry/VLP accuracy before the oracle sequence and gates are frozen;
- change 5-point quadratic order/support after scoring;
- choose a better derivative window from `combined_s1`;
- use recorded zero GT twist as truth;
- access rigid held-out;
- change production code/config;
- run new SITL in this stage;
- enable dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

## Stage sequence

1. Save and commit this plan.
2. Write exact theory/build/reference/result architecture docs and commit them.
3. Save and commit a separate implementation/qualification plan.
4. Test-first implement the offline oracle evaluator.
5. Qualify only `combined_s1` against the frozen gates.
6. Sync docs, run targeted/full regression, commit and verify clean status.

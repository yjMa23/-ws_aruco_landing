# TargetStateEstimator Joint Fixed-Lag Innovation State Reconstruction

## 1. Problem

The current Landing Window residual false-opens have been classified as:

```text
COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR
```

Both residual horizontal-position and relative-speed failures are dominated by the estimated deck state rather than the PX4 UAV state, while estimator update timing, marker freshness and fixed-lag history availability remain nominal.

This document defines an **offline-only, causal state reconstruction candidate**. It does not replace the production TargetStateEstimator and does not change Landing Window thresholds.

## 2. Production estimator model

The production estimator is a 6-state constant-velocity Kalman filter:

```text
x = [p_N, p_E, p_D, v_N, v_E, v_D]^T
```

with position-only measurement:

```text
z_k = p_marker,k
```

and prediction:

```text
p_k^- = p_{k-1}^+ + v_{k-1}^+ * dt
v_k^- = v_{k-1}^+
```

The existing provenance topic stores, for every update event:

```text
sequence
receipt_time
sample_time
measurement position
status
estimate_valid
posterior position
posterior velocity
```

The existing offline `TargetEstimatorReplay` reproduces the production baseline exactly on the PRIMARY Bag (`937` records, status mismatch `0`, posterior max errors at floating-point roundoff), so the pre-update prediction is reconstructible without future data.

## 3. Causal position innovation

For every estimator event that reaches a valid `kUpdated` posterior, reconstruct the production pre-update predicted horizontal position and define:

```text
nu_p,k = z_xy,k - p_xy,k^-
```

Units: metres.

The innovation is committed to candidate history only after the corresponding production estimator update has completed. Runtime causality therefore follows the same receipt/availability contract already frozen for the fixed-lag velocity reconstruction.

Events that initialize/reinitialize, are rejected, have sequence gaps, non-monotonic sample time or nonfinite values break/reset the active history segment.

## 4. Position fixed-lag features

Reuse the already validated fixed-lag geometry:

```text
history window = 0.40 s
recent boundary = 0.20 s
```

At control query `t`:

```text
P_recent(t) = sum nu_p,j, 0.00 <= age_j <= 0.20 s
P_old(t)    = sum nu_p,j, 0.20 < age_j < 0.40 s
```

Exact boundary semantics match the existing fixed-lag implementation:

```text
oldest boundary open
0.20 s boundary belongs to recent
```

The latest event must be causal, committed and fresh under the existing `0.20 s` latest-event gate, and a full continuous `0.40 s` history must exist.

## 5. Frozen position reconstruction family

Only one shared, zero-intercept, no-cross-axis model is eligible:

```text
delta_p_recon = w_p_recent * P_recent + w_p_old * P_old
p_deck,recon  = p_deck,production + delta_p_recon
p_rel,recon   = p_rel,production  + delta_p_recon
```

The same two scalar coefficients are used for North and East. There is:

- no intercept;
- no N/E cross mixing;
- no per-scenario coefficient;
- no online fitting;
- no Ground Truth runtime input.

## 6. Velocity channel is not redesigned

Velocity uses the already frozen reconstruction exactly as-is:

```text
history = 0.40 s
w_v_recent = 1.0841008128249028
w_v_old    = -0.24123558180605872
```

No velocity coefficient is refit in this stage.

The joint candidate relative state is therefore:

```text
x_rel,recon = [p_rel,recon, v_rel,recon]
```

where position and velocity corrections come from different causal innovation observables but share the same production estimator event stream and age structure.

## 7. Coefficient identification

Position coefficients may be identified **only** on:

```text
combined_s1
rigid_body_motion_s1
```

from the frozen 2026-08-31 formal data.

At eligible design control samples the offline target is:

```text
r_p(t) = p_deck,GT(t) - p_deck,production(t)
```

Ground Truth is allowed only as this offline design target and later scoring truth.

Pooled N/E zero-intercept OLS:

```text
argmin_w sum || [P_recent, P_old] w - r_p ||^2
```

Identifiability gate:

```text
rank(X) = 2
kappa_2(X) <= 1e4
all coefficients finite
```

If this gate fails, the family is not identifiable and no candidate is promoted.

## 8. Frozen evaluation cohorts

### Design only

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
```

### Historical held-out dynamic

```text
combined_s2
combined_s3
rigid_body_motion_s2
rigid_body_motion_s3
```

### Independent challenge

```text
PRIMARY NEW rigid baseline
static_s1_shadow
rollpitch_s1_shadow
```

No challenge/held-out sample may enter coefficient fitting.

## 9. Safety semantics

The candidate is evaluated as a **state reconstruction**, not a veto-only guard. Offline Landing Window replay may therefore both add and remove target-channel rejects. For that reason promotion requires explicit Ground-Truth false-open gates and true-safe false-reject gates.

Non-horizontal existing online reject bits remain recorded and unchanged.

The frozen production thresholds remain:

```text
horizontal error enter = 0.15 m
relative speed enter = 0.15 m/s
Reactive Window dwell = 1.00 s
```

## 10. Failure semantics

Candidate invalidity never fabricates corrected state. Offline scoring records candidate unavailability. A later runtime shadow, if ever authorized, must fail closed to the unmodified production estimator state and may not write production state.

## 11. Prohibited shortcuts

This family explicitly does **not** include:

- TargetKF process-noise tuning;
- measurement-noise tuning;
- constant-acceleration KF;
- quadratic position-history velocity fitting;
- direct visual velocity fitting;
- GNSS fusion;
- threshold changes;
- scenario/seed-specific coefficients;
- future horizontal velocity/acceleration;
- Ground Truth runtime correction.

Those routes are either already rejected or outside the current evidence boundary.

## 12. Promotion meaning

A PASS authorizes only a separately planned, default-off estimator-state reconstruction shadow. It does not authorize replacing the production TargetStateEstimator, changing Landing Window decisions, command authority, dynamic descent or contact.

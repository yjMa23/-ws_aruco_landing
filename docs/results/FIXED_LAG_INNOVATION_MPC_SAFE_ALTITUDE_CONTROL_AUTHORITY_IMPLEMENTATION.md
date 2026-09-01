# Fixed-Lag Innovation MPC Safe-Altitude Control-Authority Implementation

## 1. Frozen status

Implementation status:

```text
FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_IMPLEMENTED_PENDING_CLOSED_LOOP_DESIGN_AB
```

This result freezes implementation evidence only. It is not closed-loop evidence and does not authorize dynamic descent/contact.

## 2. Implemented runtime boundary

The active candidate is default-off:

```text
fixed_lag_innovation_mpc_control_authority.enabled = false
```

It is accepted only with the frozen safe-altitude configuration:

```text
environment = marine
tracking.mode = PREDICTION_INFORMED_REFERENCE_MPC
prediction_informed_reference.shadow_only = false
rendezvous_altitude_m >= 7.0
relative descent = disabled
final descent = disabled
terminal contact control/rehearsal = disabled
NAV_LAND / automatic landing = disabled
```

The startup wrapper exposes:

```text
--enable-fixed-lag-innovation-mpc-control-authority
```

and rejects incompatible modes before SITL starts.

## 3. Control-path implementation

Each non-terminal Relative-MPC cycle still solves the production MPC first. When the candidate is enabled, the existing frozen fixed-lag reconstruction and independent Relative-MPC solver are reused.

Only the candidate MPC current horizontal relative-velocity state is replaced:

```text
v_rel,candidate = v_rel,production + delta_v_fixed_lag
```

Position state, prediction-informed reference, deck velocity, deck acceleration disturbance, QP weights, horizon and all acceleration constraints remain the production values.

The candidate solver's `previous_control_xy` is the previous acceleration command actually selected by the production control path. This preserves the physical slew contract across baseline/candidate transitions rather than propagating a private shadow command history.

The candidate is allowed to replace the production acceleration only when all of the following are true:

```text
production MPC solve success and finite
fixed-lag reconstruction valid
candidate MPC solve success and finite
|candidate acceleration| <= 1.5 m/s^2 per axis
|candidate - previous actual command| <= 0.25 m/s^2 per axis
```

Otherwise the same-cycle production MPC result remains selected. Invalid/stale/incomplete reconstruction never becomes zero velocity, NaN control or a held candidate command.

## 4. Safety separation

The Landing Window continues to construct horizontal error and relative speed only from the production `TargetStateEstimator` estimate and PX4 UAV state. No fixed-lag reconstructed velocity is passed into:

```text
LandingWindow
PredictiveLandingWindow
state-machine transition logic
descent reference
touchdown/contact logic
```

Ground Truth and future horizontal twist are absent from the runtime candidate data flow.

## 5. Telemetry and evaluator

New runtime topics:

```text
/landing/fixed_lag_innovation_mpc_control_authority/replay_provenance/control
/landing/fixed_lag_innovation_mpc_control_authority/status
```

The fixed 27-field numeric provenance records candidate availability, production/candidate relative velocity, previous actual acceleration, production/candidate solves, command-contract validity, whether candidate authority was actually selected, and the selected acceleration.

Offline contract evaluator:

```bash
python3 scripts/evaluate_fixed_lag_innovation_mpc_control_authority.py <bag>
```

It is Ground-Truth free and checks finite schema, monotonic sequence, reconstruction/selection semantics, acceleration and slew contracts, and absence of terminal-phase authority.

The formal experiment runner now supports:

```text
--enable-fixed-lag-innovation-mpc-control-authority
--episode-suffix baseline|shadow|control
```

so clean-commit A0/A1 evidence can be generated without ad-hoc commands.

## 6. Verification

Static/runtime-free contract test:

```text
19/19 PASS
```

Full workspace verification:

```text
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose

491 tests, 0 errors, 0 failures, 0 skipped
```

`git diff --check` also passes.

## 7. What is not yet proven

No new active-controller SITL Bag is part of this implementation result. Therefore the following remain unknown:

```text
closed-loop physical tracking benefit
formal GT-counterfactual readiness improvement
online false-open behavior under active candidate control
held-out seed support
static/rollpitch closed-loop regression
```

These must be established on a clean implementation commit using the pre-registered design A/B before any held-out expansion.

## 8. Next gate

Run exactly:

```text
combined seed1: baseline A0 + control A1
rigid_body_motion seed1: baseline A0 + control A1
```

at approximately 5 m deck-relative safe altitude. Apply Gate B from
`docs/plans/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY.md` without coefficient, threshold, seed or scenario tuning.

Dynamic descent/contact, `NAV_LAND` and automatic Disarm remain locked.

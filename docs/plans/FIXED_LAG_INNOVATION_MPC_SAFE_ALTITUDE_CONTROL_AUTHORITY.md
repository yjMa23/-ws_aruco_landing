# Fixed-Lag Innovation MPC Safe-Altitude Control-Authority Plan

## 1. Goal

Test the strongest remaining positive fixed-lag evidence where it is actually supported: **as a Relative-MPC control-state correction at safe altitude**, not as a Landing Window hard-threshold state.

The previous safety-confidence expansion has frozen:

```text
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED
```

so this stage must not add a confidence threshold, guard, dwell or classifier around reconstructed velocity for Landing Window authorization.

The separate positive evidence that remains valid is:

```text
fixed-lag velocity state accuracy improves on held-out dynamic Bags
sequential oracle current-relative-velocity history has command leverage
receipt-time reconstruction compatibility PASS
same-input production/shadow isolation PASS
shadow Relative-MPC solve is finite and contract-valid
```

The next question is therefore:

> If the frozen fixed-lag reconstructed relative velocity is allowed to drive only the horizontal Relative-MPC command at approximately 5 m safe altitude, does the real closed-loop physical tracking/readiness improve enough to justify keeping this controller candidate?

## 2. Non-goals

This stage does **not**:

- modify Landing Window thresholds or dwell;
- use reconstructed velocity as a Landing Window hard-threshold state;
- select a confidence feature/threshold;
- enable relative descent, final descent, touchdown or contact;
- enable `NAV_LAND` or automatic Disarm;
- authorize dynamic descent even if tracking improves;
- change future horizontal velocity/acceleration production authorization;
- tune the frozen fixed-lag coefficients by seed or scenario.

## 3. Frozen candidate

Reconstruction remains exactly:

```text
history window = 0.40 s
recent boundary = 0.20 s
w_recent = 1.0841008128249028
w_old = -0.24123558180605872
latest accepted event age <= 0.20 s
continuous history required
```

Only the current horizontal relative-velocity state passed to the candidate Relative MPC may be replaced by the frozen reconstruction. Position/reference/deck-acceleration inputs, MPC weights, acceleration limits and increment limits remain the strongest frozen production values:

```text
tracking mode baseline = PREDICTION_INFORMED_REFERENCE_MPC
prediction-informed lookahead = 0.45 s
velocity_feedforward_gain = 0.25
relative_mpc.velocity_state_weight_scale = 1.0
relative_mpc.maximum_acceleration_mps2 = 1.5
relative_mpc.maximum_acceleration_increment_mps2 = 0.25
relative_mpc.acceleration_feedforward_scale = 1.0
relative_mpc.use_deck_acceleration_disturbance = true
```

No Ground Truth, simulator phase or future horizontal twist may enter the candidate command path.

## 4. Required theory/build documentation before code

Before modifying production C++/YAML/launch, write and freeze:

1. a theory/interface document defining the active fixed-lag MPC candidate, its causal history semantics, valid/invalid behavior, coordinate frame and exact separation from Landing Window safety;
2. a build/validation document defining module landing points, runtime parameter/mode, startup interlocks, tests, telemetry and the exact SITL matrix below.

Implementation is prohibited until those documents exist in the repository.

## 5. Runtime safety interlocks

Any control-authority switch must default to `false` and fail startup unless all of the following are true:

```text
SITL confirmed
tracking mode is the frozen prediction-informed Relative MPC family
relative descent disabled
final descent disabled
touchdown/contact automation disabled
NAV_LAND disabled
automatic Disarm disabled
safe-altitude target >= about 5 m
```

Invalid/stale/incomplete reconstruction must fail closed to the already-verified baseline Relative-MPC input, never to zero/NaN and never to an unconstrained command.

The active candidate must preserve the existing acceleration and increment contracts exactly.

## 6. Implementation gate

Minimum implementation only:

- reuse the existing ROS-free fixed-lag history/reconstruction helper;
- expose one explicit default-off safe-altitude control-authority mode/parameter;
- route only the candidate Relative-MPC horizontal acceleration command to production when the interlock is satisfied;
- keep Landing Window/state-machine inputs byte-for-byte on the production estimator path;
- publish provenance showing candidate active/fallback reason and reconstructed-vs-production relative velocity;
- add unit tests for default-off identity, interlock rejection, stale/invalid fallback, finite command and acceleration/increment contracts.

Do not create a parallel estimator architecture or new learned component.

## 7. Closed-loop SITL matrix

Use new clean-commit runs. Do not reuse old closed-loop bags as if they were active-controller evidence.

### 7.1 Design smoke

Fixed scenarios/seeds:

```text
combined seed1
rigid_body_motion seed1
```

For each, run:

```text
A0 = frozen PREDICTION_INFORMED_REFERENCE_MPC baseline
A1 = fixed-lag innovation MPC control-authority candidate
```

Both remain at safe altitude with all descent/contact paths disabled.

### 7.2 Promotion to held-out seeds

Only if both design A1 runs pass hard safety/contract gates and at least one design scenario shows meaningful physical-readiness improvement, run the pre-registered held-out matrix:

```text
combined seed2 / seed3
rigid_body_motion seed2 / seed3
```

No parameter or coefficient may change between seed1 and held-out runs.

### 7.3 Static/rollpitch regression

If dynamic held-out evidence is positive, run safe-altitude:

```text
static seed1
rollpitch seed1
```

with baseline/candidate A/B to check no material regression.

## 8. Metrics

Use the existing formal evaluators and frozen semantics.

Primary physical metrics:

- formal GT counterfactual readiness longest continuous duration;
- GT horizontal envelope longest duration;
- horizontal tracking RMSE/P95;
- relative horizontal speed RMSE/P95;
- fraction of time inside `0.15 m / 0.15 m/s` physical envelope;
- online Landing Window open/false-open diagnostics, without granting descent authority.

Controller safety/real-time metrics:

- Relative-MPC solve mean/P95/max;
- solver failure/fallback/nonfinite count;
- acceleration saturation ratio;
- increment-limit violation count;
- command/state-machine contract violations;
- Ground Truth/future-horizontal-twist runtime usage count, required `0`.

## 9. Pre-registered promotion gates

### Gate A — implementation safety

Required before any SITL interpretation:

```text
default-off production identity = PASS
startup interlocks = PASS
invalid/stale fallback = PASS
finite command = PASS
acceleration/increment contract violations = 0
Ground Truth runtime leakage = 0
future horizontal twist runtime usage = 0
```

### Gate B — design closed-loop value

Across `combined_s1 + rigid_s1`:

```text
Safety/Planar = PASS
solver/nonfinite/deadline safety regression = 0
no material static altitude/geofence regression
formal GT readiness improves in >=1/2 design scenarios
neither design scenario readiness decreases by >0.10 s
relative-speed RMSE does not regress by >10% in either design scenario
```

To justify held-out expansion, at least one design scenario must either:

```text
reach formal GT readiness >=1.00 s
```

or improve its longest formal GT readiness by at least:

```text
+0.25 s
```

without violating the other gates.

### Gate C — held-out support

For the four held-out dynamic runs, require:

```text
3/4 or more candidate episodes improve formal GT readiness
0/4 episodes regress by >0.10 s
at least 2/4 candidate episodes reach >=1.00 s formal GT readiness
aggregate relative-speed RMSE improves
solver/nonfinite/command-contract regression = 0
```

Failure stops this control-authority route. Do not rescue it with coefficient/threshold tuning.

## 10. Descent remains separately locked

Even Gate C PASS only supports the controller candidate at safe altitude. Dynamic descent requires a later separately saved and committed safety plan satisfying the existing Dynamic Landing Readiness Closure gate, including:

```text
reproducible true readiness >=1.00 s
online Landing Window has GT-valid opens
false-open transition count = 0
static / rollpitch no material regression
```

The fixed-lag reconstructed velocity remains prohibited from direct Landing Window hard-threshold use unless a future independent method is separately qualified.

## 11. Stage completion

```text
theory/build docs frozen before implementation
implementation/tests complete
clean-commit SITL evidence complete or stopped at first failed frozen gate
SYSTEM_OVERVIEW / NEXT / DATA_PROVENANCE / README / package README / OPERATIONS synchronized
full workspace regression PASS
git diff --check PASS
stage result committed
working tree clean
```

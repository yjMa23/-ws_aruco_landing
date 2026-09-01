# DeckMotion Fixed-Lag/OOS GNSS Velocity CA Qualification Theory

## 1. State and measurements

DeckMotion horizontal translation uses the 9-state CA model:

```text
x = [p_N,p_E,p_D,v_N,v_E,v_D,a_N,a_E,a_D]^T
```

Position event at time `t_p` uses the existing ArUco relative-position measurement and production UAV-origin compensation semantics. GNSS velocity event at header/sample time `t_g` observes:

```text
z_g = [v_N,v_E]^T
H_g[:,3:5] = I_2
R_g = 0.10^2 I_2
```

Velocity covariance update uses Joseph form.

## 2. Causal OOS rule

A GNSS record has sample time `t_g^s` and release event `t_g^b` on bag-time ordering. For current visual event k at bag time `t_k^b`, only records satisfying:

```text
t_g^b <= t_k^b
```

may enter the replay. This preserves causality.

Once released, the measurement is inserted at its historical header sample time `t_g^s`; the estimator is then replayed forward using only position/GNSS events that were already available by current event k.

Thus OOS correction does not pretend the sensor arrived earlier. It changes only where the already-arrived information is applied in estimator history.

## 3. Event ordering

At a single current event k, construct:

```text
E_k = all visual position events up to k
    U all GNSS velocity events released by k
```

Sort by:

```text
(sample_time, modality_order)
```

with modality order:

```text
position = 0
velocity = 1
```

so equal-time position is applied before velocity, matching the fixed convention used by historical OOS diagnosis.

Position events retain their frozen production acceptance status. Rejected position events do not become accepted because of OOS replay.

## 4. Origin compensation

The CA position state is deck-uav relative position while v/a describe deck motion. Therefore each accepted position transition still applies the original UAV trapezoidal displacement compensation between consecutive accepted visual samples.

GNSS velocity events do not alter UAV-origin compensation and do not update vertical states.

## 5. Why replay from history

A delayed measurement update at historical time changes the posterior covariance/state used by all subsequent propagations. Applying the same value at current arrival time, as raw G0 did, cannot reproduce this effect and left `0.25–0.30 s` best lag.

For offline qualification, deterministic full replay from the episode start to each current formal query is the simplest correctness-first upper bound. Runtime ring-buffer optimization is explicitly outside this phase.

## 6. Causality and Ground Truth

Ground Truth is used only after candidate source generation for acceleration scoring and feasibility evaluation. Candidate construction uses only:

- recorded visual position/input provenance;
- recorded UAV velocity input;
- recorded raw GNSS velocity;
- GNSS header/sample time;
- GNSS bag release ordering;
- frozen parameters/statuses.

No future deck trajectory or GT value enters candidate generation.

## 7. Promotion gate

Two design episodes must simultaneously satisfy:

```text
candidate availability >= 95%
future source usage = 0
RMSE(candidate) <= 0.60 * RMSE(K0)
best lag <= 0.15 s
shared(candidate) >= 2 * shared(K0)
```

The purpose is acceleration/readiness information closure, not merely velocity P95 improvement.

## 8. Relation to historical fixed-lag GNSS fusion

Historical `analyze_delayed_gnss_velocity_fusion.py` replays a 6-state constant-velocity TargetStateEstimator and scores deck-velocity P95. This phase instead replays the 9-state DeckMotion CA model and scores acceleration lag/RMSE/shared-control feasibility. Therefore it is a distinct architecture question.

## 9. Safety boundary

PASS does not authorize production fusion. It only authorizes a separately documented default-off runtime OOS shadow with bounded buffer, fallback, causality telemetry and safe-altitude validation.

Dynamic descent/contact, Landing Window hard-threshold source changes, NAV_LAND and automatic Disarm remain forbidden.

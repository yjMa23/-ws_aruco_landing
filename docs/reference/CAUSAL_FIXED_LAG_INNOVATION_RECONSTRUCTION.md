# Causal Fixed-Lag Innovation Reconstruction

## 1. Purpose

The frozen Marine readiness evidence now brackets the useful correction magnitude without authorizing a production change:

1. the one-correction causal innovation lead is too weak (`0.002646 m/s` mean one-step true-speed reduction);
2. the unit-weight `0.40 s` accepted-innovation sum is too aggressive/noisy (`67.39%` improving, `15.22%` worsening, worst current-relative-velocity P95 ratio `1.1467`);
3. the physical current-relative-velocity oracle remains strongly effective (`91.30%` improving, `2.17%` worsening, `0.023729 m/s` mean reduction).

The remaining estimator-history question is therefore deliberately narrow: can the already-recorded causal accepted Kalman velocity corrections be combined by a **two-bin fixed-lag linear reconstruction**, with coefficients identified only on design episodes and frozen before held-out evaluation, to recover useful current deck-velocity timing without post-hoc parameter sweeps?

This document freezes the model, identification data split, equations, safety boundary and failure semantics before any evaluator implementation.

## 2. Scope and non-goals

This is an offline identification/replay experiment only. It does not modify or authorize:

- `TargetStateEstimator` production state or covariance;
- ROS topics, messages, parameters, YAML or launch files;
- B1 prediction-informed reference generation;
- Relative-MPC cost, constraints, horizon, acceleration or slew limits;
- Landing Window thresholds or dwell;
- Predictive Landing Window authority;
- dynamic descent, final descent, touchdown, `NAV_LAND`, or automatic Disarm.

The candidate is not a learned online estimator. Ground Truth is permitted only for **offline coefficient identification on the fixed design episodes** and offline scoring. A later production shadow, if ever authorized by a separate plan, would consume only frozen numeric coefficients plus causal online estimator innovations.

Forbidden runtime/candidate inputs remain:

```text
Gazebo deck Ground Truth
Gazebo UAV Ground Truth
evaluator outputs
scenario or seed identity
simulator phase
future horizontal deck velocity
future horizontal deck acceleration
future-position temporal derivative
held-out performance statistics
```

## 3. Coordinate, unit and time contract

Horizontal vectors use PX4 local NED:

```text
x = North
y = East
```

Units:

```text
velocity / velocity correction : m/s
time                           : s
```

The production current relative velocity is:

```text
v_rel,prod,k = v_deck,prod,k - v_uav,k
```

The reconstruction changes only the deck-velocity-derived current relative-velocity input used by the offline Relative-MPC replay.

Two clocks remain distinct:

- estimator payload sample time is used only for estimator monotonicity/reset semantics;
- rosbag message receipt time is used for cross-topic causality, innovation age and bin membership.

Bag epoch time and simulation-relative payload receipt time must never be mixed.

## 4. Causal innovation evidence

For each normally accepted `TargetStateEstimator` update, reuse the already-validated horizontal measurement-induced Kalman velocity correction:

```text
Δv_j = [Δv_N,j, Δv_E,j]^T
```

For a continuous normal-update segment, `Δv_j` is equivalent to the horizontal posterior velocity change caused by that accepted measurement update.

A control sample at rosbag receipt time `t_k` may use only events satisfying:

```text
t_j <= t_k
```

The latest event must be finite, `kUpdated`, estimate-valid and no older than `0.20 s`. Any initialize/reinitialize/reject, sequence discontinuity, non-monotonic estimator sample time, malformed event or non-finite required value breaks continuity. Baseline is used until a new complete `0.40 s` history exists.

## 5. Fixed two-bin feature definition

The total history length remains independently frozen at:

```text
W = 0.40 s
```

The existing `0.20 s` freshness boundary divides the complete history into exactly two age bins. The inherited history window is open on its oldest boundary:

```text
recent bin : 0.00 s <= age_j <= 0.20 s
old bin    : 0.20 s <  age_j <  0.40 s
age_j      = t_k - t_j
```

An event exactly `0.40 s` old is excluded, consistent with the existing `t_k - 0.40 s < t_j <= t_k` accepted-history contract. No other bin boundary is evaluated.

Define:

```text
S_recent,k = Σ Δv_j over the recent bin
S_old,k    = Σ Δv_j over the old bin
```

with both sums in local NED horizontal coordinates.

The candidate correction is:

```text
δv_recon,k = w_recent * S_recent,k + w_old * S_old,k
```

and the offline MPC-only current relative-velocity reconstruction is:

```text
v_rel,recon,k = v_rel,prod,k + δv_recon,k
```

The two coefficients are shared across North/East axes.

## 6. Why two shared coefficients and no intercept

The model intentionally has only two scalar degrees of freedom:

```text
w = [w_recent, w_old]^T
```

Using the same coefficients on North and East preserves horizontal rotation equivariance: rotating both innovation vectors rotates the reconstructed correction by the same amount without changing the model parameters.

There is no intercept. Therefore:

```text
S_recent = 0 and S_old = 0  =>  δv_recon = 0
```

so zero innovation evidence is exactly baseline identity. An intercept would create velocity correction without any causal measurement evidence and is therefore prohibited.

There is also no cross-axis mixing, polynomial term, nonlinear basis, per-scenario branch, per-seed branch, regularization coefficient, coefficient clipping or post-fit multiplier.

## 7. Frozen design / held-out split

The six existing dynamic Marine bags are partitioned before implementation as:

```text
design / identification:
  combined_s1
  rigid_body_motion_s1

held-out validation:
  combined_s2
  combined_s3
  rigid_body_motion_s2
  rigid_body_motion_s3
```

The split is fixed by seed index and must not change after seeing fitted coefficients or held-out metrics.

Only design episodes may influence `w_recent` and `w_old`. Held-out data may be used only after coefficient freeze for scoring and the pre-registered promotion decision.

## 8. Offline identification target

The linear fit estimates the missing **deck velocity**, not UAV velocity error and not the command outcome.

At each valid design control sample, define the offline target residual:

```text
r_k = v_deck,GT,k - v_deck,prod,k
```

Ground Truth appears here only because this is a simulation-only calibration/identification experiment. It is not a candidate runtime input.

For each sample, stack North and East as two scalar observations using shared coefficients:

```text
North row:
  x_N,k = [S_recent,N,k, S_old,N,k]
  y_N,k = r_N,k

East row:
  x_E,k = [S_recent,E,k, S_old,E,k]
  y_E,k = r_E,k
```

All valid WAIT/control samples from the two fixed design episodes are used. Long speed-break tails are **not** used to select coefficients; they remain evaluation cohorts.

Stacking all rows gives:

```text
y = X w + ε
```

where `X` has exactly two columns.

## 9. Ordinary least-squares solution

The only permitted identification method is unregularized ordinary least squares:

```text
w* = argmin_w ||X w - y||_2^2
```

For a full-rank design matrix:

```text
w* = (X^T X)^(-1) X^T y
```

The implementation should solve by a numerically stable SVD/least-squares routine rather than explicitly inverting `X^T X`, while remaining mathematically equivalent to OLS.

The fit must report:

```text
row count
rank(X)
singular values
κ2(X)
w_recent
w_old
design residual RMSE/P95
```

No held-out metric may be consulted before the two coefficients are frozen.

## 10. Numerical identifiability gate

Before held-out evaluation, the design fit must satisfy:

```text
all X/y values finite = PASS
row count > 2 = PASS
rank(X) = 2 = PASS
κ2(X) <= 1e4 = PASS
OLS coefficients finite = PASS
```

`κ2(X) <= 1e4` is a pre-registered numerical identifiability gate, not a performance tuning parameter.

If any condition fails, freeze:

```text
FIXED_LAG_INNOVATION_RECONSTRUCTION_NOT_IDENTIFIABLE
```

and stop. Do not add ridge regularization, change bins, change the data split, drop inconvenient samples or tune a singular-value threshold to rescue the model.

## 11. Candidate runtime semantics for offline replay

Once `w_recent` and `w_old` are fitted on design episodes, they become immutable for the remainder of the evaluator run.

At every design or held-out control sample:

1. reconstruct the same causal accepted-event history using rosbag receipt time;
2. require a complete uninterrupted `0.40 s` history and latest-event age `<=0.20 s`;
3. calculate `S_recent` and `S_old` from accepted corrections only;
4. apply the two frozen shared coefficients;
5. replace only the current relative-velocity input in the candidate Relative-MPC replay;
6. keep recorded current position error, deck acceleration/reference fields, solver limits and all other channels baseline.

If history is unavailable or invalid:

```text
candidate_available = false
v_rel,recon = v_rel,prod
```

No coefficient may be refit online or per episode.

## 12. Held-out evaluation contract

Support is decided only on the four held-out episodes.

The evaluator must report at least:

```text
held-out candidate availability / fallback fraction
bin accepted-update counts
S_recent / S_old norm summaries
reconstruction correction norm P50/P95/max
baseline vs candidate current relative-velocity RMSE/P95
long-speed-break-tail direction cosine / vector error
0.40 s sequential strict solve / command-contract validity
last-0.20 s one-step true-speed improving / worsening fractions
mean one-step true-speed reduction
per-episode mean effect
worst held-out current-relative-velocity P95 ratio
```

Design metrics are diagnostic only and cannot promote the candidate.

## 13. Pre-registered held-out promotion gate

The candidate is supported only if every condition passes:

```text
design OLS finite/full-rank/condition gate = PASS
held-out replay finite = PASS
Ground Truth runtime leakage = 0
future horizontal twist usage = 0
all held-out qualifying events candidate-available = PASS
strict solve failures = 0
command-contract violations = 0
held-out long-break-tail improving fraction >= 70%
held-out worsening fraction <= 15%
held-out mean one-step true-speed reduction >= 0.005 m/s
4/4 held-out qualifying episodes have positive mean effect
held-out candidate worst current-relative-velocity P95
  <= 1.10 * held-out baseline worst P95
```

Passing this gate freezes only:

```text
FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN
```

It does **not** authorize a production implementation, command authority, SITL dynamic descent or contact. A separate default-off production-shadow design must be frozen first.

If any held-out gate fails, freeze:

```text
FIXED_LAG_INNOVATION_RECONSTRUCTION_NOT_SUPPORTED
```

and stop the additive/innovation-history estimator-correction route.

## 14. Prohibited post-hoc rescue

After held-out results are visible, do not:

- change the `0.40 s` history length;
- move the `0.20 s` bin boundary;
- add a third or finer age bin;
- add intercept/cross-axis terms/nonlinear basis functions;
- add ridge/Lasso/regularization sweeps;
- clip or rescale coefficients;
- change design/held-out membership;
- select only favorable design samples or readiness tails;
- fit directly to Relative-MPC command benefit;
- rerun SITL with different seeds to search for support.

A held-out failure is a route-level negative result, not permission for another estimator-history hyperparameter search.

## 15. Difference from prior alternatives

### 15.1 Unit-weight accepted-innovation history

The rejected unit-weight candidate implicitly uses:

```text
w_recent = 1
w_old = 1
```

The new model asks only whether the two already-frozen age regions should contribute differently, with both coefficients identified on separate design seeds before held-out scoring.

### 15.2 Position quadratic fit / temporal differentiation

No position history is fitted or differentiated. The only features are accepted Kalman velocity corrections already produced causally by the estimator.

### 15.3 Direct visual velocity

No finite-difference ArUco velocity is created and no additional measurement timing path is introduced.

### 15.4 ARX / closed-loop plant model

The model does not predict UAV/PX4 dynamics, command response or future state. It reconstructs only current deck-velocity correction evidence before the existing Relative MPC.

### 15.5 Sequential oracle

The oracle uses physical current relative velocity and remains an unattainable scoring upper bound. The two-bin candidate uses only past/present accepted estimator innovations once coefficients have been frozen offline.

## 16. Simulation calibration and real-world limitation

Because `w_recent` and `w_old` are identified using simulation Ground Truth, even a held-out simulation pass would establish only that the fixed low-dimensional causal feature family is promising in this simulator/domain.

A real system cannot identify these coefficients from deck Ground Truth unless an independent calibration reference exists. Therefore any future real-world transfer must treat the coefficients as simulator-calibrated constants requiring separate calibration/robustness validation; they must never be presented as universally physical estimator parameters.

## 17. Expected failure modes

The fixed model may fail because:

- the useful timing correction is nonlinear or phase-dependent rather than two-bin linear;
- recent and old innovation sums are highly collinear, failing the condition gate;
- simulation-fitted coefficients overfit seed-1 motion realization despite the low dimension;
- UAV local-velocity error dominates current relative-velocity scoring;
- the reconstruction improves direction but creates unacceptable magnitude overshoot;
- accepted innovation history is insufficient to represent the current deck-velocity phase error;
- command benefit depends more strongly on PX4/airframe closed-loop anticipation than on estimator correction.

These failures must be preserved as evidence rather than repaired by expanding the estimator-history model family.

## 18. Frozen hypothesis

The hypothesis is:

```text
A two-bin, shared-axis, zero-intercept causal linear reconstruction of accepted
TargetStateEstimator horizontal velocity innovations over the already-frozen 0.40 s
history, with coefficients identified only on combined_s1 + rigid_body_motion_s1,
can improve held-out current-relative-velocity timing enough for the existing
slew-limited Relative MPC to pass the pre-registered four-episode held-out gate.
```

Implementation and validation are permitted only according to [`../guides/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_BUILD.md`](../guides/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_BUILD.md).

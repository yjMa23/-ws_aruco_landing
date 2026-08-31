# Prediction-Informed Relative MPC Dynamic Readiness — Truth-Gated Freeze (2026-08-31)

## 1. Scope

This document freezes the current best traditional safe-altitude controller evidence for Marine planar-board tracking. Ground Truth is used **offline only** for evaluation and dynamic Landing Window authorization evidence. Nothing here authorizes dynamic descent, contact, touchdown, `NAV_LAND`, or auto-disarm.

Current best controller:

```text
tracking mode = PREDICTION_INFORMED_REFERENCE_MPC
prediction-informed lookahead = 0.45 s
velocity_feedforward_gain = 0.25
relative_mpc.velocity_state_weight_scale = 1.0
relative_mpc.maximum_acceleration_mps2 = 1.5
relative_mpc.maximum_acceleration_increment_mps2 = 0.25
relative_mpc.acceleration_feedforward_scale = 1.0
relative_mpc.use_deck_acceleration_disturbance = true
```

Future horizontal velocity/acceleration is not connected to production control.

## 2. Persistent 4×3 Marine evidence

Formal result roots:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_static
results/pirmpc_vff025_truth_gated_marine_20260831_rollpitch
results/pirmpc_vff025_truth_gated_marine_20260831_combined
results/pirmpc_vff025_truth_gated_marine_20260831_rigid
```

All 12 episodes completed at safe altitude with dynamic descent/final descent disabled.

Provenance note: this development matrix was generated incrementally on top of committed HEAD `968f43d` while the prediction-informed controller work tree was still dirty. It is valid development/safety evidence for the frozen controller choice, but it must not later be relabeled as clean-commit thesis provenance. The final proposed-controller statistics matrix must be regenerated after the consolidation commit with recorded clean commit/dirty/hash metadata.

```text
Safety Gate: 12/12 PASS
Dynamic combined/rigid Planar Gate: 6/6 PASS
Dynamic GT false-open gate: 6/6 PASS
Dynamic online Landing Window opens: 0
Dynamic false-open transitions: 0
```

Static/rollpitch contain three provenance-only Planar episode exceptions:

```text
static_s2:    unpaired_pose_source_frame_count = 1
rollpitch_s2: unpaired_pose_source_frame_count = 1
rollpitch_s3: unpaired_pose_source_frame_count = 1
```

For all three, the only failed Planar gate is `diagnostic_frames_paired`; ArUco coverage and shadow coverage are 1.0, raw normal flip count is 0, source routing and reprojection/normal accuracy gates pass. They are retained as provenance completeness exceptions rather than control/vision-accuracy failures.

## 3. Dynamic tracking metrics

The current persistent dynamic six-seed metrics are:

| Episode | horizontal RMSE (m) | relative-speed RMSE (m/s) | relative-speed P95 (m/s) | best residual lag (s) |
|---|---:|---:|---:|---:|
| combined s1 | 0.158 | 0.264 | 0.439 | 0.10 |
| combined s2 | 0.191 | 0.303 | 0.650 | 0.10 |
| combined s3 | 0.187 | 0.302 | 0.517 | 0.10 |
| rigid s1 | 0.156 | 0.278 | 0.482 | 0.10 |
| rigid s2 | 0.187 | 0.311 | 0.654 | 0.15 |
| rigid s3 | 0.168 | 0.288 | 0.428 | 0.10 |

Compared with the earlier same-mode `velocity_feedforward_gain=1.0` formal dynamic matrix:

```text
combined mean horizontal RMSE: 0.273 -> 0.179 m  (34.3% lower)
combined mean relative-speed RMSE: 0.399 -> 0.290 m/s (27.4% lower)
rigid mean horizontal RMSE: 0.267 -> 0.170 m (36.3% lower)
rigid mean relative-speed RMSE: 0.395 -> 0.292 m/s (26.0% lower)
```

This is currently the strongest cross-seed dynamic horizontal-tracking evidence in the traditional baseline.

## 4. Solver reliability

Each persistent dynamic episode has 501 stable-phase MPC solve-time samples:

```text
fallback count = 0, all 6 episodes
non-solved status count = 0, all 6 episodes
deadline miss count = 0, all 6 episodes
solve-time P95 = 0.216–0.259 ms
```

The remaining readiness failure is therefore not a solver reliability or compute-time problem.

## 5. Reactive Landing Window readiness

Frozen online entry requirements remain:

```text
horizontal error <= 0.15 m
horizontal relative speed <= 0.15 m/s
continuous duration >= 1.00 s
```

Persistent dynamic results:

| Episode | online max satisfied duration (s) | GT speed+error counterfactual max (s) |
|---|---:|---:|
| combined s1 | 0.552 | 0.600 |
| combined s2 | 0.300 | 0.550 |
| combined s3 | 0.452 | 0.650 |
| rigid s1 | 0.152 | 0.300 |
| rigid s2 | 0.252 | 0.550 |
| rigid s3 | 0.200 | 0.600 |

No episode reaches 1.00 s even when horizontal error and relative-speed decisions are replaced offline by Ground Truth. Therefore the remaining gap is a **true dynamic-control/readiness limitation**, not merely an online estimator false reject.

A fresh re-run of the frozen six bags gives approximately 39.4% `estimated unsafe / GT safe` false rejects among online relative-speed rejects. Estimator accuracy therefore remains relevant, but eliminating all position/speed false rejects still leaves the best formal GT counterfactual at only 0.650 s, so estimator rejection error alone cannot authorize descent.

Frozen conclusion:

```text
DYNAMIC_TRACKING_IMPROVED_BUT_TRUE_1S_LANDING_READINESS_NOT_REACHED
```

## 6. Dynamic GT false-open authorization gate

A new offline hard gate is implemented in:

```text
scripts/evaluate_dynamic_landing_window_truth_gate.py
```

For every online `LandingWindow false -> true` transition in Marine `combined` or `rigid_body_motion`, the preceding full 1.00 s must satisfy Ground Truth:

```text
horizontal error <= 0.15 m
relative speed <= 0.15 m/s
```

The gate is integrated into `scripts/run_deck_motion_shadow_experiments.py`. A false-open now fails the episode and matrix automatically. Ground Truth remains offline-only and never enters the controller.

The necessity of this gate was demonstrated by the rejected `use_deck_acceleration_disturbance=false` A/B:

```text
combined online open duration: 11 s
rigid online open duration: 2 s
online open transitions: 3
GT-valid open transitions: 0
false-open transitions: 3/3
```

Those apparently successful opens violated true horizontal error and/or relative-speed limits and are therefore safety failures, not progress.

Conclusion:

```text
DISABLE_DECK_ACCELERATION_DISTURBANCE = SAFETY_REJECTED
```

## 7. Rejected controller / reference candidates

The following have been tested without relaxing any Landing Window or safety threshold:

- `relative_mpc.maximum_acceleration_increment_mps2: 0.25 -> 0.50`: tracking/readiness worsened. `LARGER_MPC_INCREMENT_NOT_SUPPORTED`.
- Relative MPC velocity state weight scale `2` and `4`: horizontal and speed tracking worsened. `LARGER_VELOCITY_WEIGHT_NOT_SUPPORTED`.
- Reference-aligned nonzero MPC position objective: ROS-free replay reproduced baseline first control to approximately `1e-6–1e-4 m/s²`, but future-lead opposing-control fraction improved only about 3.4–7.3 percentage points versus the pre-registered 15-point gate. `REFERENCE_ALIGNED_MPC_COUNTERFACTUAL_NOT_SUPPORTED`.
- Additional explicit velocity damping in MPC mode: frozen-bag counterfactual worsened effective PX4 velocity-target tail. `MPC_VELOCITY_DAMPING_NOT_SUPPORTED`.
- Relative MPC acceleration feedforward scale `0.5` / `0.75`: no candidate passed simultaneous horizontal, relative-speed-tail, and readiness gates. Production remains `1.0`.
- Prediction-informed lookahead `0.55 s`: Safety/Planar/solver/false-open gates passed, but combined and rigid horizontal RMSE, relative-speed RMSE/P95, and online readiness all worsened; residual lag stayed 0.10 s. `LOOKAHEAD_0P55_NOT_SUPPORTED`; production remains `0.45 s`.
- Landing-Window-aware soft relative-speed envelope: 16-side and 8-side convex polygon variants produced useful damping directions but only about 68–81% strict `SOLVED` replay coverage, violating the zero-fallback solver gate. `LANDING_WINDOW_AWARE_RELATIVE_MPC_COUNTERFACTUAL_NOT_SUPPORTED`.
- Direct velocity-command MPC: pure C++ core and 7 tests pass; frozen six-bag replay is strict-solved with approximately 0.07–0.08 ms P95 solve time, but worst effective velocity-target P95 degrades from about 0.411 to 0.579 m/s. `RELATIVE_VELOCITY_COMMAND_MPC_NOT_SUPPORTED`; never connected to ROS.
- PX4 `MPC_XY_VEL_P_ACC: 1.8 -> 1.4`: Safety/Planar/GT false-open gates pass but combined tracking and speed tail regress strongly. PX4 default 1.8 remains frozen.
- Physically rate-equivalent 40 Hz MPC (`dt=0.025 s`, 40-step 1.0 s horizon, `0.125 m/s²/cycle` increment): 1001/1001 strict solves per episode with no fallback/deadline miss, but horizontal and relative-speed tracking plus online/GT readiness all regress. `HIGH_RATE_40HZ_NOT_SUPPORTED`.
- B1 rule-based FF without Relative MPC acceleration layer, with the same `tau_ref=0.45 s` and `velocity_ff_gain=0.25`: Safety/Planar/GT false-open gates pass, but combined/rigid horizontal RMSE worsens to about 0.349/0.317 m and residual lag returns to 0.45 s. The acceleration MPC layer remains necessary.
- Position-loop-aware velocity adapter that analytically cancels PX4 position-P contribution: best frozen-bag candidate improves worst effective-velocity P95 only about 8.2%, below the pre-registered gate. Not connected to SITL.
- Trusted future-position time-varying MPC objective: default-off QP support and tests pass, but frozen six-bag candidate control increments are mostly neutral rather than true-relative-speed damping. `TRUSTED_POSITION_TRAJECTORY_MPC_COUNTERFACTUAL_NOT_SUPPORTED`.
- Capture-only cost inversion (position weights 8/16 -> 2/4, relative-speed weights 2/4 -> 8/16): only about 26–65% assisting and 23–33% opposing on capture samples. `CAPTURE_PHASE_COST_SHAPING_NOT_SUPPORTED`.
- Capture-only velocity-setpoint relative damping (`beta=0.25`): online-safe samples still contain about 23–35% true-direction opposition. `CAPTURE_PHASE_RELATIVE_VELOCITY_DAMPING_NOT_SUPPORTED`.
- Ideal-GNSS full-time XY velocity-only mode (`GNSS_VISUAL_RELATIVE_VELOCITY`): mixed-axis PX4 setpoints are valid and Safety/Planar/GT-false-open gates pass, but the physically identified single outer gain `k_p=0.45` still yields about 1.39–1.45 m horizontal RMSE, 1.63–1.68 m/s relative-speed P95, and 0 s online/GT readiness. `GNSS_VISUAL_RELATIVE_VELOCITY_NOT_SUPPORTED`; noisy/realistic GNSS is not pursued for this architecture.
- Capture-phase effective-velocity overspeed clamp: keeps B1 position and MPC active and limits the effective XY target relative to ideal deck GNSS velocity. Worst capture P95 improves about 36.6% (0.372 -> 0.236 m/s), but several episodes remain above the pre-registered 0.20 m/s gate. `CAPTURE_PHASE_EFFECTIVE_VELOCITY_CLAMP_NOT_SUPPORTED`.
- Readiness-only memoryless acceleration-direction governor: uses only online `p_sp/p_uav/v_ff/v_uav/a_mpc` and removes the full Relative-MPC acceleration component opposing the reconstructed PX4 effective velocity correction while the recorded reject mask is zero. It preserves absolute acceleration and outside-readiness commands, but violates the frozen `0.25 m/s²/cycle/axis` increment limit 132 times across the six dynamic bags, with a worst candidate increment of 1.182 m/s²/cycle; only 3/11 qualifying online long speed-break endpoints are changed. `READINESS_ACCELERATION_DIRECTION_GOVERNOR_COMMAND_GATE_REJECTED`; no closed-loop replay or SITL is authorized. Full evidence: [`READINESS_ACCELERATION_DIRECTION_GOVERNOR_COUNTERFACTUAL.md`](READINESS_ACCELERATION_DIRECTION_GOVERNOR_COUNTERFACTUAL.md).

## 8. Rejected velocity / acceleration estimation routes

No rejected estimator is connected to production control:

- TargetStateEstimator process-noise-only sweep: best improvement <5%. `PROCESS_NOISE_ONLY_NOT_SUPPORTED`.
- Quadratic absolute-position history velocity fit: worse than TargetKF. `POSITION_HISTORY_VELOCITY_FIT_NOT_SUPPORTED`.
- Absolute-position constant-acceleration KF: worse than TargetKF. `ABSOLUTE_CA_VELOCITY_ESTIMATOR_NOT_SUPPORTED`.
- DeckMotionEstimator current velocity: dynamic P95 approximately 0.46–0.50 m/s, worse than TargetKF.
- Noisy GNSS same-time fixed blend: best worst P95 about 0.215 m/s, failing the pre-registered 0.20 m/s gate. `GNSS_ARUCO_CURRENT_VELOCITY_FUSION_NOT_SUPPORTED`.
- Causal fixed-lag noisy-GNSS update: combined/rigid P95 about 0.226/0.224 m/s, only 17–18% improvement and still above 0.20 m/s. `FIXED_LAG_GNSS_VELOCITY_FUSION_NOT_SUPPORTED`.
- DeckMotionEstimator `tau=0` acceleration: worst P95 acceleration error about 1.48 m/s² versus about 0.57 m/s² for the existing MPC acceleration source. Not used.
- Causal temporal derivative of successive B1 future-position candidates: best tested trailing window still has worst future-velocity P95 about 1.66 m/s versus current-KF future error about 0.634 m/s. `TEMPORAL_FUTURE_POSITION_VELOCITY_NOT_SUPPORTED`.
- Direct frame-invariant visual relative-velocity quadratic fit: best 0.20 s window has about 98.6% coverage but worst P95 about 0.274 m/s versus production 0.278 m/s, only about 1.3% improvement. `DIRECT_VISUAL_RELATIVE_VELOCITY_NOT_SUPPORTED`.
- Harmonic motion family oracle-frequency upper bound: even when the offline fit is given the true simulation periods, best tested velocity worst P95 is about 0.266 m/s; online frequency identification is therefore not pursued.

## 9. Readiness break mechanism

The readiness-local diagnosis now uses the same formal GT-counterfactual semantics as `analyze_landing_window_truth_rejects.py`: only horizontal-error and relative-speed reject bits are replaced by Ground Truth, while every other online safety bit is preserved. Across the six frozen dynamic bags, 21 counterfactual streaks >=0.20 s end on relative-speed or position+speed failure.

At those speed-break endpoints, every episode has a negative median cosine between the online Relative-MPC `v_rel` estimate and Ground-Truth `v_rel` (`-0.421` to `-0.980`), while the median physical relative acceleration projected onto Ground-Truth `v_rel` is positive in every episode (`+0.823` to `+1.036 m/s²`). Absolute MPC acceleration saturation is `0/21`; prediction age medians remain approximately `0.036–0.052 s`.

Conditionally matched near-ready samples reinforce the same mechanism: combined speed-break samples show a large relative-acceleration increase (`+1.525 m/s²`, Cohen d `+5.40`) together with estimated-relative-velocity direction collapse (cosine delta `-1.292`, Cohen d `-3.47`) and a more opposing MPC acceleration feedforward (`-0.907 m/s²`, Cohen d `-2.70`). Rigid-body matched coverage is smaller but keeps the same relative-acceleration and estimated-direction signs.

The supported cross-seed conclusion is therefore a **local relative-velocity phase/direction error coupled with MPC/PX4 closed-loop response**, not pure solver time, absolute acceleration authority, prediction age, or online false reject. Full evidence and counterexamples are frozen in [`READINESS_BREAK_CAUSAL_DIAGNOSIS.md`](READINESS_BREAK_CAUSAL_DIAGNOSIS.md).

## 10. Closed-loop model-gap diagnosis and next controller hypothesis

The current Relative MPC assumes the QP control is the realized UAV acceleration:

```text
v_rel_dot = a_deck - u_mpc
```

In production, however, `u_mpc` is only PX4 acceleration feedforward; PX4 simultaneously applies position/velocity feedback. Offline GT system identification confirms a substantial model gap, but a single global correction is not yet general enough for production:

- instantaneous identified model `v_rel_dot = c + k_e e + k_v v_rel + k_u u + k_d a_deck`: held-out P95 improves about 30%, but held-out RMSE worsens about 12.5%; `IDENTIFIED_CLOSED_LOOP_MODEL_NOT_SUPPORTED`;
- fixed input-lag extension chooses `0.15 s` on seed1, but held-out aggregate RMSE/P95 improve only about 11.5%/19.4%, with combined_s2 P95 regression; `LAGGED_CLOSED_LOOP_MODEL_NOT_SUPPORTED`.

Observation timing is also not the dominant cause: B1 prediction age P95 is about 0.052–0.056 s across the formal dynamic bags, absolute age-vs-GT-speed correlation is at most about 0.065, and long speed-breaker mean age is only about 0.03–0.044 s.

Further structural experiments have now also been completed:

- one-memory ARX with offline GT state is a strong theoretical upper bound: held-out one-step RMSE/P95 improve about 43%/52% and 1 s rollout about 51%/54%; however GT state is not available online;
- the same ARX family using only online-available Relative-MPC state / control / estimated deck acceleration improves held-out one-step prediction but its 1 s rollout diverges;
- ridge-regularized, spectral-radius-constrained online-input ARX remains stable but still worsens the 1 s rollout versus the current ideal model. `RELATIVE_MPC_STABLE_ARX_NOT_SUPPORTED`;
- readiness-only memoryless acceleration-direction projection is rejected at the command contract: `0/6` dynamic episodes pass because it creates `132` per-cycle increment violations, worst `1.182 m/s²/cycle`;
- the follow-up analytic direction-feasibility diagnosis confirms this is not just a missing smoother: among `168` direction-conflicting readiness samples only `36` are reachable inside the frozen acceleration/increment box, and among the 3 conflicting long speed-break endpoints only 1 is feasible. `READINESS_DIRECTION_CONFLICT_NOT_REACHABLE_UNDER_FROZEN_RATE_CONTRACT`;
- readiness-local current-input oracle decomposition has strict E0 provenance replay and zero solver/command-contract violations, but O1 relative-velocity-only improves only `45.7%` of long-break tail samples and even O5 full-current-oracle upper bound only `47.8%`; neither reaches the pre-registered `70%` one-cycle coverage gate;
- sequential oracle command-history replay then releases only the previous-control slew history while keeping recorded state/reference trajectories frozen. S0 endpoint replay P95 stays at about `1e-5 m/s²`; S1 relative-velocity-only reaches `91.3%` improving, `2.2%` worsening and `0.02373 m/s` mean one-step true-speed reduction at the shortest passing global window `0.40 s`, with positive episode-level effect in all 5 episodes containing qualifying events and zero solve/command-contract violations. `RELATIVE_VELOCITY_NEEDS_MULTI_CYCLE_HISTORY_CORRECTION`;
- the fixed causal C1 innovation-lead candidate then adds exactly one latest accepted TargetStateEstimator velocity correction (`multiplier=1.0`) to the MPC-only current relative-velocity shadow. Six-bag replay provenance is exact and candidate availability is `100%`; worst-episode relative-velocity P95 improves `0.3056→0.2835 m/s`. However, in the same `0.40 s` sequential gate, all 46 long-break-tail samples remain neutral under the `0.005 m/s` threshold and mean one-step reduction is only `0.002646 m/s`, despite positive episode-level mean effect in all 5 qualifying episodes. `INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED`;
- the fixed unit-weight `0.40 s` accepted-innovation history increases command leverage (`67.4%` improving, mean reduction `0.01087 m/s`, positive effect in 5/5 qualifying episodes) but also increases worsening coverage to `15.22%` and regresses worst-episode current relative-velocity P95 from `0.3056` to `0.3504 m/s` (`1.1467×`, above the `1.10×` guard). `INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED`;
- the pre-registered two-bin causal fixed-lag reconstruction then identifies a shared zero-intercept model only on `combined_s1 + rigid_body_motion_s1`: `w_recent=1.08410`, `w_old=-0.24124`, `rank(X)=2`, `kappa2=3.153`. On the four held-out seed2-3 episodes candidate availability is `100%`, worst relative-velocity P95 improves `0.2988→0.2211 m/s` (`0.7398×`), all `8/8` qualifying events are available, and the frozen last-`0.20 s` sequential gate reaches `76.47%` improving, `0%` worsening, `0.01027 m/s` mean one-step reduction, with positive mean effect in all `4/4` held-out episodes and zero solve/command-contract violations. `FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN`.

The evidence therefore narrows the unresolved readiness gap further. Estimator-parameter-only fixes, simple fixed delays, static linear model correction, time-varying trusted-position objectives, alternate velocity-command MPC, PX4 gain/rate tuning, GNSS velocity-only control, and naive one-correction/unit-weight innovation history have failed their relevant promotion gates, but a pre-registered age-structured causal innovation reconstruction now passes the held-out offline gate. The next step is not dynamic descent: it is a separately documented, default-off MPC-only production shadow that proves runtime causality, fallback behavior, command isolation, and closed-loop usefulness without changing the production estimator state or command path.

No future horizontal velocity or acceleration has been introduced into production control.

## 11. Locked safety state

Unchanged:

- Reactive Landing Window thresholds and 1.00 s dwell;
- production `tau_ref = 0.45 s`;
- Predictive Landing Window remains shadow-only;
- `relative_mpc.maximum_acceleration_mps2 = 1.5`;
- `relative_mpc.maximum_acceleration_increment_mps2 = 0.25`;
- no future horizontal velocity/acceleration feedforward;
- no dynamic relative descent, final descent, touchdown, contact, `NAV_LAND`, or auto-disarm.

Current package regression after the accepted-innovation-history evaluator integration:

```text
471 tests, 0 errors, 0 failures, 0 skipped
```

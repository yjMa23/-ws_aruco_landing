# Causal Fixed-Lag Innovation Reconstruction — Frozen Six-Bag Replay

## 1. Scope and conclusion

This result closes the pre-registered offline evaluator stage defined by:

- `docs/reference/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION.md`
- `docs/guides/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_BUILD.md`

Final conclusion:

```text
FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN
```

This conclusion authorizes only a later, separately documented, default-off MPC-only production shadow design. It does **not** authorize dynamic descent, contact, `NAV_LAND`, automatic Disarm, new SITL tuning, or direct command authority.

No production estimator/controller, ROS topic/parameter, YAML, launch, or SITL behavior was changed in this stage.

## 2. Frozen data and split

The evaluator used exactly the six pre-registered bags:

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

Frozen role split:

```text
design/train:
  combined_s1
  rigid_body_motion_s1

held-out:
  combined_s2
  combined_s3
  rigid_body_motion_s2
  rigid_body_motion_s3
```

Held-out episodes never enter coefficient fitting. Ground Truth is used only for design residual identification and offline scoring/oracle evaluation; candidate runtime features use only causal accepted estimator velocity innovations plus the frozen coefficients. Future horizontal twist usage is zero.

## 3. Frozen model

```text
S_recent = sum(Delta v_j), 0.00 <= age_j <= 0.20 s
S_old    = sum(Delta v_j), 0.20 <  age_j < 0.40 s

delta v_recon = w_recent * S_recent + w_old * S_old
v_rel,recon   = v_rel,production + delta v_recon
```

The oldest boundary is open, the exact `0.20 s` boundary belongs to the recent bin, latest accepted-event age must be `<=0.20 s`, and the complete causal `0.40 s` history must be continuous.

## 4. OLS identification

The shared N/E zero-intercept OLS fit used all valid design samples and passed the frozen identifiability gate.

| Metric | Result | Gate |
|---|---:|---:|
| Fit rows | 2392 | `>2` |
| combined_s1 rows | 1196 | fixed |
| rigid_body_motion_s1 rows | 1196 | fixed |
| rank(X) | 2 | `=2` |
| singular value 1 | 5.8187256 | finite, positive |
| singular value 2 | 1.8456127 | finite, positive |
| kappa2(X) | 3.1527339 | `<=1e4` |
| w_recent | 1.0841008 | finite |
| w_old | -0.2412356 | finite |
| design residual RMSE | 0.1091281 m/s | diagnostic |
| design residual P95 | 0.2175854 m/s | diagnostic |

No ridge, regularization, bin sweep, split sweep, or coefficient retuning was used.

## 5. Held-out estimator replay

All four held-out episodes have 598 control samples and `100%` candidate availability. Accepted-update counts remain approximately six updates per bin per sample.

| Episode | recent count mean/P95 | old count mean/P95 | |S_recent| P50/P95 | |S_old| P50/P95 | |delta v| P50/P95/max (m/s) |
|---|---:|---:|---:|---:|---:|
| combined_s2 | 6.028/7 | 6.035/7 | 0.1088/0.1976 | 0.1088/0.1976 | 0.0942/0.1770/0.2273 |
| combined_s3 | 6.007/7 | 6.007/7 | 0.1022/0.2111 | 0.1013/0.2079 | 0.0899/0.1938/0.2411 |
| rigid_body_motion_s2 | 5.993/7 | 5.993/7 | 0.1063/0.2031 | 0.1054/0.2022 | 0.0955/0.1818/0.2438 |
| rigid_body_motion_s3 | 6.032/7 | 6.035/7 | 0.1030/0.2031 | 0.1030/0.2031 | 0.0893/0.1848/0.2475 |

Current relative-velocity error improves in every held-out episode:

| Episode | Baseline RMSE-like mean / P95 (m/s) | Candidate mean / P95 (m/s) | Tail cosine mean baseline -> candidate | Tail vector-error mean baseline -> candidate (m/s) |
|---|---:|---:|---:|---:|
| combined_s2 | 0.1595 / 0.2669 | 0.1077 / 0.2019 | 0.5285 -> 0.6202 | 0.1318 -> 0.1178 |
| combined_s3 | 0.1601 / 0.2772 | 0.1126 / 0.2025 | 0.0282 -> 0.7097 | 0.1371 -> 0.0821 |
| rigid_body_motion_s2 | 0.1643 / 0.2777 | 0.1177 / 0.2153 | 0.3908 -> 0.9542 | 0.2335 -> 0.0765 |
| rigid_body_motion_s3 | 0.1639 / 0.2988 | 0.1148 / 0.2211 | -0.1675 -> 0.5942 | 0.1444 -> 0.1160 |

Held-out worst-episode P95 guard:

```text
baseline worst P95  = 0.2988175 m/s
candidate worst P95 = 0.2210766 m/s
ratio                = 0.7398381
required             <= 1.10
result               PASS
```

## 6. Held-out sequential Relative-MPC replay

The same frozen `0.40 s` sequential replay and production-equivalent ROS-free Relative-MPC helper were used. Each variant propagated its own solved previous control. Position/reference/physical trajectories, deck acceleration, solver horizon/cost/constraints, acceleration limits, and slew limits remained frozen.

Candidate aggregate over the last `0.20 s` of all qualifying held-out speed-break events:

```text
event count                                  = 8
available events                             = 8/8
candidate-available events                   = 8/8
scored samples                               = 34
strict solve failures                        = 0
command-contract violations                  = 0
improving fraction (>0.005 m/s)              = 26/34 = 0.7647059
worsening fraction (>0.005 m/s)              = 0/34  = 0.0000000
neutral fraction                             = 8/34  = 0.2352941
mean one-step true-speed reduction           = 0.0102721 m/s
mean control-delta projection along true vrel= 0.2370827 m/s^2
positive held-out episode effects            = 4/4
```

Per held-out episode mean one-step true-speed reduction:

| Episode | Qualifying events | Mean effect (m/s) |
|---|---:|---:|
| combined_s2 | 3 | +0.0060562 |
| combined_s3 | 2 | +0.0075905 |
| rigid_body_motion_s2 | 2 | +0.0171497 |
| rigid_body_motion_s3 | 1 | +0.0116776 |

For context only, the oracle relative-velocity upper bound reaches `88.24%` improving, `2.94%` worsening, and `0.0224546 m/s` mean one-step reduction. This confirms the reconstruction captures substantial but not all available causal leverage.

## 7. Pre-registered promotion gate

| Gate | Result |
|---|---|
| design OLS finite/full-rank/kappa2<=1e4 | PASS |
| 4/4 held-out replay finite | PASS |
| Ground Truth runtime leakage | PASS: 0 |
| future horizontal twist usage | PASS: 0 |
| all qualifying held-out events available | PASS: 8/8 |
| strict solve failures | PASS: 0 |
| command-contract violations | PASS: 0 |
| held-out improving fraction >=70% | PASS: 76.47% |
| held-out worsening fraction <=15% | PASS: 0% |
| held-out mean one-step reduction >=0.005 m/s | PASS: 0.01027 m/s |
| 4/4 held-out episode mean effect >0 | PASS: 4/4 |
| candidate worst P95 <=1.10x baseline | PASS: 0.7398x |

Therefore the exact frozen conclusion is:

```text
FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN
```

## 8. Reproduction command

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

python3 scripts/analyze_causal_fixed_lag_innovation_reconstruction.py \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

### 8.1 Receipt-time compatibility replay used before online implementation

The implementation stage did not reinterpret the historical result silently. The default evaluator timebase remains rosbag publish time; an explicit `--event-time-source receipt` mode was added only to verify that the frozen online event-age semantics remain compatible before C++ integration.

The same six bags and the same design/held-out split produce:

```text
event_time_source                            = receipt
diagnostic refit w_recent / w_old           = 1.0596495 / -0.2368394
diagnostic rank / kappa2                     = 2 / 3.1575
applied online coefficients                  = 1.0841008128249028 / -0.24123558180605872
held-out candidate availability              = 100%
held-out worst-P95 ratio                     = 0.7424
held-out improving / worsening               = 76.47% / 0%
held-out mean one-step true-speed reduction  = 0.01027 m/s
positive held-out episode effects            = 4/4
strict solve / command-contract failures     = 0 / 0
conclusion                                   = FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN
```

The diagnostic receipt-time refit is reported only as compatibility provenance and is **not** used to change the frozen online constants.

Reproduce the compatibility check with the same six paths and:

```bash
python3 scripts/analyze_causal_fixed_lag_innovation_reconstruction.py \
  --event-time-source receipt \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

## 9. Implementation status and safety boundary

The compatibility gate authorized a **default-off, MPC-only production shadow implementation**, not command authority. The implementation now contains a ROS-free fixed-lag history/reconstruction class, receipt-time online history updates sharing the estimator replay sequence, an independent shadow `RelativeMpcController` and previous-control state, the fixed 31-field numeric replay topic, a human-readable status topic, and `scripts/evaluate_fixed_lag_innovation_mpc_shadow.py` for later strict replay validation. The only runtime switch is `fixed_lag_innovation_mpc_shadow.enabled`, default `false`; the history window, bin boundary and two frozen coefficients are not ROS parameters.

No new SITL bag was generated during implementation. The next allowed stage is a separate clean-commit safe-altitude shadow validation that must first prove strict history/solver replay equivalence and production command/state isolation. Dynamic descent, contact, `NAV_LAND`, and automatic Disarm remain unauthorized.

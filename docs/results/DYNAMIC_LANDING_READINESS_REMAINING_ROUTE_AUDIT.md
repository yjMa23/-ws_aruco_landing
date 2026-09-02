# Dynamic Landing Readiness Remaining-Route Audit

## Conclusion

```text
NO_ADMISSIBLE_EXISTING_RUNTIME_ROUTE_FOUND
```

The current project has sufficient offline evidence that the dominant remaining Dynamic Landing Readiness problem is not raw control authority. It is the lack of a sufficiently timely, runtime-observable deck first-derivative measurement that survives production-safe-altitude qualification.

No existing recorded runtime source or already-implemented estimator branch satisfies all requirements for immediate promotion. The next work must therefore define a genuinely new visual deck-velocity measurement architecture rather than reopen or retune a frozen negative branch.

## Current gap to final goal

The traditional baseline already has safe-altitude rendezvous, ArUco takeover, target estimation, predictive Landing Window machinery, relative MPC, descent/contact state-machine infrastructure, Safety gates, and extensive replay/SITL evidence. Dynamic descent remains locked because the online readiness dwell is still below the frozen requirement in dynamic deck motion.

Frozen readiness boundary remains:

```text
horizontal error                       <= 0.15 m
relative speed                         <= 0.15 m/s
continuous readiness dwell             >= 1.00 s
GT false-open transitions              = 0
```

Offline constrained-oracle studies prove that legal control sequences have enough structural headroom and that about `0.20 s` of sufficiently accurate preview can recover nearly all full-future INNER cohort cases. The missing piece is therefore information quality/timeliness, especially deck velocity/acceleration state, not simply larger control authority.

## Open / closed matrix

| Route family | Classification | Frozen evidence | Audit decision |
| --- | --- | --- | --- |
| Fixed-lag reconstructed velocity as Landing Window hard guard | CLOSED_NEGATIVE | `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`; joint reconstruction true-safe false-reject `48.42%`; confidence features fail separation | Do not reopen threshold/dwell/feature tuning |
| Fixed-lag innovation control-authority route | CLOSED_NEGATIVE | current-input control branch improved tracking but design Planar contract failed; residual position increment `NOT_SUPPORTED`; residual speed authority limited | Do not extend current branch to seed2/3 or dynamic descent |
| Position-only / current-innovation DeckMotion CA rescue | CLOSED_NEGATIVE | `POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED`; `POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT`; `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT` | Position-only CA local rescue closed |
| Singer / alternate acceleration model | CLOSED_NEGATIVE | `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`; lag remains about `0.30 s` | Do not densify tau/noise grid |
| Production quadratic-fit acceleration preview | CLOSED_NEGATIVE | `ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED`; `QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR` | Current production preview source closed |
| Underlying CA-KF K0 / causal jerk forecast | CLOSED_NEGATIVE | K0 better than quadratic fit but causal jerk worsens RMSE; `KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED` | No K0-window/gain/filter rescue |
| Raw 5 Hz deck GNSS velocity | CLOSED_NEGATIVE | value error effectively zero in ideal profile but sample-age P95 about `0.176 s`; `RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT` | Final precise landing must not rely on this route |
| Fixed-lag / OOS GNSS velocity | CLOSED_NEGATIVE | `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED`; lag remains `0.30 s` | OOS replay does not recover timing/rate deficiency |
| Simple visual first-derivative velocity observation | CLOSED_NEGATIVE | visual velocity RMSE `0.156/0.166 m/s`, P95 `0.254/0.277 m/s`; CA output worsens | Polynomial pose differentiation closed |
| Raw-image framewise / joint image-space velocity/twist | CLOSED_NEGATIVE | best horizontal velocity remains about `0.152 m/s` RMSE; joint and framewise routes both frozen NOT_SUPPORTED | Do not retune W/loss/regularization |
| VehicleOdometry translational velocity-assisted camera motion | CLOSED_NEGATIVE for readiness | motion layer itself improved to about `0.081 m/s` RMSE, but downstream CA endpoint remained `0.168–0.173 m/s` RMSE and failed source gate | Source-level positive evidence retained, downstream readiness route closed |
| VehicleOdometry angular-rate attitude history | CLOSED_NEGATIVE | relative-rotation error worsened by about `1.23x` | Closed |
| VehicleAttitude historical relative attitude | CLOSED_NEGATIVE | pooled/oldest material ratios about `0.999` | Closed |
| SensorCombined native-time gyro attitude history | CLOSED_NEGATIVE | coverage `99.59%`, but pooled/oldest improvement only about `0.857/0.855`, above required `0.75` | Closed |
| VehicleAngularVelocity source | BLOCKED_BY_CONTRACT | independent source/export exists; runtime candidate coverage `99.8935%`, but capture max gap `1.016 s` violates frozen source contract and no physical score is authorized | Not an OPEN_CANDIDATE; also targets attitude history rather than dominant deck-velocity information |
| Visual-inertial relative rotation | CLOSED_NEGATIVE | VI0 worsens raw relative-rotation error; oracle decomposition identifies raw Board historical orientation as dominant | Closed |
| Causal multi-frame Board orientation | CLOSED_NEGATIVE | design three gates PASS, but source-complete rigid held-out candidate coverage `508/514=98.8327%<99%` | Route formally closed; no fallback/tuning based on held-out failure |
| Ideal same-sample deck-velocity observation | POSITIVE_BUT_INCOMPLETE | with `sigma_v=0.10 m/s`, acceleration RMSE falls to about `0.083/0.086 m/s^2`, best lag `0.15 s`, material recovery PASS | Strongest information upper bound; GT-only, not a runtime source |
| Constrained-oracle structural control headroom / short preview | POSITIVE_BUT_INCOMPLETE | `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS`; H=`0.20 s` shared/full-future about `99.2%/100%` | Proves controller can exploit timely information; does not provide it |
| Other currently recorded runtime source materially distinct from above | INFRASTRUCTURE_ONLY / NONE | current recorder already exposes raw image/camera_info, VehicleOdometry, VehicleAttitude, SensorCombined, VehicleAngularVelocity, and 5 Hz deck GNSS; each relevant family is classified above | No additional recorded source qualifies as a distinct untested readiness candidate |

## Strongest positive evidence

Two results dominate the remaining architecture decision.

First, constrained-oracle feasibility proves the frozen acceleration/slew limits are not the fundamental blocker. Full-future INNER feasible cohorts exist in both dynamic design scenarios, and a shared-sequence preview of only `0.20 s` recovers almost all of them.

Second, the ideal same-sample deck-velocity observation with realistic `0.10 m/s` noise scale materially removes acceleration lag and sharply improves shared feasibility. This directly identifies timely deck first-derivative information as the highest-value missing input.

## Strongest negative evidence

All existing ways of deriving that first derivative from the current production information path have failed at architecture level:

- 5 Hz deck GNSS is accurate in value but too stale/sparse;
- fixed-lag OOS insertion does not remove the lag;
- simple visual pose differentiation is too noisy;
- framewise and joint raw-image twist estimation remain around `0.15 m/s` RMSE;
- existing DeckMotion CA/KF/innovation/model-class changes do not synthesize the missing information;
- attitude-history improvements do not directly solve deck velocity, and their evaluated branches are negative or contract-blocked.

Therefore another gain/window/noise/timing-offset sweep on these same branches would be unsupported.

## Selected next direction

No existing runtime route qualifies as `OPEN_CANDIDATE`, so this audit intentionally does not select an already-implemented estimator for promotion.

The next stage must instead define a **new visual deck-velocity measurement architecture** with a genuinely distinct temporal information path. The architecture must estimate deck first derivative directly from temporally persistent image evidence rather than differentiating independent per-frame PnP poses or retuning the existing DeckMotion CA state model.

A suitable theory/build stage should compare candidate measurement principles such as temporally tracked Board-corner motion / optical-flow-like correspondence with metric scale and camera-motion compensation. This audit does not authorize implementation yet; the next plan must first prove that the proposed measurement is distinct from the already-failed framewise/joint PnP-derivative families and specify a no-GT runtime data path.

## Required next-stage boundary

Before code, the next stage must freeze:

```text
measurement observable                  = deck horizontal velocity in local NED
runtime inputs                          = raw image + camera_info + PX4 runtime pose/motion only
Ground Truth in candidate generation    = forbidden
per-frame independent PnP differentiation as final measurement = forbidden
existing closed estimator retuning      = forbidden
safe-altitude only                      = yes
production source switch                = no until offline/design gate passes
```

The theory/build document must define metric reconstruction, temporal correspondence, camera-motion compensation, causality, timestamp semantics, degeneracy handling, coverage gate, source RMSE/P95 gate, held-out separation, and downstream DeckMotion/readiness qualification order.

## Acceptance result

```text
all mandatory route families classified       = PASS
frozen NOT_SUPPORTED branches not reopened    = PASS
existing OPEN_CANDIDATE selected               = NO
explicit no-route result                       = PASS
new architecture direction identified          = PASS
GT/runtime safety boundary preserved           = PASS
dynamic descent/contact remains locked         = PASS
```

Final audit classification:

```text
NO_ADMISSIBLE_EXISTING_RUNTIME_ROUTE_FOUND
NEXT_ARCHITECTURE = TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT
```

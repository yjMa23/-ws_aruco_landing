# Dynamic Landing Readiness Remaining-Route Audit Plan

## 1. Goal

The current traditional baseline remains blocked before dynamic descent because online Landing Window readiness has not reached the frozen `1.00 s` dwell under the `0.15 m / 0.15 m/s` horizontal position / relative-speed safety bounds.

A long sequence of estimator-local rescue branches has now been frozen as supported, partial, blocked, or not supported. The latest source-complete causal multi-frame Board-orientation route also closed on held-out source coverage.

This stage therefore does not propose another estimator immediately. It answers one question:

> Given all current frozen evidence, what is the single highest-value still-admissible route toward Dynamic Landing Readiness closure, and which routes are already closed strongly enough that they must not be reopened without new independent evidence?

## 2. Scope

Read-only evidence audit only. Use committed repository documentation and existing result artifacts.

Mandatory evidence sources:

- `docs/reference/SYSTEM_OVERVIEW.md`
- `docs/plans/NEXT_DEVELOPMENT_PLAN.md`
- `docs/results/DATA_PROVENANCE.md`
- dynamic-readiness structural/control result documents
- fixed-lag innovation / Landing Window result documents
- DeckMotion acceleration / velocity source result documents
- visual first-derivative / image-space / attitude-history result documents
- latest source-complete causal multi-frame Board-orientation result

No new SITL, Bag, seed, Ground-Truth experiment, controller run, or production source switch is authorized.

## 3. Frozen safety/readiness criteria

Do not alter:

```text
horizontal error bound                  = 0.15 m
relative-speed bound                    = 0.15 m/s
readiness dwell                         = 1.00 s
Safety Gate                             = mandatory PASS
GT false-open transition count          = 0
Ground Truth runtime/controller usage   = forbidden
relative/final descent                  = disabled
contact                                 = disabled
NAV_LAND                                = forbidden
automatic Disarm                        = forbidden
```

## 4. Audit classification

Every route must be placed into exactly one class:

```text
CLOSED_NEGATIVE
  Frozen design/held-out/architecture-level negative evidence is sufficient.

POSITIVE_BUT_INCOMPLETE
  A material positive upper-bound/source/control result exists, but no production-safe-altitude qualification yet closes readiness.

INFRASTRUCTURE_ONLY
  Recording/export/build path exists but no source-quality evidence supports runtime use.

BLOCKED_BY_CONTRACT
  Route may have numerical promise, but a frozen source/provenance/safety contract prevents promotion.

OPEN_CANDIDATE
  Not contradicted by existing negative evidence, causal/runtime-observable, implementable without GT, and directly relevant to the current readiness blocker.
```

A route cannot be `OPEN_CANDIDATE` merely because it has not been tried. It must have positive evidence or a clearly distinct information source/architecture not covered by existing failures.

## 5. Mandatory candidate families

At minimum classify:

1. fixed-lag innovation reconstructed velocity used as a Landing Window hard guard;
2. fixed-lag innovation control-authority route;
3. position-only/current-innovation DeckMotion CA rescue;
4. Singer / alternate acceleration model class;
5. production quadratic-fit acceleration preview;
6. underlying CA-KF K0 / causal jerk forecast;
7. raw 5 Hz deck GNSS velocity;
8. fixed-lag/OOS GNSS velocity;
9. simple visual first-derivative velocity observation;
10. raw-image framewise / joint image-space velocity/twist routes;
11. VehicleOdometry translational velocity-assisted camera motion;
12. VehicleOdometry angular-rate attitude-history route;
13. VehicleAttitude historical-relative-attitude route;
14. SensorCombined native-time gyro route;
15. VehicleAngularVelocity source route;
16. visual-inertial relative-rotation route;
17. causal multi-frame Board-orientation route;
18. ideal same-sample deck-velocity observation upper bound;
19. constrained-oracle structural control headroom / short-preview evidence;
20. any still-recorded runtime source that is materially distinct from the above and not already covered by a negative result.

## 6. Selection rule

Select at most one next route.

The selected route must satisfy all:

```text
causal/runtime-observable                = yes
GT required in production                = no
not already CLOSED_NEGATIVE              = yes
not only an infrastructure possibility   = yes
addresses current readiness bottleneck   = directly
minimal production footprint             = preferred
safe-altitude qualification possible     = yes
```

Priority order:

1. route with existing positive causal/source evidence closest to the ideal deck-velocity upper bound;
2. route that adds genuinely new first-derivative information rather than retuning the same position-only CA family;
3. route with recorder/runtime support already available;
4. route requiring the smallest production change and easiest exact replay/same-input isolation.

## 7. Required output

Create `docs/results/DYNAMIC_LANDING_READINESS_REMAINING_ROUTE_AUDIT.md` containing:

- current final-goal gap;
- open/closed matrix;
- strongest positive and strongest negative evidence;
- one selected next route, or an explicit `NO_ADMISSIBLE_ROUTE_FOUND` conclusion;
- why the selection is not contradicted by prior frozen results;
- exact next-stage implementation/qualification boundary;
- what remains locked.

Synchronize:

- `docs/reference/SYSTEM_OVERVIEW.md`
- `docs/plans/NEXT_DEVELOPMENT_PLAN.md`
- `docs/results/DATA_PROVENANCE.md`

## 8. Acceptance gate

Pass only if:

```text
all mandatory candidate families classified      = yes
no frozen NOT_SUPPORTED route silently reopened  = yes
one route selected or explicit no-route result    = yes
selection backed by committed evidence            = yes
GT/runtime safety boundary preserved              = yes
dynamic descent/contact remains locked            = yes
```

## 9. Stop rule

Do not in this stage:

- change code or YAML;
- add a new estimator/controller implementation;
- rerun old experiments;
- generate new SITL data;
- change readiness thresholds/dwell;
- reinterpret Ground Truth as a runtime source;
- reopen the causal multi-frame Board-orientation route by adding fallback/tuning based on the held-out failure;
- enable any descent/contact/Land/Disarm capability.

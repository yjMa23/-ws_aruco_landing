# Temporally Persistent Visual Deck-Velocity Measurement Architecture Plan

## 1. Goal

The remaining-route audit froze:

```text
NO_ADMISSIBLE_EXISTING_RUNTIME_ROUTE_FOUND
NEXT_ARCHITECTURE = TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT
```

The strongest positive evidence is that legal control has structural headroom and that a sufficiently accurate, timely deck horizontal-velocity observation materially removes acceleration lag. Existing per-frame PnP differentiation, joint constant-twist/constant-acceleration image-space solvers, 5 Hz GNSS/OOS velocity, estimator-local CA/KF/innovation/model retuning, and attitude-history rescue routes are already closed or contract-blocked.

This stage must therefore define a genuinely distinct measurement architecture before any implementation.

The stage answers:

> Can the project define a causal, runtime-observable deck horizontal-velocity measurement from temporally persistent raw-image evidence, with metric scale and UAV/camera ego-motion compensation, that is structurally distinct from differentiating independently solved per-frame PnP poses and from the already-failed joint image-space twist routes?

## 2. Scope

Theory/build only. No implementation, no new SITL, no new Bag, no parameter tuning, no production source switch.

Use repository code/config and already-recorded raw-image design/held-out evidence only to verify available inputs and module boundaries.

Required architecture documents:

```text
docs/reference/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT.md
docs/reference/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_BUILD.md
```

## 3. Required distinction from closed routes

The architecture must explicitly prove that its primary temporal measurement is not:

- independently solving a complete Board pose in every image and differentiating the resulting pose sequence;
- fitting a constant-twist or constant-acceleration Board trajectory by repeatedly reprojecting every raw corner over a trailing window using the same state parameterization as the closed joint image-space solvers;
- another gain/window/loss/regularization sweep of those routes;
- a hidden Ground-Truth or future-trajectory source.

The allowed new information primitive is **temporal correspondence of the same physical Board image features across frames**. Per-frame detector/PnP may be used only for initialization, scale/plane anchoring, correspondence identity, or fail-closed reinitialization, not as the final velocity measurement being numerically differentiated.

## 4. Required theory content

The theory document must freeze:

1. Problem definition and observable: deck horizontal velocity in local NED, units m/s.
2. Coordinate frames: camera optical, body FRD, local NED, Board/deck frame.
3. Image timestamp semantics and causality.
4. Runtime inputs and forbidden inputs.
5. Temporal feature identity / correspondence model.
6. Metric scale recovery and planar-Board geometry use.
7. Camera/UAV ego-motion compensation using production-observable PX4 state only.
8. Mathematical relation from image feature motion to relative Board/deck velocity.
9. How deck velocity is transformed into local NED.
10. Initialization/reinitialization rules.
11. Degeneracy and observability conditions.
12. Outlier/fail-closed conditions.
13. What state is estimated and what is intentionally not estimated.
14. Why the measurement is distinct from existing closed PnP-difference / joint-twist architectures.
15. Ground-Truth boundary.
16. Safety boundary.

## 5. Required build content

The build document must freeze:

- exact existing raw topics/config inputs;
- existing helper code to reuse and code paths that must not be modified;
- minimal new offline module/script landing points;
- data flow from raw image to correspondence to metric relative velocity to local-NED deck velocity;
- design and held-out Bag separation;
- deterministic/replay requirements;
- tests before physical scoring;
- fail-closed source contract;
- pre-registered design qualification gates;
- pre-registered held-out promotion gates;
- downstream DeckMotion/readiness order if and only if held-out source qualification passes.

## 6. Frozen qualification philosophy

The theory/build stage must choose one primary measurement formulation and no tunable family sweep.

The next implementation stage, if authorized, should use the existing source-complete raw design/held-out pair when possible:

```text
design:
results/runtime_attitude_source_capture_20260902/combined_s1

held-out:
/var/tmp/ws_aruco_landing_capture/causal_multiframe_board_orientation_heldout_capture_20260902/rigid_body_motion_s1
```

No held-out result may choose a window, threshold, optical-flow parameter, detector variant, smoothing coefficient, or source blend.

## 7. Minimum proposed source gates to freeze in theory/build

The documents must justify and freeze exact values before implementation. At minimum they must cover:

```text
candidate coverage
finite output coverage
future-frame usage count = 0
feature identity/correspondence validity
camera-motion support validity
metric-scale/plane validity
source RMSE
source P95
best-lag / endpoint-time semantics
chronological stability
```

The source-quality target must be meaningfully better than the already-failed visual-velocity families and relevant to the ideal deck-velocity upper-bound evidence. It may not be relaxed after seeing held-out data.

## 8. Acceptance gate for this stage

Pass only if both architecture documents:

```text
are complete and mutually consistent
use only runtime-observable causal inputs
prove a distinct temporal information primitive
specify exact coordinate/time/math contracts
freeze one implementation formulation
freeze design/held-out and exact source gates
preserve GT leakage = 0 in candidate generation
preserve production source switch = disabled
preserve dynamic descent/contact lock
```

If the theory cannot establish a genuinely distinct observable from the existing closed image-space routes, classify:

```text
TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE_NOT_JUSTIFIED
```

and do not implement it.

If it can, classify:

```text
TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION
```

## 9. Stop rule

Do not in this stage:

- write estimator/controller production code;
- add ROS subscriptions/topics/messages;
- run SITL;
- inspect held-out physical error for parameter selection;
- use GT in measurement generation;
- reopen closed PnP-difference/joint-twist routes;
- change Landing Window thresholds/dwell;
- enable relative/final descent, contact, `NAV_LAND`, or automatic Disarm.

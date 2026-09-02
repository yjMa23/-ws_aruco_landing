# Tracked Board Optical-Flow Deck-Velocity Implementation and Qualification Plan

## 1. Goal

Implement the frozen architecture from commit `25c6f8d` as an offline-only evaluator and determine whether it passes the pre-registered design source-quality gate without changing any source parameter after observing physical error.

## 2. Allowed changes

Only:

```text
scripts/evaluate_tracked_board_optical_flow_deck_velocity.py
src/aruco_precision_landing_cpp/test/test_tracked_board_optical_flow_deck_velocity.py
CMake/test registration if required
docs/results/TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_QUALIFICATION.md
document synchronization
```

No production detector/controller/YAML/topic/state-machine/SITL changes.

## 3. Frozen implementation

Implement exactly the theory/build contract from:

```text
docs/reference/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT.md
docs/reference/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_BUILD.md
```

No parameter family or tuning is authorized.

## 4. Validation order

1. Add deterministic math/tracking/qualification regression tests first.
2. Implement minimal evaluator until targeted tests PASS.
3. Verify prior related raw-image/joint evaluator tests still PASS.
4. Run design only on:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

5. Candidate generation must finish before Ground Truth load.
6. Apply frozen design gates:

```text
raw sensor-input contract PASS
future image/odometry use = 0
coverage >=95%
finite output =100%
horizontal RMSE <=0.10 m/s
horizontal P95 <=0.20 m/s
abs(best lag) <=0.05 s
pixel residual P95 <=2.0 px
5/5 chronological blocks evaluable
worst block RMSE <=0.12 m/s
```

7. If any design gate FAILS, freeze `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`, do not physically score held-out, synchronize docs, run full regression, and commit.
8. Only if design PASS may the same evaluator/parameters access the source-complete rigid held-out and apply identical gates.

## 5. Stop rules

Do not:

- tune KLT settings, FB threshold, dt bounds, minimum tracks, rank/condition gate;
- add robust loss/outlier residual pruning;
- change current PnP or camera-motion source;
- use GT to initialize/correct candidates;
- run new SITL or seeds;
- switch production source;
- alter Landing Window thresholds/dwell;
- enable descent/contact/NAV_LAND/Disarm.

## 6. Completion

The stage ends only after result classification, targeted/full regression, synchronized `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, and a Git commit.

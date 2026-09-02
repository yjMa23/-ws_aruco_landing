# Frame-Pair Interval Camera-Twist Visual Deck-Velocity Architecture Plan

## Goal

Design a causal visual deck-velocity source whose camera-motion compensation uses exactly the same previous-to-current image interval as the KLT optical-flow observation.

This stage is theory/build only. No evaluator or production code is authorized until the theory/build checkpoint is committed.

## Motivation

The frozen current-time instantaneous source reached RMSE/P95 `0.105894/0.190690 m/s`, but its residual oracle froze `INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_MODEL_INCONSISTENT`: physical current-endpoint angular twist is not a valid positive control for a trailing frame-pair image-flow quantity.

The next architecture must therefore align camera twist and visual flow temporally without reconstructing historical absolute camera pose.

## Frozen data boundary

Runtime inputs may use only:

```text
raw previous/current image + CameraInfo
saved Board calibration / detector config
current production-style Board PnP metric geometry
VehicleOdometry records already released by the current image
odometry timing provenance
frozen camera extrinsic
```

Ground Truth is offline scoring only after candidate freeze.

## Required theory decisions

Freeze before implementation:

1. exact frame/coordinate conventions for body velocity, body angular rate and camera lever arm;
2. frame-pair interval support construction `[t_prev,t_cur]`;
3. receipt/sample-time causality and reset/gap fail-closed rules;
4. interval-average camera linear velocity and angular velocity formulas;
5. treatment of start/end support without using any sample after `t_cur`;
6. image-motion equation and sign convention;
7. output measurement sample time and release time;
8. rank/condition and finite-data fail-closed policy;
9. design/held-out gates and stop rule.

## Architecture boundary

The new source must not:

- reconstruct previous absolute camera pose;
- finite-difference two mapped camera poses;
- tune gain/bias/time offset on `combined_s1`;
- smooth the output after observing design error;
- change KLT/PnP/rank/condition thresholds;
- use Ground Truth in runtime candidate generation.

## Intended distinction

The only new temporal primitive is a causal frame-pair average of camera twist computed from already-released VehicleOdometry motion samples. The average is inserted directly into the image-motion equation.

This is distinct from:

- failed position-difference camera motion;
- failed coherent historical SE(3) pose reconstruction;
- failed latest-prior current-time instantaneous twist.

## Safety boundary

No production source switch, Landing Window/state-machine change, new SITL/seed, dynamic descent/contact, `NAV_LAND`, or automatic Disarm is authorized.

## Stage completion

Complete exact theory/build/reference/result docs, synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md` and `DATA_PROVENANCE.md`, run documentation/static checks, and Git commit. Only then may a separate implementation/qualification plan be created.

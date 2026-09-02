# Instantaneous Camera-Twist Compensated Visual Deck-Velocity Architecture Plan

## Goal

Design a runtime-observable deck-velocity source that uses adjacent raw-image Board correspondences while avoiding every camera-motion construction already closed:

- no finite difference of two mapped camera poses;
- no historical camera-pose reconstruction by SE(3) interval integration;
- no translation-only or rotation-only source splice;
- no Ground Truth runtime correction.

The new information path must place a coherent instantaneous camera twist directly inside the image-motion equation.

## Frozen evidence

The predecessor tracked KLT source fails at `0.172329/0.299951 m/s` RMSE/P95. Physical full camera-motion C0 recovers to `0.036964/0.052177 m/s`, while translation-only and rotation-only physical substitutions fail individually. The coherent interval-integration runtime source also fails strongly (`0.218933/0.369085 m/s` camera-motion RMSE/P95; tracked velocity `0.217277/0.361743 m/s`).

Therefore historical camera pose reconstruction is closed. The remaining admissible formulation is an instantaneous image kinematics equation with camera linear/angular twist treated as known runtime input.

## Work in this stage

1. Audit existing camera extrinsic convention, VehicleOdometry pose/velocity/angular-rate frames, mapped timing helpers and KLT geometry.
2. Freeze exact image-motion equation and signs.
3. Freeze camera lever-arm velocity construction from the same motion sample.
4. Freeze measurement/release timestamp semantics and causal interpolation rules.
5. Freeze degeneracy/fail-closed conditions.
6. Freeze design-only scoring and held-out isolation.
7. Write theory, build and architecture result documents.
8. Synchronize `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, and `DATA_PROVENANCE.md`.
9. Commit the completed theory/build stage before any evaluator implementation.

## Data and safety boundary

Theory/build may inspect repository code/config/docs and existing `combined_s1` provenance only. No new SITL, Bag, production code/config, Landing Window/state-machine change, dynamic descent/contact, `NAV_LAND`, or automatic Disarm is authorized.

Reserved rigid held-out must not be read in this stage.

## Exit condition

The stage is complete only when the instantaneous camera-twist formulation is mathematically explicit, causally implementable from current runtime sources, quantitatively pre-registered, documented, and committed. Implementation starts only in a later plan/commit.

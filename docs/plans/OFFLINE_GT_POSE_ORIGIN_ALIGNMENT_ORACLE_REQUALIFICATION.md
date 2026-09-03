# Offline GT Pose-Origin Alignment Contract and Oracle Re-qualification Plan

## Goal

Convert the qualified native simulator UAV GT **pose** into the project body/base-link origin semantics for offline evaluation only, then re-qualify the absolute Board projection and the downstream physical-flow/current-anchor oracle branches that depended on that pose.

The preceding audit froze:

```text
DECK_CAMERA_RELATIVE_Z_UAV_BODY_ORIGIN_MISMATCH_DOMINANT
```

on the same qualified `combined_s1` cohort:

```text
native relative-z vs runtime PnP RMS = 0.2457403324 m
legacy relative-z vs runtime PnP RMS = 0.0062959403 m
native-vs-legacy body z RMS          = 0.2381687170 m
Board-plane camera-z RMS             = 0.0019780611 m
```

This stage must repair only the **offline oracle pose-origin semantics**. It must not tune any calibration, change any production source, reinterpret native GT velocity/twist, or unlock landing authority.

## Frozen data and repository boundary

Read only the design episode:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

and source/config/model files committed at the plan checkpoint.

No new SITL/Bag. No rigid held-out access.

The native GT velocity/twist qualification remains independently frozen as:

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING
```

This stage changes only offline pose composition used by oracle geometry.

## Theory contract

### Frames

Use the project coordinate convention:

```text
N = local NED
B = UAV base_link_frd
O = native Gazebo OdometryPublisher pose origin
C = camera_optical
D = landing_deck
```

The native topic is:

```text
/simulation/uav/ground_truth_odometry
```

The project legacy body-pose oracle is:

```text
/simulation/uav/ground_truth_pose
```

### Committed model/body offset

`moving_deck_controller.cpp` derives the legacy UAV body pose from the Gazebo model pose by rotating and adding:

```text
uav_body_offset_model = [0, 0, +0.24] m
```

in Gazebo model/FLU convention before ENU->NED and FLU->FRD conversion.

The equivalent body-frame vector after converting to FRD is frozen as:

```text
r_OB^B = [0, 0, -0.24] m
```

because Gazebo `+z` is Up while FRD `+z` is Down.

No value may be estimated from the observed `0.246 m` discrepancy.

### Offline native-pose alignment

For an interpolated native pose `(p_NO^N, R_NB)`:

```text
p_NB_aligned = p_NO^N + R_NB * r_OB^B
R_NB_aligned = R_NB
```

with:

```text
r_OB^B = [0, 0, -0.24] m
```

The production camera extrinsic remains unchanged:

```text
r_BC^B = [0, 0, +0.14] m
```

so the aligned offline camera pose is:

```text
p_NC_aligned = p_NB_aligned + R_NB * r_BC^B
R_NC_aligned = R_NB * R_BC
```

The deck-relative pose is then recomputed from the same frozen deck GT:

```text
T_C_D_aligned = inv(T_N_C_aligned) * T_N_D
```

### Velocity/twist separation

Do not shift or re-derive native GT linear/angular velocity in this stage. A rigid origin shift would require the usual angular cross term for point velocity; that is outside the current pose-origin re-qualification and would conflate a previously qualified native twist contract with a new quantity.

Any branch that needs native velocity/twist must continue using its existing qualified velocity/twist source. Only pose-derived point geometry receives the aligned pose.

## Cohort and provenance replay

Use exactly the predecessor cohort:

```text
runtime origins   = 982
accepted identities = 15536
```

Before aligned scoring, replay all predecessor invariants:

```text
absolute-projection native KLT G0 RMS = 7.501279909495805 px
native relative-z RMS                  = 0.24574033240929496 m
runtime-current semantic mismatch      <= 1e-12
native-GT frame validation             = PASS
current detector identity failures     = 0
```

Aggregate replay tolerance for frozen scalar predecessors:

```text
1e-9
```

Failure classification:

```text
OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_PROVENANCE_MISMATCH
```

## A0 — static pose-origin contract qualification

At each of the same 982 current-image times:

1. strict-interpolate native GT;
2. apply the fixed `r_OB^B=[0,0,-0.24] m` alignment;
3. interpolate the legacy project UAV body pose;
4. compare aligned-native and legacy body pose.

Report:

```text
position x/y/z/norm RMS/P95/max
orientation angle RMS/P95/max
unaligned-vs-legacy norm RMS
aligned/unaligned norm RMS ratio
```

Frozen alignment gates:

```text
coverage                                >= 99%
aligned-vs-legacy position norm RMS      <= 0.05 m
aligned-vs-legacy z RMS                  <= 0.01 m
aligned-vs-legacy orientation RMS        <= 0.002 rad
aligned/unaligned position norm RMS      <= 0.25
```

These tolerances are intended to establish semantic equivalence despite independent publisher sampling/interpolation; they are not camera-calibration accuracy gates.

Failure classification after provenance passes:

```text
OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_CONTRACT_NOT_SUPPORTED
```

## A1 — absolute Board projection re-qualification

Recompute the exact predecessor absolute projection observations, changing only native UAV pose origin from `O` to aligned `B`.

Score aligned GT projection against both current detector and current KLT pixels. Preserve the existing runtime PnP positive control unchanged.

Required reports:

```text
aligned GT detector RMS/P95/worst-block
aligned GT KLT RMS/P95/worst-block
aligned GT vs runtime PnP relative rotation RMS
aligned GT vs runtime PnP relative translation norm and x/y/z RMS
runtime PnP positive control replay
```

Frozen absolute-oracle gates reuse the existing positive-control envelope:

```text
aligned detector RMS             <= 1.0 px
aligned detector P95             <= 2.0 px
aligned detector worst-block RMS <= 1.5 px
```

The runtime PnP positive control must continue to pass the same gates.

If the alignment contract passes but aligned absolute projection does not, freeze:

```text
OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_SUPPORTED_ABSOLUTE_ORACLE_NOT_QUALIFIED
```

Do not fit any residual translation or timing offset in this stage.

## A2 — current-anchor relative-motion re-qualification

Re-run the current-anchor physical relative-motion branch on the same frame pairs, but use aligned native pose for previous/current camera positions while preserving:

```text
current measured KLT anchor
runtime PnP current 3D points
same deck GT
same native GT attitude
same identity set
same solve path
```

The predecessor current-anchor branch must first replay before the aligned branch is interpreted.

Report aligned current-anchor:

```text
measured-vs-physical differential RMS/P95 px
horizontal deck-velocity RMSE/P95/worst-block m/s
coverage and all failure counts
```

Frozen downstream accuracy gates:

```text
velocity RMSE             <= 0.10 m/s
velocity P95              <= 0.20 m/s
worst 5-block RMSE        <= 0.12 m/s
coverage                  >= 99%
```

The differential pixel result is descriptive here; do not create a new post-hoc pixel threshold.

## A3 — physical-flow positive-control re-qualification

Recompute the same-corner fully physical frame-pair flow using aligned previous/current native pose origins and the same deck GT. Feed that flow through the existing runtime geometry/solve path used by the predecessor F0 physical-flow positive control.

Report:

```text
physical-flow velocity RMSE/P95/worst-block
coverage
projection/identity/solve failures
```

Reuse the same frozen accuracy gates:

```text
RMSE       <= 0.10 m/s
P95        <= 0.20 m/s
worst block <= 0.12 m/s
coverage   >= 99%
```

If A0 and A1 pass but either A2 or A3 fails, freeze:

```text
OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ABSOLUTE_ORACLE_SUPPORTED_DOWNSTREAM_REQUALIFICATION_LIMITED
```

## Success classification

Only if provenance, A0, A1, A2 and A3 all pass:

```text
OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ORACLE_REQUALIFIED
```

This means the offline physical geometry oracle is again authorized for **design-set diagnosis only**. It does not authorize Ground Truth in production or held-out access.

## Test-first implementation

1. Commit this plan before code or aligned scoring.
2. Add unit tests first for:
   - FRD body-origin shift composition;
   - orientation invariance;
   - non-level attitude rotation of the `-0.24 m` vector;
   - alignment material gates and classification precedence.
3. Preserve initial module-missing failure before implementation.
4. Implement one offline qualification script; do not add a production helper or runtime subscription.
5. Reuse existing runtime-origin generation, GT loaders, interpolation, Board calibration, projection and solve functions instead of creating a parallel detector/KLT path.
6. Perform exactly one formal aligned scoring invocation on `combined_s1` after tests pass.
7. Do not access rigid held-out regardless of result.
8. Synchronize result plus `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root README and package README.
9. Run targeted predecessor regressions, fresh full workspace build/test and `git diff --check`.
10. Commit the completed stage and verify a clean worktree.

## Expected code/document footprint

Planned additions only:

```text
scripts/qualify_offline_gt_pose_origin_alignment_oracle.py
src/aruco_precision_landing_cpp/test/test_offline_gt_pose_origin_alignment_oracle.py
docs/results/OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ORACLE_REQUALIFICATION.md
```

Planned wiring/synchronization:

```text
src/aruco_precision_landing_cpp/CMakeLists.txt
README.md
src/aruco_precision_landing_cpp/README.md
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/results/DATA_PROVENANCE.md
```

No production controller/config/model file is planned to change.

## Decision boundary after this stage

- If full re-qualification passes, continue runtime visual-flow architecture selection using the corrected offline oracle, with a separately saved/committed plan before any new design.
- If A0 fails, audit native OdometryPublisher/model-origin semantics more directly; do not invent another constant correction.
- If A0 passes but A1 fails, diagnose only the residual absolute oracle x/y/timing/source semantics before further visual-flow decisions.
- If A1 passes but A2/A3 fails, isolate the downstream frame-pair/velocity interaction while keeping the corrected absolute pose contract frozen.

## Safety boundary

No Ground Truth enters production. No held-out access, new SITL/Bag, camera-extrinsic tuning, Board/deck calibration tuning, production source switch, Landing Window authority, dynamic descent/contact, `NAV_LAND`, or automatic Disarm.

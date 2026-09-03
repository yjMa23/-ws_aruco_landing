# Corrected-Oracle Runtime Camera Linear-Velocity Source Re-qualification Plan

## Goal

Re-evaluate the currently recorded runtime-only camera linear-velocity sources against the corrected camera point-velocity oracle, then score each source inside the same measured-KLT instantaneous deck-velocity branch.

The preceding decomposition froze:

```text
CORRECTED_CAMERA_TWIST_LINEAR_DOMINANT
```

with:

```text
B0 runtime camera linear RMSE branch = 0.1057151 m/s
L0 corrected camera linear branch    = 0.0631551 m/s
C0 full corrected twist branch       = 0.0611070 m/s
```

The next question is therefore whether an already recorded runtime-only linear source can recover the L0 headroom without changing angular rate, rotation anchor, visual measurement, or metric geometry.

## Frozen data and safety boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag. No rigid held-out access. No production source or parameter modification.

## Corrected physical reference

The source accuracy reference is the corrected physical camera point velocity:

```text
v_C^N = v_O^N + R_NB (omega_B x r_OC^B)
```

with:

```text
r_OC^B = [0, 0, -0.10] m
```

This replaces the old uncorrected source-scoring reference that treated native linear velocity as though it already belonged to the project body/base-link origin.

## Runtime sources

### VO0 — existing VehicleOdometry-derived camera linear velocity

Use exactly the current B0 source:

```text
VehicleOdometry NED linear velocity
+ runtime VehicleOdometry attitude
+ runtime body angular rate
+ production camera lever arm r_BC=[0,0,+0.14] m
```

Selection is the same causal latest-prior record already used by B0.

### VLP0 — VehicleLocalPosition-derived camera linear velocity

Use the existing causal PX4->ROS mapper for:

```text
/fmu/out/vehicle_local_position_v1
```

At each current image time:

```text
latest released VLP velocity in local NED
+ the same selected VehicleOdometry attitude/angular rate used by B0
+ production camera lever arm r_BC=[0,0,+0.14] m
```

No future VLP message may be used.

### L0 — corrected physical positive control

Use corrected physical camera linear velocity with runtime angular rate and runtime rotation anchor. This must exact replay:

```text
RMSE/P95/worst = 0.06315513244815396 / 0.13490268169644953 / 0.07018615656882701 m/s
best lag       = 0 s
```

L0 is GT-assisted and never a runtime candidate.

## Frozen common branch inputs

All VO0/VLP0/L0 branches keep identical:

```text
measured KLT previous/current normalized endpoints
runtime PnP current metric corner geometry
runtime PnP Board origin
runtime camera angular rate
runtime rotation_ned_camera
same instantaneous solve
```

Only `camera_velocity_ned_mps` changes.

## Source-accuracy scoring

For each source on common current-image support compare candidate camera linear velocity against corrected physical `v_C^N`.

Report horizontal error:

```text
coverage
RMS/P95/max m/s
mean source age
P95/max source age
future-use count
```

Frozen source-quality gate:

```text
coverage >= 99%
RMS      <= 0.08 m/s
P95      <= 0.15 m/s
future-use count = 0
```

The `0.08/0.15 m/s` gates are frozen before corrected scoring and are intentionally separate from deck-velocity output gates.

## Deck-velocity candidate gates

A runtime-only source is eligible for later held-out planning only if its measured-KLT branch satisfies:

```text
coverage                  >= 99%
RMSE                      <= 0.10 m/s
P95                       <= 0.20 m/s
worst 5-block RMSE        <= 0.12 m/s
best |lag|                <= 0.05 s
future-use count          = 0
mapping/reset/solve failure = 0
```

## Material improvement over VO0/B0

VLP0 is materially preferable only if:

```text
VLP0_RMSE / VO0_RMSE <= 0.80
and
VO0_RMSE - VLP0_RMSE >= 0.02 m/s
```

Source-error material comparison uses the same `0.80` ratio and `0.02 m/s` absolute decrease.

## Provenance replay

Before interpretation require:

```text
origin count = 982
VO0 deck-velocity RMSE/P95 = 0.10571510980393603 / 0.20997900353908514 m/s
VO0 lag/worst              = -0.05 / 0.12400356513940498
L0 deck-velocity RMSE/P95  = 0.06315513244815396 / 0.13490268169644953 m/s
L0 lag/worst               = 0 / 0.07018615656882701
native-GT corrected reference-point qualification = PASS
```

Failure:

```text
CORRECTED_CAMERA_LINEAR_SOURCE_REQUALIFICATION_PROVENANCE_MISMATCH
```

## Classification precedence

1. provenance or L0 positive control failure:

```text
CORRECTED_CAMERA_LINEAR_SOURCE_REQUALIFICATION_PROVENANCE_MISMATCH
```

2. VO0 itself passes both corrected source-quality and deck-velocity gates:

```text
VEHICLE_ODOMETRY_CAMERA_LINEAR_SOURCE_SUPPORTED_FOR_HELDOUT_PLANNING
```

3. VO0 fails but VLP0 passes both gates and materially improves VO0:

```text
VEHICLE_LOCAL_POSITION_CAMERA_LINEAR_SOURCE_SUPPORTED_FOR_HELDOUT_PLANNING
```

4. VLP0 improves VO0 materially but still fails either absolute source/deck gate:

```text
VEHICLE_LOCAL_POSITION_CAMERA_LINEAR_SOURCE_PARTIAL_RESCUE
```

5. neither runtime source materially/absolutely rescues the linear subchannel:

```text
CORRECTED_CAMERA_LINEAR_RECORDED_RUNTIME_SOURCES_LIMITED
```

No held-out access occurs in this stage.

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add tests first for:
   - source horizontal-error scoring;
   - causal VLP selection/future-use rejection;
   - source-quality gate;
   - deck-velocity eligibility gate;
   - classification precedence.
3. Preserve initial module-missing failure.
4. Reuse existing VLP mapper and B0 VehicleOdometry selection; do not create a second timestamp mapper.
5. Run one formal design scoring invocation on `combined_s1`.
6. Do not access rigid held-out.
7. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
8. Run targeted regressions, fresh full workspace build/test, `git diff --check`.
9. Commit completed stage and verify clean.

## Decision boundary after this stage

- If VO0 or VLP0 qualifies, save and commit a separate rigid held-out qualification plan before any held-out access or production switch.
- If both remain limited, the next stage must design the smallest runtime-only linear-velocity estimator from already recorded causal state, with a theory/build plan committed first. Candidate design must not use Ground Truth or tune against held-out.

## Safety boundary

No Ground Truth in production, no held-out, no new SITL/Bag, no KLT/ArUco/PnP tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.

# Corrected Physical-Flow Measured Differential Re-baseline and Runtime Visual Source Selection Plan

## Goal

Re-run the measured KLT / detector differential-flow diagnosis using the now-qualified corrected offline physical oracle, then decide whether the existing runtime KLT source, detector-to-detector source, or neither is the next runtime-only visual-flow candidate.

The authoritative offline physical contract is now frozen as:

```text
pose:     native model origin O -> project body/base-link B
velocity: native linear velocity at O -> body B -> camera C
```

with fixed model-derived offsets:

```text
r_OB^B = [0, 0, -0.24] m
r_BC^B = [0, 0, +0.14] m
r_OC^B = [0, 0, -0.10] m
```

The preceding diagnosis froze:

```text
CORRECTED_POSE_TWIST_REFERENCE_POINT_MISMATCH_DOMINANT_AND_REPAIRED_OFFLINE_ORACLE
```

and corrected physical positive controls:

```text
F0 corrected RMSE/P95/worst = 0.0594519 / 0.1055793 / 0.0682187 m/s
R0 corrected RMSE/P95/worst = 0.0594305 / 0.1051827 / 0.0681579 m/s
```

This stage must not reuse the old unaligned physical endpoint oracle as truth.

## Frozen data and safety boundary

Read only:

```text
/tmp/simulator_gt_velocity_capture_requalification_20260903/combined_s1
```

No new SITL/Bag. No rigid held-out access. No production parameter or source modification.

## Frozen cohort

Use the same design cohort:

```text
runtime origins       = 982
accepted Board corners = 15536
```

Current detector identities must again match accepted KLT tracks exactly by:

```text
(marker_id, corner_index)
```

Missing/duplicate identity count must be zero.

## Provenance replay

Before interpreting any new measurement-source branch, replay:

```text
corrected F0 RMSE/P95 = 0.05945189295361377 / 0.10557927329160083 m/s
corrected R0 RMSE/P95 = 0.05943049215684219 / 0.10518273814175351 m/s
aligned detector absolute projection RMS = 0.7886220059568877 px
```

and runtime-only B0 on the same 982-origin cohort:

```text
RMSE             = 0.1057151 m/s
P95              = 0.2099790 m/s
best lag         = -0.05 s
worst-block RMSE = 0.1240036 m/s
```

The exact numeric B0 values must be read from the evaluator output and compared at `1e-6` only where the historical result is documented to 7 digits; all machine-precision predecessor values keep `1e-9` tolerance.

Failure:

```text
CORRECTED_PHYSICAL_FLOW_REBASELINE_PROVENANCE_MISMATCH
```

## Corrected physical differential definition

For each accepted Board corner and frame pair:

```text
dq_measured = q_cur_measured - q_prev_measured
dq_detector = q_cur_detector - q_prev_detector
dq_physical = q_cur_corrected_physical - q_prev_corrected_physical
```

where corrected physical endpoints use:

```text
corrected O->B pose
unchanged deck GT
unchanged Board calibration
```

Report measured-minus-physical differential vector errors in both normalized image coordinates and pixels:

```text
E_KLT = dq_measured - dq_physical
E_DET = dq_detector - dq_physical
```

For pixel reporting, preserve the existing camera-info Jacobian/error conversion used by the prior differential diagnosis.

## Branches

### P0 — corrected physical positive control

```text
corrected physical endpoints
+ corrected physical camera twist O->B->C
+ runtime current metric geometry / solver
```

This must exact replay corrected F0.

### M0 — KLT measurement isolation

```text
measured seed-to-KLT differential
+ corrected physical camera twist O->B->C
+ runtime current metric geometry / solver
```

This is GT-assisted diagnosis only. It isolates the actual measured KLT flow after removing the old physical-oracle reference-point error.

### D0 — detector differential isolation

```text
previous detector seed -> current detector matched corner differential
+ corrected physical camera twist O->B->C
+ runtime current metric geometry / solver
```

This is also GT-assisted diagnosis only and directly re-tests whether detector-to-detector improves on KLT under the corrected oracle.

### B0 — current runtime KLT baseline

Existing runtime-only branch:

```text
measured seed-to-KLT differential
+ runtime VehicleOdometry camera twist
+ runtime PnP metric geometry
```

No behavior or parameter changes.

### RD0 — runtime detector candidate

Runtime-only source candidate:

```text
previous detector seed -> current detector matched corner differential
+ same runtime VehicleOdometry camera twist as B0
+ same runtime PnP metric geometry / solver
```

This is the only new runtime-only visual-source candidate scored in this stage. It is offline evaluation only; no production source switch is made.

## Frozen accuracy / causality / stability gates

For any runtime candidate to be eligible for later held-out qualification:

```text
coverage                  >= 99%
horizontal velocity RMSE  <= 0.10 m/s
horizontal velocity P95   <= 0.20 m/s
worst 5-block RMSE        <= 0.12 m/s
best |lag|                <= 0.05 s
future-use count          = 0
identity/undistort/solve failure = 0
```

The physical P0 positive control must also pass the same accuracy envelope.

## Material comparisons

### Visual measurement attribution

Measured KLT is material relative to corrected physical flow only if:

```text
P0_RMSE / M0_RMSE <= 0.80
and
M0_RMSE - P0_RMSE >= 0.02 m/s
```

### Detector improvement over KLT

Detector is material only if both diagnostic and runtime comparisons hold:

```text
D0_RMSE / M0_RMSE <= 0.80
M0_RMSE - D0_RMSE >= 0.02 m/s

RD0_RMSE / B0_RMSE <= 0.80
B0_RMSE - RD0_RMSE >= 0.02 m/s
```

and `RD0` passes all absolute runtime gates.

These gates are frozen before scoring.

## Classification precedence

1. provenance/corrected positive control fails:

```text
CORRECTED_PHYSICAL_FLOW_REBASELINE_PROVENANCE_MISMATCH
```

2. corrected P0 passes but KLT measurement is not materially worse than physical:

```text
CORRECTED_PHYSICAL_FLOW_KLT_MEASUREMENT_NOT_DOMINANT
```

3. KLT is material and detector materially improves both diagnostic and runtime branches while RD0 passes absolute gates:

```text
CORRECTED_PHYSICAL_FLOW_DETECTOR_RUNTIME_SOURCE_SUPPORTED_FOR_HELDOUT_PLANNING
```

4. KLT is material but detector does not materially improve:

```text
CORRECTED_PHYSICAL_FLOW_KLT_ERROR_CONFIRMED_DETECTOR_NOT_RESCUE
```

5. detector improves diagnostically but runtime RD0 remains outside absolute gates:

```text
CORRECTED_PHYSICAL_FLOW_DETECTOR_PARTIAL_RESCUE_RUNTIME_NOT_QUALIFIED
```

No held-out access occurs in any branch of this stage.

## Test-first implementation

1. Commit this plan before code/scoring.
2. Add unit tests first for:
   - corrected physical differential construction;
   - detector/current identity matching reuse;
   - material gates;
   - runtime eligibility gate;
   - classification precedence.
3. Preserve initial module-missing failure.
4. Reuse the corrected reference-point diagnosis helpers and current detector/KLT matching code.
5. Do not add a second raw-image detector or KLT implementation.
6. Run one formal design scoring invocation on `combined_s1` after tests pass.
7. Do not access rigid held-out regardless of result.
8. Synchronize result, `SYSTEM_OVERVIEW.md`, `NEXT_DEVELOPMENT_PLAN.md`, `DATA_PROVENANCE.md`, root/package README.
9. Run targeted regressions, fresh full workspace build/test and `git diff --check`.
10. Commit completed stage and verify clean.

## Decision boundary after this stage

- If RD0 qualifies, save/commit a separate held-out qualification plan before any rigid held-out access or production implementation.
- If KLT error remains material and detector is not a rescue, the next plan must design a different runtime-only visual differential source, likely exploiting Board rigidity/planarity rather than retuning KLT thresholds.
- If KLT is no longer material under the corrected oracle, move to the next non-visual interaction source identified by the re-baseline; do not preserve the old `MEASURED_VISUAL_FLOW_ERROR_DOMINANT` label by inertia.

## Safety boundary

No Ground Truth in production, no held-out, no new SITL/Bag, no KLT/ArUco/PnP parameter tuning, no production source switch, no Landing Window authority, no dynamic descent/contact, no `NAV_LAND`, no automatic Disarm.

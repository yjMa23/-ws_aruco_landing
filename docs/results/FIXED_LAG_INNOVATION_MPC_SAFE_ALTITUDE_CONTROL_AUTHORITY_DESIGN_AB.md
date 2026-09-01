# Fixed-Lag Innovation MPC Safe-Altitude Control-Authority Design A/B

## 1. Frozen conclusion

```text
FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_DESIGN_GATE_REJECTED
```

The pre-registered design Gate B failed. Held-out dynamic seed2/3 expansion is therefore prohibited for this control-authority route, and no coefficient, threshold, seed, scenario or gate may be tuned to rescue it.

This is a safe-altitude result only. Dynamic descent/contact, `NAV_LAND` and automatic Disarm remain locked.

## 2. Provenance

All four design runs were generated from the clean implementation commit:

```text
deb7818fb2e28cbb4ae34efa86003bd3b033679f
```

with:

```text
git_dirty = false
environment = marine
tracking.mode = PREDICTION_INFORMED_REFERENCE_MPC
velocity_feedforward_gain = 0.25
prediction-informed lookahead = 0.45 s
rendezvous altitude = 7.0 m
relative/final descent = disabled
terminal contact = disabled
```

Evidence directory:

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/
```

Design matrix:

```text
combined_s1_baseline
combined_s1_control
rigid_body_motion_s1_baseline
rigid_body_motion_s1_control
```

## 3. Active-control contract

Both control runs passed the Ground-Truth-free 27-field contract evaluator:

| Episode | records | candidate active | contract violations | selection mismatches | max per-axis candidate accel | max actual increment | candidate solve P95 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| combined s1 control | 600 | 600/600 | 0 | 0 | 1.500 m/s² | 0.2500000000000001 m/s² | 0.25652 ms |
| rigid s1 control | 600 | 600/600 | 0 | 0 | 1.500 m/s² | 0.2500000000000001 m/s² | 0.25470 ms |

For both episodes:

```text
Ground Truth runtime usage = 0
future horizontal twist runtime usage = 0
hard_gate_pass = true
```

So the design rejection is not caused by candidate command-contract leakage or solver failure.

## 4. Safe-altitude and Planar gates

| Episode | Safety | Planar Board | GT false-open | Notes |
| --- | --- | --- | --- | --- |
| combined s1 baseline | PASS | PASS | FAIL: 1 transition | GT relative-speed peak 0.24429 m/s in the 1.00 s dwell |
| combined s1 control | PASS | PASS | PASS: 0 transitions | online Landing Window did not open |
| rigid s1 baseline | PASS | PASS | PASS: 0 transitions | online Landing Window did not open |
| rigid s1 control | PASS | **FAIL** | PASS: 0 transitions | `diagnostic_frames_paired=false` |

The rigid control Planar failure is narrow but is still a frozen hard-gate failure:

```text
diagnostic frames = 1425
unpaired pose-source frames = 1
all other planar_board_gates = PASS
tracking source = PLANAR_BOARD_MULTI for 910/910 tracking frames
```

The corresponding baseline had `0` unpaired frames. The pre-registered Gate B requires Safety/Planar PASS, so this single failed gate is sufficient to stop held-out expansion. The run is not repeated to select a more favorable realization.

## 5. Closed-loop tracking metrics

### 5.1 Combined

```text
horizontal position RMSE: 0.12890 -> 0.11188 m   (-13.20%)
relative-velocity RMSE:   0.18154 -> 0.17787 m/s (-2.02%)
MPC fallback:             0 -> 0
MPC non-solved:           0 -> 0
MPC deadline miss:        0 -> 0
```

Formal GT-counterfactual readiness:

```text
0.69989 -> 0.70031 s
change = +0.00042 s
```

This is effectively no readiness improvement and remains below the frozen `1.00 s` requirement.

### 5.2 Rigid-body motion

```text
horizontal position RMSE: 0.13252 -> 0.11453 m   (-13.58%)
relative-velocity RMSE:   0.19077 -> 0.18172 m/s (-4.74%)
MPC fallback:             0 -> 0
MPC non-solved:           0 -> 0
MPC deadline miss:        0 -> 0
```

Formal GT-counterfactual readiness:

```text
0.50018 -> 0.80029 s
change = +0.30011 s
```

This satisfies the pre-registered `+0.25 s` design-value alternative, but it still does not reach `1.00 s` and cannot override the failed Planar gate.

## 6. Gate B decision

Frozen Gate B items:

```text
Safety/Planar PASS across both design candidates              FAIL
solver/nonfinite/deadline safety regression = 0             PASS
formal GT readiness improves in >=1/2 scenarios              PASS
neither scenario readiness regresses by >0.10 s              PASS
relative-speed RMSE regression >10% in either scenario       NO / PASS
>=1 scenario reaches 1.00 s or improves by >=0.25 s          PASS (rigid +0.30011 s)
```

Overall:

```text
DESIGN GATE B = FAIL
HELD-OUT SEED2/3 = NOT AUTHORIZED
```

## 7. Interpretation

The active fixed-lag velocity correction has real control-side value: both design episodes reduce horizontal-position and relative-velocity RMSE, and rigid-body readiness improves materially. However, it does not close the physical readiness gap in combined motion, neither candidate reaches the required 1.00 s formal readiness, and the rigid candidate fails the pre-registered Planar evidence-integrity gate.

Therefore this exact velocity-only control-authority route is not promoted further. The positive control-side effect may be used only as diagnosis evidence for a later separately planned structural candidate; it may not be used to justify held-out expansion or descent authorization.

## 8. Next allowed work

Do not rerun seed1 to search for a passing Planar realization and do not tune the fixed-lag coefficients/window.

The next useful stage is frozen-design diagnosis using only these four new design Bags plus already frozen evidence to determine why velocity-only active control improves rigid readiness but leaves combined readiness near 0.70 s. Any new candidate requires a separately saved and committed plan before implementation or new SITL.

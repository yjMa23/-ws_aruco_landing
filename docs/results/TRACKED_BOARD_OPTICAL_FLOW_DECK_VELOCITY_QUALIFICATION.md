# Tracked Board Optical-Flow Deck-Velocity Qualification

## Conclusion

```text
TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED
```

The temporally persistent Board-corner KLT + current-PnP metric plane + runtime camera-motion compensation + unregularized 6-state twist solve is technically well-conditioned and almost fully available on the frozen `combined_s1` design episode, but it does not meet the pre-registered deck horizontal-velocity accuracy/timing gates. Per the implementation plan, the reserved rigid held-out episode was not accessed for promotion and no KLT/source threshold was retuned.

## Plan / implementation provenance

Architecture theory/build checkpoint:

```text
25c6f8d define tracked visual deck velocity architecture
```

Implementation/qualification plan:

```text
0cb75f4 plan tracked board optical flow velocity qualification
```

Implementation files:

```text
scripts/evaluate_tracked_board_optical_flow_deck_velocity.py
src/aruco_precision_landing_cpp/test/test_tracked_board_optical_flow_deck_velocity.py
```

Production detector/controller/YAML/state machine were not modified.

## Frozen architecture

The candidate uses only already-recorded causal runtime inputs:

```text
raw adjacent images
camera_info
current-frame Marine Planar Board PnP
saved Board metric geometry
mapped VehicleOdometry camera pose at both image times
```

For each accepted previous-frame Board corner, fixed Lucas-Kanade forward/backward tracking provides the same physical-corner correspondence. The current PnP is used only to lift the current normalized ray onto the metric Board plane. The previous camera pose analytically removes camera ego-motion. A 6-state local-NED rigid twist is then estimated by a single unregularized linear least-squares solve.

Frozen parameters include:

```text
pair dt                                  = [0.020, 0.050] s
KLT winSize                              = 21 x 21
KLT maxLevel                             = 3
KLT criteria maxCount/epsilon            = 30 / 0.01
KLT minEigThreshold                      = 1e-4
forward-backward max error               = 1.0 px
minimum accepted tracks                  = 8
minimum marker IDs                       = 2
rank(A)                                  = 6
scaled condition number                  <= 1e3
measurement time                         = adjacent-frame midpoint
release time                             = current image header time
```

Ground Truth is not available to candidate generation; it is loaded only after the full design candidate sequence is frozen.

## Regression before physical scoring

The new evaluator regression passed after implementation:

```text
12 / 12 PASS
```

Related predecessor regressions also remained unchanged:

```text
raw-image multi-frame Planar Board velocity       14 / 14 PASS
joint image-space Planar Board pose/twist         14 / 14 PASS
```

The first physical design invocation exposed one evaluator-interface bug after candidate generation: the project `percentile()` helper expects a probability in `[0,1]`, while the new scorer passed `95.0`. The run therefore stopped with `IndexError` before producing a design classification. A regression was added to enforce probability-scale percentile calls and the two calls were corrected to `0.95`. No Bag, candidate-generation logic, KLT setting, source threshold, timing rule, model, or acceptance gate changed.

## Frozen design episode

Only the pre-registered design episode was evaluated:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

The new raw visual sensor-input contract remains PASS:

```text
raw image count                          = 1430
raw image effective rate                = 30.3037 Hz
camera_info pairing                      = 100%
VehicleOdometry count                    = 4693
manifest git_dirty                       = false
Safety / Planar / GT-false-open          = PASS / PASS / PASS
descent/contact/NAV_LAND/disarm          = 0 / 0 / 0 / 0
```

## Runtime-only candidate provenance

Before Ground Truth was loaded:

```text
raw image count                          = 1430
eligible origins                         = 984
candidate origins                        = 983
candidate coverage                       = 99.8984%
future image usage                       = 0
future odometry usage                    = 0
timing rejects                           = 0
previous-seed missing                    = 1
KLT insufficient                         = 0
plane-lift insufficient                  = 0
rank rejects                             = 0
condition rejects                        = 0
solve failures                           = 0
nonfinite rejects                        = 0
```

Candidate geometry was numerically strong:

```text
accepted tracks                          = 8 or 16
accepted markers                         = 2 or 4
FB error P95 / max                       = 0.00803 / 0.02026 px
scaled condition P50 / P95 / max         = 2.309 / 3.779 / 12.927
source age mean / P95 / max              = 16.50 / 18.00 / 18.00 ms
```

This rules out coverage, KLT FB consistency, matrix rank, numerical conditioning, and solve failure as the reason for the design rejection.

## Physical source score

After the runtime-only candidate sequence was frozen, physical Ground Truth was used only for offline scoring.

```text
horizontal velocity RMSE                 = 0.172329 m/s
horizontal velocity P95                  = 0.299951 m/s
best lag                                 = +0.10 s
best-lag RMSE                            = 0.162911 m/s
exact previous-pixel residual P95        = 0.223192 px
```

Five chronological block RMSE values were:

```text
0.172890
0.167297
0.163849
0.185425
0.171467 m/s
```

so:

```text
worst 5-block RMSE                       = 0.185425 m/s
```

## Frozen design gates

```text
raw sensor-input contract PASS           = PASS
future image usage = 0                   = PASS
future odometry usage = 0                = PASS
candidate coverage >=95%                 = PASS
finite output =100%                      = PASS
horizontal RMSE <=0.10 m/s               = FAIL
horizontal P95 <=0.20 m/s                = FAIL
abs(best lag) <=0.05 s                   = FAIL
pixel residual P95 <=2.0 px              = PASS
5/5 chronological blocks evaluable       = PASS
worst block RMSE <=0.12 m/s              = FAIL
```

Therefore:

```text
TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED
```

## Held-out / safety boundary

Because the design gate failed:

```text
held_out_accessed_for_promotion = false
```

The source-complete rigid held-out Bag was not physically scored. There was no KLT-window, pyramid, FB threshold, dt, minimum-track, condition, residual, gain, bias, smoothing, or lag retuning after seeing the design result.

This result does not authorize a production source switch, DeckMotion velocity update, Landing Window change, dynamic descent, contact, `NAV_LAND`, or automatic Disarm.

## Regression closeout

```text
new targeted regression                 = 12 / 12 PASS
fresh full workspace regression         = 542 tests, 0 errors, 0 failures, 0 skipped
git diff --check                        = PASS
```

## Interpretation

The candidate fits adjacent-frame Board motion in image space very tightly and is numerically observable, yet deck-velocity accuracy remains about the same order as the already-failed visual first-derivative / joint image-space families and has a positive best-lag signature. The remaining error is therefore not explained by simple corner-tracking failure or linear-system conditioning. The next admissible work should diagnose the physical meaning of the KLT-derived twist error with frozen oracle substitutions before proposing another production measurement architecture.

# Framewise Board Orientation Runtime-Quality Discrimination Diagnosis Result

## 1. Frozen conclusion

The pre-registered same-frame runtime-quality diagnosis freezes:

```text
FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_NOT_SUPPORTED
```

None of the five frozen runtime-observable quality signals satisfied all production-design discrimination gates against the frozen physical Board-orientation error tail.

The strongest pooled feature was inverse normalized corner spread:

```text
pooled AUC       = 0.8036266  PASS
worst-block AUC  = 0.6201754  FAIL
```

Therefore pooled separation does not generalize consistently across the five chronological blocks and cannot authorize a runtime reject/downweight threshold.

This closes the current scalar same-frame quality-gating rescue on the design episode. It does not prove that every possible visual feature is useless; it means the pre-registered small runtime-observable feature set does not support a stable scalar gating law on this frozen evidence.

No held-out episode, CA endpoint solver, production estimator/controller, Landing Window, descent or contact path was accessed or modified.

## 2. Plan checkpoints

Primary plan-only checkpoint:

```text
27cbe2e plan framewise board orientation quality diagnosis
```

Before formal scoring, the implementation correctly stopped on an over-strict bitwise duplicate-frame invariant. A separate correction plan was committed before changing that contract:

```text
b769a98 plan framewise board provenance tolerance correction
```

The correction reused the already-existing visual-inertial invariant contract:

```text
camera-relative PnP position difference <= 1.0e-12 m
camera-relative PnP rotation difference <= 1.0e-7 rad
```

It did not derive a threshold from the observed mismatch and did not change any feature, AUC gate or physical-error threshold.

## 3. Frozen evidence boundary

Formal input only:

```text
results/runtime_attitude_source_capture_20260902/combined_s1
```

Frozen predecessor:

```text
history window                  = 0.15 s
eligible runtime windows        = 981
VI0 origins                     = 977
historical occurrences          = 3907
frozen physical error P95       = 0.007280286890194448 rad
```

The physical P95 was inherited exactly from the preceding temporal/error-structure diagnosis and was not recomputed into a new threshold.

## 4. Runtime-first provenance

All P0/G2/VI0 runtime families and all unique-frame feature rows were constructed before the Ground Truth loader was called.

Historical de-duplication result:

```text
historical occurrences                  = 3907
unique frame sample times               = 982
duplicate occurrences                   = 2925
duplicate mismatch count                = 0
runtime feature rows                    = 982
```

The correction audit that preceded formal scoring had shown the only bitwise mismatch to be camera-relative PnP position roundoff of `1.7763568394e-15 m`; raw intrinsics, distortion, object points, image points and Board rotation were exact. Under the pre-existing invariant tolerances, formal duplicate mismatch count is zero.

Expanded historical physical target reproduced exactly:

```text
historical sample count                 = 3907
GT missing                              = 0
orientation-error P95                   = 0.007280286890194448 rad
P95 reproduction error                  = 0 rad
```

Unique-frame target:

```text
frame count                             = 982
tail positives                          = 50
tail prevalence                         = 5.09165%
orientation-error RMSE                  = 0.00447412 rad
orientation-error P95                   = 0.00727977 rad
orientation-error max                   = 0.02372083 rad
```

The unique-frame P95 is reported diagnostically only; the label threshold remains the frozen historical-occurrence P95.

## 5. Frozen feature set

Exactly five same-frame runtime-observable features were scored:

```text
F0 reprojection_rmse_px
F1 fronto_parallel_score
F2 ippe_ambiguity_risk
F3 inverse_corner_spread
F4 marker_scarcity
```

No feature was added, removed or reoriented after labels were available.

All five achieved `100%` coverage on the 982 unique frames.

## 6. Pre-registered discrimination gates

A feature is supported only when all conditions pass:

```text
coverage             >= 99%
pooled ROC AUC        >= 0.80
5/5 chronological blocks evaluable
worst-block ROC AUC   >= 0.75
```

Feature precedence was frozen as:

```text
F0 -> F1 -> F2 -> F3 -> F4
```

No scalar threshold is selected in this stage even if a feature passes AUC gates.

## 7. Formal scores

### 7.1 F0 — selected-PnP reprojection RMSE

```text
coverage                = 100%
Pearson(error)          = -0.20159
Spearman(error)         = -0.04050
pooled AUC              = 0.28227
worst-block AUC         = 0.10442
supported               = false
```

On this combined design episode, reprojection RMSE does not reproduce the strong positive normal-error relationship seen in older multi-scenario Planar Board diagnostics. It is therefore not a stable transferable scalar proxy for this frozen framewise full-orientation tail.

### 7.2 F1 — fronto-parallel score

```text
coverage                = 100%
Pearson(error)          = 0.13902
Spearman(error)         = 0.09767
pooled AUC              = 0.70841
worst-block AUC         = 0.38624
supported               = false
```

Near-fronto-parallel geometry remains physically plausible as a conditioning mechanism, but this scalar alone does not meet the frozen discrimination standard.

### 7.3 F2 — IPPE ambiguity risk

```text
coverage                = 100%
Pearson(error)          = 0.14692
Spearman(error)         = 0.15911
pooled AUC              = 0.39869
worst-block AUC         = 0.25480
supported               = false
```

Best-vs-second-best legal IPPE reprojection gap is not a usable scalar tail detector here.

### 7.4 F3 — inverse normalized corner spread

```text
coverage                = 100%
Pearson(error)          = 0.54739
Spearman(error)         = 0.23142
pooled AUC              = 0.80363   PASS
block AUCs              = 0.94070 / 0.74084 / 0.69649 / 0.62018 / 0.67423
worst-block AUC         = 0.62018   FAIL
supported               = false
```

This is the strongest pre-registered feature and has meaningful pooled association, but its chronological stability is insufficient. The pooled AUC cannot override the frozen worst-block gate.

### 7.5 F4 — marker scarcity

```text
coverage                = 100%
Pearson(error)          = 0.61308
Spearman(error)         = 0.24970
pooled AUC              = 0.71000
block AUCs              = 0.92 / 0.50 / 0.50 / 0.50 / 0.50
worst-block AUC         = 0.50
supported               = false
```

The first chronological block contains some marker-count variation, but the later blocks are effectively nondiscriminative. This is consistent with earlier tracking evidence that marker count often becomes nearly constant.

## 8. Frozen classification

```text
selected_runtime_quality_signal = null

FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_NOT_SUPPORTED
```

No feature satisfies the complete discrimination gate, so this stage does not authorize:

- a reprojection threshold;
- a fronto-parallel rejection threshold;
- an IPPE-gap threshold;
- a corner-spread threshold;
- a marker-count threshold;
- any scalar reject/downweight or feature combination fitted on the same episode.

## 9. Interpretation

The preceding diagnosis established that the damaging raw Board-orientation error is framewise/differential rather than common bias or linear drift. The current result shows that the obvious same-frame scalar quality proxies do not identify that error tail robustly enough for a production gate.

The F3 result is especially important: a pooled AUC slightly above `0.80` would be tempting to threshold, but the worst chronological block falls to `0.62`. Using a pooled-only threshold would therefore be post-hoc overfitting and is explicitly rejected.

The evidence now favors a structural estimator response rather than a scalar quality-gating response: use multiple raw image frames/corners jointly so framewise planar orientation noise can be averaged/constrained temporally without pretending that bad frames can first be classified perfectly by a scalar quality score.

This does not yet authorize any particular smoother, filter, robust loss, window length or production estimator. Those choices require a separately committed design plan with frozen model/time semantics and a design/held-out gate.

## 10. Regression and safety status

Targeted regression after the numeric-provenance correction:

```text
26/26 PASS
```

The evaluator has no held-out CLI, no CA solver dependency and no production modification path. Ground Truth is loaded only after runtime feature generation.

Fresh full-workspace regression after documentation synchronization passed:

```text
colcon build                            PASS
colcon test-result                      540 tests, 0 errors, 0 failures, 0 skipped
git diff --check                       PASS
```

## 11. Next authorized direction

The scalar same-frame gating branch is closed.

The next authorized research direction is a **causal multi-frame raw-image Board-orientation estimator design**, using the already-recorded raw corners/image evidence and explicit temporal semantics. Before implementation it must freeze:

- the state/model being estimated;
- exact history interval and endpoint semantics;
- how G2 inertial relative camera rotation is used, if at all;
- whether current raw Board orientation remains the endpoint anchor;
- robust/non-robust residual choice without tuning on held-out;
- design accuracy and chronological-stability gates;
- held-out promotion rule;
- strict no-GT runtime data flow.

Existing failed routes remain closed: scalar frame rejection/downweighting, arbitrary smoothing-window search, CA-window retuning, gyro gain/bias/timing tuning, and production source switching without a new design gate.

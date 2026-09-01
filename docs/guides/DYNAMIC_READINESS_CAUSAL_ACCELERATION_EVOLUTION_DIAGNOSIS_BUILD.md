# Dynamic Readiness Causal Acceleration-Evolution Diagnosis Build & Validation

## 1. Scope

Offline evaluator only. No C++/YAML/launch/runtime changes are allowed in this stage.

Planned evaluator:

```text
scripts/diagnose_dynamic_readiness_causal_acceleration_evolution.py
```

Planned test:

```text
src/aruco_precision_landing_cpp/test/test_dynamic_readiness_causal_acceleration_evolution.py
```

## 2. Required reuse

Reuse existing, already-tested helpers for:

- frozen control samples and previous actual acceleration;
- full-future INNER cohort reconstruction;
- actual-vs-forecast shared-sequence LP;
- causal runtime trajectory parsing/selection.

Do not duplicate or alter production MPC/controller math.

## 3. Implementation order

1. Reproduce exact full-future cohort `127/114`.
2. Reproduce E0 production-online shared count `3/1`.
3. Implement strictly backward-only history selection around `t-0.20 s` with allowed `Δt∈[0.17,0.23] s`.
4. Compute frozen E1 jerk forecast.
5. Score acceleration error and shared-control overlap.
6. Emit one frozen conclusion from the plan; no parameter search.

## 4. Tests

Must cover:

- history selection never uses an origin newer than the historical target time;
- `Δt` outside `[0.17,0.23] s` is unavailable;
- zero jerk preserves constant acceleration;
- known linear acceleration history reconstructs exact jerk forecast;
- 0.20 s after-preview behavior holds the 0.15 s acceleration;
- classification threshold remains `80%` in both episodes.

## 5. Completion gate

Before stage commit:

```text
python unit tests PASS
git diff --check PASS
full colcon build/test PASS
SYSTEM_OVERVIEW/NEXT/OPERATIONS/DATA_PROVENANCE/README synced
working tree clean after commit
```

A negative research conclusion is a valid completed stage and must be committed unchanged; do not tune after seeing the result.

# DeckMotionEstimator Acceleration Source Architecture Diagnosis Plan

## 1. 目的

现有证据已排除：

- production acceleration constant preview；
- production acceleration 的固定 0.20 s backward-jerk extrapolation。

下一步只回答 estimator 内部架构问题：

```text
当前约 1 m/s² acceleration error，
主要来自 0.30 s quadratic-fit override，
还是 underlying 9-state constant-acceleration KF state 本身也不可靠？
```

本阶段不改变 production `estimate()` / `predict()` / controller 输出。

## 2. 最小代码边界

只允许新增 read-only diagnostics：

```text
DeckMotionEstimator::translation_filter_acceleration_ned_mps2_for_diagnostics()
DeckMotionEstimator::fitted_translation_acceleration_ned_mps2_for_diagnostics()
```

以及 replay-only output，使 offline evaluator 能在与 production exact replay 相同的 event ordering 下同时看到：

```text
fit_valid
KF acceleration
fitted acceleration
production-selected acceleration
```

禁止 runtime ROS topic、YAML、controller/state-machine 变更。

## 3. 数据

只读取同一两个 clean design control Bag：

```text
combined_s1_control
rigid_body_motion_s1_control
```

禁止 seed2/3。

## 4. 预注册 scoring

在 full-future INNER cohort `127/114` 上，以 offline GT current deck horizontal acceleration 为 truth：

```text
F0 = production selected / quadratic-fit acceleration
K0 = underlying KF acceleration state
```

分别报告：

```text
availability
current acceleration vector error mean/RMSE/P95/max
norm/cosine diagnostics
current-acceleration ZOH actual-vs-source shared feasible count
```

F0 必须复现上一阶段 current acceleration error 与 E0 shared count `3/1`。

## 5. 冻结分类

定义每场景：

```text
KF_RMSE_ratio = RMSE(K0) / RMSE(F0)
```

### `QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR`

必须同时：

```text
KF availability >=95%
KF_RMSE_ratio <=0.75 in both episodes
KF current-ZOH shared count > F0 shared count in both episodes
```

只表示 KF source 值得进入下一轮 0.20 s causal evolution diagnosis，不授权 runtime。

### `UNDERLYING_KF_ACCELERATION_STATE_NOT_SUPPORTED`

若 provenance PASS，但任一 episode：

```text
KF_RMSE_ratio >0.75
```

且没有两场景一致的 shared-count improvement，则说明不是单纯 fit override 问题，下一步必须重新设计 acceleration estimator architecture，禁止直接切换到 KF acceleration。

### `ACCELERATION_SOURCE_ARCHITECTURE_MIXED`

若两场景结论方向不一致，冻结 mixed，不调阈值救结果。

### `ACCELERATION_SOURCE_DIAGNOSIS_PROVENANCE_FAILURE`

若 production replay/F0 baseline/cohort 无法精确复现，停止并修复诊断链。

## 6. Correctness gates

- diagnostic accessor 不改变 `estimate()` output；
- fit-valid=false 时 fitted diagnostic 仍仅为内部值，不改变 selected acceleration；
- same-input production replay error 继续为 0/tolerance；
- full-future cohort exact `127/114`；
- F0 E0 shared exact `3/1`；
- Ground Truth 仅在 Python offline scorer 读取。

## 7. 禁止事项

- 不改变 `kinematic_fit_window_s=0.30 s`；
- 不改 Kalman process/measurement noise；
- 不把 KF acceleration 接 production；
- 不运行新 SITL；
- 不读取 seed2/3；
- 不修改 Landing Window/control limits；
- 不启用下降/contact。

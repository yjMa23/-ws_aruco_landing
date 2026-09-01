# DeckMotion Velocity-Assisted Acceleration Observer Design Plan

## 1. 目的

上一阶段冻结：

```text
KF_ACCELERATION_TEMPORAL_LAG_DOMINANT
```

K0 acceleration 在两个 design episode 的 fixed lag-grid 中，RMSE 从 zero-lag `0.3972/0.3724 m/s²` 随 lag 单调下降，到 grid 上界 `0.30 s` 时为 `0.2841/0.2692 m/s²`，ratio=`0.715/0.723`，direction cosine median=`0.924/0.942`。因此当前主要问题不是 quadratic-fit source 或简单 amplitude，而是 position-only CA-KF acceleration state 的明显 phase lag。

本阶段实现并离线评估一个**唯一预注册、完全因果、velocity-assisted acceleration observer**，目标是在不调 production KF noise、不开启 runtime authority 的前提下，验证“把已有 causal fitted velocity 作为直接 measurement”能否从架构上降低 acceleration-state lag。

## 2. 唯一候选 VA0

每个水平轴独立维护二状态：

```text
x = [v, a]^T
```

状态转移：

```text
F(dt) = [[1, dt],
         [0,  1]]
```

沿用 production `deck_motion_shadow.linear_jerk_std_mps3` 的 white-jerk process noise：

```text
Q = sigma_j^2 * [[dt^3/3, dt^2/2],
                  [dt^2/2, dt]]
```

measurement 只使用现有 causal quadratic-fit velocity：

```text
z = v_fit
H = [1, 0]
R = fitted_kinematic_covariance velocity diagonal
```

禁止使用 fitted acceleration 作为 measurement。

初始化在首个 fit-valid replay query：

```text
v0 = v_fit
a0 = K0 acceleration
Pvv = max(R, 1e-12)
Paa = initial_acceleration_std_mps2^2
Pva = 0
```

之后每个 production estimator query 按 recorded estimator sample time causal predict/update。无 gain、window、noise scale、clipping 或参数搜索。

## 3. 最小代码边界

允许：

1. `DeckMotionEstimator` 新增只读 diagnostic getter：
   - fitted translation velocity；
   - fitted velocity variance diagonal。
2. replay 新增独立 `KINEMATIC_SOURCE` query record；不得改变现有 `P/C/G/A` record。
3. 新增 offline Python VA0 observer/scorer 和 regression tests。

禁止修改：

- `make_estimate()` source selection；
- production CA-KF update/predict；
- ROS topic/YAML/controller/state machine；
- `kinematic_fit_window_s`、Kalman noise 或 Landing Window gate。

## 4. 数据

Design 只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

禁止 seed2/3、新 SITL 或 PRIMARY。若 design gate 通过，seed2/3 必须作为后续独立 held-out 阶段，不在本阶段读取。

## 5. Scoring

同一 full-future INNER cohort `127/114` 上报告：

- K0 current acceleration RMSE/P95；
- VA0 current acceleration RMSE/P95；
- fixed temporal lag-grid `{0,0.05,...,0.30}s` 的 VA0 best lag；
- VA0 current-ZOH actual-vs-source shared count；
- availability/nonfinite/future usage；
- fitted velocity measurement covariance range；
- observer innovation/NIS diagnostics；
- exact replay provenance。

## 6. 预注册 promotion gate

### `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_SUPPORTED_FOR_HELD_OUT_REPLAY`

两个 episode 必须同时：

```text
strict replay provenance PASS
VA0 availability >=95%
nonfinite/future usage = 0
VA0 current RMSE <=0.80 * K0 current RMSE
VA0 best lag <=0.15 s
VA0 current-ZOH shared count > K0 shared count
VA0 current-ZOH shared/full-future >=50%
```

`50%` shared 门低于 current-GT-ZOH structural upper evidence 约 `65%`，用于判断 candidate 是否已接近可用 current-disturbance source。通过只允许后续 seed2/3 held-out replay，不授权 runtime。

### `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED`

若 provenance PASS 但两场景均未通过完整 gate，冻结 negative result，不调 Q/R scale、window 或 initialization 救结果。

### `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_MIXED`

一场景通过、一场景失败则冻结 mixed，不追加参数搜索。

### `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_PROVENANCE_FAILURE`

若 K0 baseline、fit source、sample time 或 cohort 无法精确复现，先修复诊断链。

## 7. 安全边界

即使 design PASS，也仍禁止：

- production estimator source switch；
- sequence-controller shadow；
- future horizontal twist authority；
- Landing Window threshold/dwell change；
- relative/final descent、touchdown/contact、`NAV_LAND`、automatic Disarm。

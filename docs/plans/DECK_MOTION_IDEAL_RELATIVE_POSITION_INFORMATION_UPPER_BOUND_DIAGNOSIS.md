# DeckMotion Ideal Relative-Position Measurement Information Upper-Bound Diagnosis Plan

## 1. 目的

当前 dynamic readiness 的 acceleration 链已经得到以下冻结事实：

- production quadratic-fit acceleration F0 误差约 `0.97–1.01 m/s²`；
- underlying CA-KF acceleration K0 明显更好，但 current RMSE 仍为 `0.39717/0.37237 m/s²`；
- K0 在固定 lag grid 上表现出至少约 `0.30 s` 的稳定 lag-dominant 成分；
- K0 backward-jerk、velocity-assisted observer、Fv/Kv source reuse、current position-innovation direct correction 均未通过预注册 gate；
- Singer / first-order Gauss-Markov acceleration model 的 10 个 episode×tau best-lag 结果全部仍为 `0.30 s`，冻结 `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`；
- harmonic/spectral family 已有 oracle-frequency upper-bound 负结果。

因此本阶段不再增加 observer model state 或搜索新的 gain/window。先回答更基础的问题：

```text
如果保留完全相同的正式采样时序与 CA-KF，
只把 ArUco horizontal relative-position measurement 替换为同采样时刻的理想物理真值，
current acceleration lag / RMSE / shared-control overlap 是否会显著恢复？
```

该结果用于区分“视觉 position measurement 质量/带宽”与“position-only CA observation/filter bandwidth”两类根因，不授权 production 修改。

## 2. 数据边界

只读取：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止：

- 新 SITL；
- seed2/3；
- rerun 或换 seed；
- production estimator/controller/YAML/ROS topic 修改；
- Landing Window threshold 修改；
- process-noise、jerk、fit-window、gain tuning；
- runtime Ground Truth。

## 3. Baseline provenance

首先继续执行 formal DeckMotionEstimator replay，并要求：

```text
strict replay = 622/622 exact in each episode
full-future INNER cohort = 127 / 114 exact
K0 current RMSE = 0.3971665641003438 / 0.37236721407163076 m/s²
K0 current-ZOH shared = 10 / 15
```

同时新增纯 Python constant-acceleration replay，但必须用 recorded production INPUT 与 production update-status sequence 精确复现 C++ underlying K0 source。若全 622 个 trajectory source 的 sample-time/acceleration pairing 不能在数值容差内复现，先修 replay，不进入 oracle diagnosis。

## 4. Ideal horizontal relative-position oracle

Ground Truth 只读取现有 bag 的：

```text
/simulation/deck/ground_truth
/simulation/uav/ground_truth_pose
```

按 simulation/header time 对齐到每个 formal estimator `INPUT.sample_time_s`。只构造同一时刻的水平相对位置：

```text
p_rel,N^GT(t_k) = p_deck,N^GT(t_k) - p_uav,N^GT(t_k)
p_rel,E^GT(t_k) = p_deck,E^GT(t_k) - p_uav,E^GT(t_k)
```

其中 ENU world truth 映射到 NED horizontal 时：

```text
North = world y
East  = world x
```

只替换 formal INPUT 的 x/y；z、orientation、marker id、sample time、UAV velocity input 全部保持 recorded value。

Ground Truth 仅构造 offline same-sample ideal measurement；不得进入 runtime 或控制路径。

## 5. 两个固定 oracle

### O1 — Ideal value / production measurement covariance

保持 production：

```text
CA F/Q
linear_jerk_std_mps3
initial covariance
measurement_horizontal_std_m
measurement_vertical_std_m
maximum_sample_dt_s
UAV trapezoidal origin compensation
production accepted/reinitialize status sequence
```

唯一变化：horizontal relative-position value 使用 ideal GT。

O1 回答：当前视觉 measurement value 的误差/抖动本身是否是主要瓶颈。

### O2 — Ideal value / near-exact horizontal measurement trust

在 O1 基础上，仅对 offline oracle replay 固定：

```text
measurement_horizontal_std_m = 1e-6 m
```

其他全部保持不变，仍强制使用 production accepted/reinitialize sequence，不允许 candidate 自己挑 observation。

`1e-6 m` 只表示近似 exact horizontal position 的信息上界，不是 production 参数候选。

O2 回答：如果 position value 与 measurement trust 都理想，当前 sample timing + position-only CA state 是否仍然产生严重 lag。

## 6. 固定评测

仍使用 full-future INNER cohort `127/114`，对 K0/O1/O2 均报告：

- availability；
- future source usage；
- current horizontal acceleration RMSE/P95；
- RMSE/K0 ratio；
- lag grid `0.00:0.05:0.30 s` 与 best lag；
- direction cosine；
- current-acceleration ZOH actual-vs-forecast shared-sequence feasible count。

不根据结果改变 lag grid 或 gate。

## 7. 预注册 attribution gate

定义同一“material recovery”门，两个 episode 都必须满足：

```text
availability >= 95%
future source usage = 0
candidate current RMSE <= 0.60 * K0 current RMSE
candidate best lag <= 0.15 s
candidate current-ZOH shared >= 2.0 * K0 shared
```

即 shared 最低要求自动为：

```text
combined >= 20
rigid    >= 30
```

### `IDEAL_RELATIVE_POSITION_MEASUREMENT_VALUE_DOMINANT`

O1 在两个 episode 同时通过 material-recovery gate。

解释：保持 production R/F/Q 即可恢复，measurement value quality 是主要瓶颈。后续只能研究更高质量/更稳定的视觉 relative-position 输入，不继续 acceleration-model tuning。

### `RELATIVE_POSITION_MEASUREMENT_WEIGHTING_OR_BANDWIDTH_DOMINANT`

O1 未同时通过，但 O2 在两个 episode 同时通过。

解释：理想 value 本身不足，只有近似 exact position trust 才恢复；后续应独立诊断 position measurement calibration / estimator bandwidth，而不是继续 Singer/harmonic/innovation gain 搜索。

### `POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT`

O2 在两个 episode 都未通过完整 material-recovery gate。

解释：即使同 sample time 的理想位置并被近似完全信任，position-only CA path 仍不足以解决 readiness 所需 acceleration lag/overlap。后续不得继续在同一输入上堆局部 observer；应评估新的在线信息源/感知带宽或重新组织 readiness/control architecture。

### `IDEAL_RELATIVE_POSITION_INFORMATION_MIXED`

两个 episode attribution 不一致。

### `IDEAL_RELATIVE_POSITION_INFORMATION_PROVENANCE_FAILURE`

formal replay、Python CA baseline、cohort 或 oracle pairing 不满足 exact provenance。

## 8. 正确性门

- Ground Truth 只在 offline scorer 中读取；
- formal replay 仍 exact；
- Python recorded-input CA replay 必须复现 C++ K0；
- GT header-time interpolation unit test PASS；
- ideal INPUT replacement 只改变 x/y；
- O1/O2 共享同一 accepted status sequence；
- classification regression PASS；
- full workspace build/test PASS。

## 9. 阶段退出

本阶段只冻结根因 attribution，不允许直接实现 production source switch。完成后同步：

```text
README.md
docs/README.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
docs/guides/OPERATIONS.md
src/aruco_precision_landing_cpp/README.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
```

并提交 clean checkpoint。

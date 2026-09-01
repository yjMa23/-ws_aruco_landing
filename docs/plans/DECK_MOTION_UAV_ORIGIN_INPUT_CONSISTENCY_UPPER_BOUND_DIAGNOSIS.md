# DeckMotion UAV-Origin Compensation Input-Consistency Upper-Bound Diagnosis Plan

## 1. 目的

上一阶段冻结：

```text
POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT
```

但该负结论包含一个重要结构现象：

- O1（ideal physical relative position + production R + recorded UAV velocity）把 combined/rigid current acceleration RMSE 从 `0.39717/0.37237` 降到 `0.24767/0.22928 m/s²`，shared 从 `10/15` 提到 `26/30`，但 best lag 仍为 `0.30 s`；
- O2（ideal physical relative position + near-exact horizontal R + recorded UAV velocity）把 best lag 拉到 `0.00 s`、shared 提到 `46/45`，却产生 acceleration spike，RMSE 恶化到 `1.15360/0.48343 m/s²`。

DeckMotionEstimator 的 state position 是 `deck-uav` relative position，但 velocity/acceleration state 是 deck motion；每次 propagation 通过 recorded UAV velocity 做 origin displacement compensation。因此 O2 的 high-bandwidth spike 可能来自：

```text
ideal physical relative-position derivative
!=
relative dynamics implied by recorded UAV velocity origin compensation
```

本阶段只回答该 consistency 问题，不调 production R/Q，不新增 observer model。

## 2. 数据边界

仍只读取：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止：

- 新 SITL；
- seed2/3；
- production estimator/controller/YAML/ROS topic 修改；
- rerun/换 seed；
- process-noise、measurement-noise grid search；
- Ground Truth runtime usage。

## 3. Formal baseline provenance

必须继续精确复现上一阶段：

```text
strict C++ replay                 = 622/622 exact each episode
Python recorded-input CA vs C++  = 622/622 exact source pairing
full-future INNER                = 127 / 114
K0 RMSE                          = 0.3971665641 / 0.3723672141 m/s²
K0 current-ZOH shared            = 10 / 15
```

同时上一阶段 O1/O2 数值必须在本阶段 scorer 中复现，作为 cross-stage provenance gate：

```text
O1 RMSE = 0.2476726658 / 0.2292776291 m/s²
O1 lag  = 0.30 / 0.30 s
O1 shared = 26 / 30

O2 RMSE = 1.1535982274 / 0.4834326821 m/s²
O2 lag  = 0.00 / 0.00 s
O2 shared = 46 / 45
```

## 4. Ideal UAV horizontal velocity oracle

Ground Truth UAV position已经由 `dynamic_physical_truth.py` 按 simulation header time做 centered finite difference，得到：

```text
v_uav,N^GT(t)
v_uav,E^GT(t)
```

本阶段在 formal `INPUT.sample_time_s` 上按 header time线性插值。只替换 INPUT 的 horizontal UAV velocity：

```text
v_uav,N <- v_uav,N^GT(t_k)
v_uav,E <- v_uav,E^GT(t_k)
```

vertical UAV velocity继续使用 recorded value，避免扩大到 vertical diagnosis。

Ground Truth 只构造 offline same-sample oracle input。

## 5. 固定三个 candidate

### U0 — Recorded relative position + ideal UAV velocity + production R

保持 recorded ArUco relative-position measurement，只替换 horizontal UAV velocity。

目的：判断 production K0 的主要 lag/error 是否直接来自 UAV-origin velocity input。

### U1 — Ideal relative position + ideal UAV velocity + production R

horizontal position 使用上一阶段 ideal physical relative position，horizontal UAV velocity 也使用 ideal physical velocity；production R/F/Q/status/timing 全部不变。

目的：判断在 production bandwidth 下，measurement value 与 origin input 同时一致时，是否能显著闭合 current acceleration gap。

### U2 — Ideal relative position + ideal UAV velocity + near-exact offline R

在 U1 基础上，固定 offline：

```text
measurement_horizontal_std_m = 1e-6 m
```

这不是 production 参数候选；只用于判断上一阶段 O2 spike 是否主要来自 ideal-position / recorded-origin inconsistency。

## 6. Secondary consistency diagnostics

在所有 formal INPUT 上报告 recorded UAV velocity 与 physical UAV velocity oracle 的 horizontal vector error：

```text
RMSE / P95 / max
per-axis signed bias
```

同时报告 ideal relative-position finite-difference displacement 与 recorded/ideal UAV trapezoidal origin displacement 的 mismatch 统计，固定使用相邻 accepted INPUT interval，不据此选择参数。

## 7. 固定 material-recovery gate

沿用上一阶段，不修改：

```text
availability >= 95%
future source usage = 0
current RMSE <= 0.60 * K0 RMSE
best lag <= 0.15 s
current-ZOH shared >= 2.0 * K0 shared
```

即 minimum shared：

```text
combined >= 20
rigid    >= 30
```

## 8. 预注册分类

### `UAV_ORIGIN_VELOCITY_ERROR_DOMINANT`

U0 在两个 episode 同时通过 material-recovery gate。

解释：仅替换 UAV-origin velocity 就足以恢复 current acceleration；后续优先研究可运行 UAV-state alignment/source accuracy，不修改 visual measurement bandwidth。

### `JOINT_RELATIVE_POSITION_UAV_ORIGIN_INFORMATION_SUPPORTED`

U0 未同时通过，但 U1 在两个 episode 同时通过。

解释：position value 与 origin velocity 的联合一致性是主要瓶颈；production R 下已有足够理论 headroom。

### `HIGH_BANDWIDTH_CA_PATH_SUPPORTED_WITH_CONSISTENT_UAV_ORIGIN`

U0/U1 未同时通过，但 U2 在两个 episode 同时通过。

解释：只有高 position bandwidth + consistent UAV-origin 才能恢复；上一阶段 O2 spike 主要由 origin inconsistency 触发。后续仍需独立、可运行的 bandwidth/noise architecture，不能直接设 near-zero R。

### `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT`

U2 在两个 episode 都未通过完整 material-recovery gate。

解释：即使 position value、UAV-origin velocity 和 position trust 都理想，当前 sampled position-only CA path 仍不足以闭合 readiness acceleration requirement；停止在该 path 上继续局部 observer/R/Q rescue。

### `UAV_ORIGIN_INPUT_CONSISTENCY_MIXED`

两个 episode attribution 不一致。

### `UAV_ORIGIN_INPUT_CONSISTENCY_PROVENANCE_FAILURE`

formal replay、Python CA、GT input coverage 或 O1/O2 baseline不能精确复现。

## 9. 正确性门

- GT UAV velocity header-time interpolation unit test PASS；
- U0 只替换 UAV vx/vy；
- U1/U2 替换 ideal position x/y + ideal UAV vx/vy；
- vertical position/velocity保持 recorded；
- production accepted status sequence固定；
- O1/O2 cross-stage baseline精确复现；
- classification regression PASS；
- full workspace build/test PASS。

## 10. 阶段退出

本阶段只冻结 input-consistency attribution，不授权任何 production source/parameter switch。完成后同步 README、docs index、OPERATIONS、SYSTEM_OVERVIEW、DATA_PROVENANCE、包 README、NEXT_DEVELOPMENT_PLAN，并提交 clean checkpoint。

# DeckMotion Ideal Relative-Position Measurement Information Upper-Bound Diagnosis Result

## 1. 冻结结论

本阶段严格只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

未运行新 SITL、未读取 seed2/3、未修改 production estimator/controller/YAML/ROS topic。

冻结结论：

```text
POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT
```

该结论并不表示 ideal relative-position 没有价值。相反，O1 明显降低了 current acceleration RMSE 并提高 shared-control overlap；但 `0.30 s` lag 完全保留。O2 近似完全信任 ideal position 后可以消除 lag，却出现显著 acceleration spike/RMSE 恶化。因此当前 relative-position + UAV-origin compensation + position-only CA path 存在明显 bandwidth/noise-consistency trade-off，不能靠“measurement value 更干净”或“position R 极小”任一单独动作闭合 readiness gap。

## 2. Baseline provenance

formal C++ replay 两个场景均：

```text
strict production replay = 622/622 exact
full-future INNER cohort  = 127 / 114 exact
K0 current RMSE           = 0.3971665641 / 0.3723672141 m/s²
K0 current-ZOH shared     = 10 / 15
```

新增 Python CA replay 使用 recorded INPUT + production update-status sequence，对 C++ underlying K0 做 source-level 复现：

```text
combined:
  paired sources                    = 622/622
  sample-time max error             = 0
  acceleration-vector max error     = 1.55e-14 m/s²

rigid:
  paired sources                    = 622/622
  sample-time max error             = 0
  acceleration-vector max error     = 7.23e-15 m/s²
```

因此 oracle result 不来自 Python/C++ dynamics drift。

Ground-Truth header-time relative-position coverage：

```text
combined = 100%
rigid    = 100%
```

## 3. O1 — Ideal horizontal value / production covariance

O1 只把每个 formal INPUT 的 horizontal relative position 替换为同 simulation sample time 的 physical：

```text
p_deck^GT - p_uav^GT
```

其余保持 production：

```text
z_D
UAV velocity input
sample timing
accepted status sequence
CA F/Q
measurement covariance
initial covariance
```

### combined_s1_control

```text
K0 RMSE          = 0.39717 m/s²
O1 RMSE          = 0.24767 m/s²
O1/K0            = 0.62360
O1 P95 / max     = 0.37268 / 0.39078 m/s²
best lag         = 0.30 s
shared           = 10 -> 26 / 127
material gate    = FAIL
```

### rigid_body_motion_s1_control

```text
K0 RMSE          = 0.37237 m/s²
O1 RMSE          = 0.22928 m/s²
O1/K0            = 0.61573
O1 P95 / max     = 0.39322 / 0.40955 m/s²
best lag         = 0.30 s
shared           = 15 -> 30 / 114
material gate    = FAIL
```

O1 的 RMSE 约改善 `37–38%`，并显著增加 control overlap，因此 current ArUco relative-position value quality 确实是 acceleration error 的重要组成部分。

但两个 episode 的 best lag 都完全保持 `0.30 s`；预注册 material gate 要求 `RMSE/K0<=0.60` 且 `best lag<=0.15 s`。因此 measurement value cleanup 本身不能解释/消除主要 phase lag。

## 4. O2 — Ideal value / near-exact horizontal trust

O2 在 O1 基础上仅对 offline oracle replay 固定：

```text
measurement_horizontal_std_m = 1e-6 m
```

production accepted/reinitialize status sequence仍被冻结，不允许 candidate 自己挑 measurement。

### combined_s1_control

```text
O2 RMSE          = 1.15360 m/s²
O2/K0            = 2.90457
O2 P95 / max     = 1.92438 / 8.70554 m/s²
best lag         = 0.00 s
shared           = 46 / 127
material gate    = FAIL
```

### rigid_body_motion_s1_control

```text
O2 RMSE          = 0.48343 m/s²
O2/K0            = 1.29827
O2 P95 / max     = 0.35413 / 4.20122 m/s²
best lag         = 0.00 s
shared           = 45 / 114
material gate    = FAIL
```

O2 的 best lag 在两个场景都降到 `0.00 s`，shared 也大幅增加；说明当前 sample timing 上并非完全没有 instantaneous position information。

但近似完全信任 position 后，acceleration 对 sample-to-sample position/origin inconsistency 极度敏感，出现少量大尖峰并使 RMSE 反而恶化。特别是 candidate 仍按计划保留 recorded UAV velocity input，因此 ideal physical relative position 与 non-oracle UAV-origin velocity input 之间的微小导数不一致会被高带宽 CA update 放大。

这正是本阶段要识别的 trade-off：

```text
production R -> acceleration smooth，但约 0.30 s lag
near-zero R  -> lag 消失，但 acceleration noise/spike 不可接受
```

## 5. 预注册 gate 判定

两个 oracle 的 material recovery 都要求：

```text
availability >= 95%
future source usage = 0
RMSE/K0 <= 0.60
best lag <= 0.15 s
shared >= 2 * K0 shared
```

O1：

```text
combined ratio 0.62360, lag 0.30 -> FAIL
rigid    ratio 0.61573, lag 0.30 -> FAIL
```

O2：

```text
combined ratio 2.90457 -> FAIL
rigid    ratio 1.29827 -> FAIL
```

因此冻结：

```text
POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT
```

## 6. 因果解释

本阶段把根因进一步收缩为：

1. **visual relative-position value error materially matters**：ideal value 在 production R 下可把 current RMSE 降低约 38%；
2. **主要 phase lag 不是 measurement value error 单独造成**：O1 best lag 仍为 0.30 s；
3. **提高 position bandwidth 可以去 lag，但会暴露 input consistency/noise 问题**：O2 best lag=0，但出现 acceleration spikes；
4. 因此不能继续用“更小 R”“更高 gain”或另一种一阶 acceleration prior 做单参数 rescue；
5. 下一步应先独立诊断 UAV-origin compensation input consistency：用同 sample time 的 ideal UAV horizontal velocity 作为 offline oracle，判断 O2 spike 是否主要来自 relative-position derivative 与 recorded UAV velocity input 不一致，再决定后续是改善 UAV state alignment、视觉 measurement bandwidth，还是彻底放弃 position-only acceleration path。

## 7. 安全边界

继续禁止：

- Ground Truth runtime usage；
- near-zero R production 配置；
- 根据 O1/O2 结果调 production process/measurement noise；
- future horizontal acceleration/twist production authority；
- 修改 Landing Window threshold/dwell；
- dynamic relative/final descent、touchdown/contact。

## 8. 回归

新增 unit tests 覆盖 header-time interpolation、ideal INPUT x/y replacement、exact CA F/Q、config copy isolation、source mismatch 与全部 classification branch，单测 `12/12 PASS`。

提交前 fresh 全工作区回归为 `509 tests, 0 errors, 0 failures, 0 skipped`，`git diff --check=PASS`。

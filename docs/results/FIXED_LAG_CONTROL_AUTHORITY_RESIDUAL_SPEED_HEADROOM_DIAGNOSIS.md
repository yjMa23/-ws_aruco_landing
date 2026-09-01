# Fixed-Lag Control-Authority Residual Speed Headroom Diagnosis

## 1. 结论

本阶段严格只读取两个已有 active-control seed1 design Bag：

```text
combined_s1_control
rigid_body_motion_s1_control
```

不运行新 SITL，不读取 seed2/3，不修改 production controller、Landing Window、MPC 权重、horizon、acceleration/slew limits 或 fixed-lag coefficients。

冻结结论：

```text
RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED
```

velocity-only fixed-lag candidate 后剩余 readiness break 的确仍以 speed-only 为主，但即使把 current relative velocity 和 deck-acceleration disturbance 同时替换成 offline Ground Truth oracle，在保持上一周期真实 acceleration 与冻结 `1.5 m/s^2 / 0.25 m/s^2-per-cycle` command contract 下，也没有形成足够大的单步 speed headroom；同时 O3 大量样本命中 acceleration/slew binding。因此继续优化 current-state reconstruction 或 current disturbance estimate 已不是最高价值方向。

## 2. 冻结 cohort

复用上一阶段 residual definition：formal GT-safe streak `>=0.20 s`、在 `1.00 s` dwell 前中断、每个事件取最后 `0.20 s` tail。

```text
combined control: 13 events, 60 tail samples
  POSITION_ONLY=2
  SPEED_ONLY=10
  NON_TARGET=1

rigid control: 13 events, 62 tail samples
  POSITION_ONLY=2
  SPEED_ONLY=11

aggregate = 122 samples / 2 episodes
```

cohort sufficiency PASS。

## 3. V0 provenance

V0 使用 runtime active telemetry 的：

```text
candidate_vrel_n/e
previous_actual_control_n/e
production deck acceleration
production relative position
```

ROS-free helper 对 selected command 的 P95 replay error：

```text
combined = 2.9610e-05 m/s^2
rigid    = 7.5623e-05 m/s^2
```

均远低于冻结 `0.03 m/s^2` provenance gate，且 solve/contract failure=`0`。

residual tail 上 runtime candidate relative-velocity 对 GT 的误差仍不小：

```text
combined mean/P95 = 0.0944 / 0.1599 m/s
rigid    mean/P95 = 0.0848 / 0.1619 m/s
```

这说明 reconstruction 尚未把 state error 消除，但是否值得继续修正必须由 command-level oracle headroom 判断。

## 4. O1 — oracle current relative velocity only

只把 current relative velocity 换为 GT；position、production deck acceleration、previous actual control 与所有 constraints 不变。

aggregate：

```text
mean one-step true-speed reduction = 0.0024265 m/s
improving fraction >0.005 m/s     = 20.49%
worsening fraction <-0.005 m/s    = 4.92%
binding fraction                  = 57.38%
material gate                     = FAIL
```

episode means：

```text
combined = 0.0030842 m/s
rigid    = 0.0017900 m/s
```

因此“把 fixed-lag velocity reconstruction 再做准一些”在当前 frozen command limits 下没有达到预注册 material gate。

## 5. O2 — oracle deck acceleration only

保持 runtime fixed-lag candidate velocity，只把 deck-acceleration disturbance 换为 GT。

aggregate：

```text
mean one-step true-speed reduction = 0.0014776 m/s
improving fraction                 = 15.57%
worsening fraction                 = 4.10%
binding fraction                  = 55.74%
material gate                     = FAIL
```

因此 disturbance estimate 也不是单独可推进的主瓶颈。

## 6. O3 — oracle velocity + oracle deck acceleration

同时替换 current relative velocity 与 deck acceleration，position 和 previous actual control 仍保持 production 值。

aggregate：

```text
mean one-step true-speed reduction = 0.0024521 m/s
improving fraction                 = 25.41%
worsening fraction                 = 5.74%
binding fraction                  = 63.93%
material gate                     = FAIL
```

episode means：

```text
combined = 0.0035346 m/s
rigid    = 0.0014045 m/s
```

O1 mean effect / O3 mean effect=`98.96%`，说明 O3 中可见的信息增益主要仍来自 relative velocity，而非 deck acceleration；但 O1/O3 都未达到 `mean>=0.005 m/s + improving>=70%` 的 material gate。

## 7. 为什么分类为 control-authority limited

预注册分类规则规定：

```text
O3 material gate FAIL
AND O3 acceleration-or-increment binding fraction >= 50%
=> RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED
```

实际：

```text
O3 material gate = FAIL
O3 binding       = 63.93%
```

因此冻结：

```text
RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED
```

加入固定分类 regression test 后，fresh 全工作区回归为：

```text
493 tests, 0 errors, 0 failures, 0 skipped
```

这里的“control-authority limited”指在**当前冻结的 Relative-MPC acceleration/slew contract 与当前闭环时相**下，改进 current-state/current-disturbance 信息不足以产生 material one-step speed correction。它不等于“无人机物理推力绝对不足”，也不授权直接增大 `maximum_acceleration_increment_mps2`；该单参数路线此前已经作为重复路线排除。

## 8. 禁止重复路线

基于本结果，不再允许：

- 重拟合 fixed-lag velocity coefficients；
- 换 history window；
- 将 deck-acceleration oracle 结果包装成新的 disturbance gain 调参；
- 继续叠加 position correction；
- 单纯增大 acceleration increment/acceleration limit 后重跑 seed1；
- 用 seed2/3 搜索更有利 realization；
- 放宽 Landing Window `0.15 m / 0.15 m/s / 1.00 s`。

## 9. 下一最高价值问题

当前最关键的问题已经从“估计是否够准”转为：

```text
在冻结 acceleration/slew limits 和真实动态甲板 disturbance 下，
1.00 s 的 0.15 m / 0.15 m/s readiness 是否在控制可达性上本来就可实现？
```

下一阶段必须做 **constrained oracle feasibility**：使用 Ground Truth 仅作为离线 future-disturbance upper bound，在相同 `1.5 / 0.25` acceleration/slew contract 下检查 1 s readiness 的外包络必要条件和内包络充分条件。

若连放宽到 component-wise outer box 的 oracle feasibility 都无法达到 1 s，则现有 dynamic benchmark + control limits 在该时相下物理不可达，不能继续靠 estimator/controller 微调；若 conservative inner box 可达，则说明控制结构仍有明确设计 headroom；outer 可达但 inner 不可达则标记为 inconclusive 并进一步做精确圆约束验证。

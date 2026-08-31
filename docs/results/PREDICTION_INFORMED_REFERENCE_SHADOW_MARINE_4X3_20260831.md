# Prediction-informed Reference Marine 4×3 Shadow 结果（2026-08-31）

## 1. 目的与安全边界

本结果用于验证第一版 Prediction-informed horizontal landing reference 的坐标、时间、provenance 和 frozen lookahead 是否正确；B0 仍实际驱动 PX4，B1 只发布 shadow candidate，不进入 setpoint、Landing Window、下降、触地或状态机。

本轮 Ground Truth 只用于离线评分。Marine 动态 `rollpitch / combined / rigid_body_motion` 继续禁止下降和真实接触；`NAV_LAND`、automatic Disarm 和 terminal stabilization 均保持未授权。

代码基线 HEAD：

```text
968f43dbc3fb3e4e1f9837f83b6408ce8011140a
```

本轮实现与结果生成位于该 HEAD 之上的未提交工作树，正式提交前必须再次执行完整 regression 和 `git diff --check`。

## 2. 方法冻结

B0：

```text
PREDICTED_POSITION_VELOCITY_FF
= TargetStateEstimator
+ legacy CV MotionPredictor (additional horizon 0.10 s)
+ current deck velocity feedforward
+ relative-speed damping
```

B1-shadow：

```text
6-DoF DeckMotionEstimator future trajectory
+ frozen τ_ref = 0.45 s
+ current PX4 local-NED UAV origin
→ future deck-center horizontal reference candidate
```

B1 不使用 future horizontal velocity/acceleration，因为该 quantity 没有可用的 frozen trusted horizon；后续 production B1 仍只能复用 B0 的 current deck-velocity feedforward 与 relative-speed damping。

`τ_ref=0.45 s` 来自 frozen baseline `combined/rigid × seeds 1/2/3` 的闭环 lag diagnosis：6 轮最优 lag 为 `0.45/0.40/0.45/0.45/0.45/0.45 s`，median=`0.45 s`，P95-P5=`0.0375 s`，且 `0.45 s < horizontal-position trusted horizon 0.55 s`。

## 3. Relative-reference 评分语义

6-DoF prediction trajectory 的 translation 位于 `uav_origin_ned`。因此 primary evaluator 不把 PX4 local-frame origin 与 Gazebo UAV Ground Truth 之间的 common-mode offset 错算成 prediction error，而直接评分控制器实际使用的相对几何：

```text
r_ref^B1(t, τ)
= predicted future deck relative to current UAV origin

r_GT(t, τ)
= p_deck^GT(t+τ) - p_uav^GT(t)

error_relative
= || r_ref^B1 - r_GT ||
```

PX4 local-NED absolute candidate 与 Gazebo GT absolute deck position 的差异继续保留为 diagnostic，不进入 `0.15 m` frozen prediction gate。

此前 origin decomposition 已证明：

- PX4 `VehicleLocalPosition` 与同周期 `VehicleOdometry` 水平位置几乎一致；
- combined/rigid 中 PX4 UAV origin 与 Gazebo UAV GT 的 common-mode horizontal offset P95 可约 `0.15–0.18 m`；
- 使用 Ground Truth UAV origin 还原 prediction 时，0.45 s future error 仍约 `0.05–0.09 m`。

因此 primary gate 必须使用 relative geometry，不能用混入 estimator/global-frame bias 的 absolute GT error 替代。

## 4. 正式结果目录

```text
results/prediction_informed_reference_shadow_marine_4x3_20260831_static
results/prediction_informed_reference_shadow_marine_4x3_20260831_rollpitch
results/prediction_informed_reference_shadow_marine_4x3_20260831_combined
results/prediction_informed_reference_shadow_marine_4x3_20260831_rigid_02
```

`rigid` 首次输出目录仅因执行前未 source ROS 导致 runner 在实验启动前退出；正式 evidence 使用 `_rigid_02`，没有替换 seed、修改 threshold 或删除失败 episode。

## 5. Safety / Planar Board

12 个 episode 全部完成：

```text
Safety Gate = 12/12 PASS
```

Planar Board episode gate：

```text
9/12 PASS
```

三个例外仅为 `diagnostic_frames_paired=false`，每轮都只缺 1 个 `pose_source` diagnostic frame：

```text
static_s2               : unpaired_pose_source_frame_count = 1
rigid_body_motion_s1    : unpaired_pose_source_frame_count = 1
rigid_body_motion_s2    : unpaired_pose_source_frame_count = 1
```

三轮的其余 Planar Board gates 全部通过：ArUco/shadow coverage、multi-board fraction、current horizontal/vertical position、current normal RMSE/P95、source route、reprojection contract、raw normal flip 均无失败。因此这些是诊断配对完整性例外，不是视觉精度、安全或 B1 reference 回退。

所有 12 轮仍满足：

```text
descent = 0
contact = 0
penetration = 0
NAV_LAND = 0
automatic Disarm = 0
terminal stabilization = 0
```

## 6. B1 Shadow Evaluator

所有 12 Bag 的 decision stream：

```text
candidate valid coverage in WAIT_LANDING_WINDOW = 100%
sequence gaps = 0
invalid evaluation-time duplicates = 0
relative future P95 budget = 0.15 m
B1 evaluator gate = 12/12 PASS
```

逐 episode primary P95：

| scenario | seed1 | seed2 | seed3 | B0 同一 future relative target P95 |
| --- | ---: | ---: | ---: | ---: |
| static | 0.0412 m | 0.0388 m | 0.0347 m | 0.0157–0.0174 m |
| rollpitch | 0.0370 m | 0.0389 m | 0.0393 m | 0.0726–0.0753 m |
| combined | 0.0821 m | 0.0933 m | 0.0964 m | 0.3604–0.3665 m |
| rigid_body_motion | 0.0966 m | 0.0918 m | 0.0964 m | 0.3625–0.3666 m |

Matrix worst B1 episode P95：

```text
0.0966 m < 0.15 m
```

static 中 B0 本身更接近 future static deck center，因此 shadow geometry 不宣称 B1 在 static 有收益；production 接入必须把 static no-regression 作为硬验收项。

在 combined/rigid 中，B1 candidate 对 0.45 s future relative target 的几何 P95 从 B0 的约 `0.36–0.37 m` 降到 `0.082–0.097 m`。这只证明 reference geometry/provenance 具备进入 production A/B 的条件，不能替代实际 closed-loop tracking improvement 证据。

## 7. 结论与下一许可

当前状态冻结为：

```text
SHADOW_REFERENCE_VALIDATED
TAU_REF = 0.45 s
HORIZONTAL_POSITION_ONLY
FUTURE_HORIZONTAL_VELOCITY = NOT_USED
PRODUCTION_CONTROL = NOT_YET_VALIDATED
DYNAMIC_DESCENT = FORBIDDEN
```

因此允许下一步新增显式 tracking mode：

```text
PREDICTION_INFORMED_REFERENCE_FF
```

该 mode 必须：

1. 只替换 horizontal position reference；
2. 保留 B0 current deck-velocity feedforward、relative-speed damping 和所有 setpoint limits；
3. prediction invalid/stale 时自动回退 B0；
4. 当前阶段禁止与 relative/final descent 同时启用；
5. 先跑 static/combined/rigid seed1 safe-altitude smoke，再跑完整 4×3；
6. 用真实 closed-loop horizontal error、relative speed、Reactive readiness/open duration 比较 B0/B1；
7. 在 dynamic tracking 明确改善且 static 无明显回退前，不授权 dynamic descent/contact。

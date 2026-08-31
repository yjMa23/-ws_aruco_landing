# Prediction-informed Reference + Relative MPC 理论与构建说明

## 1. 问题与目的

2026-08-31 的 Marine safe-altitude 证据已经形成三个互补事实：

1. `B1=PREDICTION_INFORMED_REFERENCE_FF` 的 0.45 s future horizontal position reference 几何可信：正式 4×3 shadow 中 12/12 evaluator PASS，relative-future position P95 matrix worst = 0.0966 m < 0.15 m；
2. 仅把 B1 future position 接入 PX4 位置环不足以打开 dynamic Reactive Landing Window：`combined_s1` 与 `rigid_body_motion_s1` 均 0 次开窗；
3. 现有 `RELATIVE_MPC` 在不改变位置 reference 的前提下，把 dynamic current horizontal tracking RMSE 从约 0.41 m 降到约 0.275–0.279 m，并把闭环最佳 lag 从约 0.45 s 降到 0.10–0.15 s；三场景均 600/600 OSQP solved、fallback=0、solve-time P95 约 0.25–0.28 ms，但 dynamic Landing Window 仍未打开。

因此下一候选不再发明 future velocity，也不调 `τ_ref`、MPC 权重、Landing Window 阈值，而组合两个已经各自有证据的能力：

```text
6-DoF future position reference
+
current deck-relative MPC acceleration feedback
+
PX4 low-level position/velocity loop
```

本阶段命名为：

```text
PREDICTION_INFORMED_REFERENCE_MPC
```

仍只允许 Marine safe-altitude tracking；不得开放 dynamic descent/contact。

## 2. 坐标、时间和输入

全部在线控制量使用 PX4 `local_ned` 与 production estimator；Ground Truth 只用于离线评分。

### 2.1 Future position reference

沿用已冻结 B1：

```text
τ_ref = 0.45 s
horizontal trusted horizon = 0.55 s
max prediction age = 0.20 s

p_ref,xy(t;τ_ref)
= p_U,xy(t) + r_D/U0,xy^pred(τ_ref)
```

其中 `r_D/U0^pred` 来自 `DeckMotionEstimator::predict()`；不能改用 GT、future simulator phase 或另一个 predictor。

### 2.2 Relative MPC state

现有 QP 状态保持不变：

```text
x_rel = [e_x, e_y, v_rel,x, v_rel,y]^T

e = p_D,current - p_U
v_rel = v_D,current - v_U
```

控制输入仍为 UAV NED horizontal acceleration：

```text
u = [a_U,x, a_U,y]^T
```

MPC 仍将 current deck-relative state 调向 0；不把 0.45 s future point伪装成新的物理 relative state，因为其导数需要 future reference velocity，而该 quantity 目前没有冻结 trusted horizon。

## 3. 组合控制结构

正常周期的数据流固定为：

```text
DeckMotionEstimator::predict()
  └─ PredictionInformedReference(τ_ref=0.45 s)
       └─ future horizontal position target

TargetStateEstimator current deck state
  └─ existing deck velocity feedforward

current deck-uav relative state
  └─ existing RelativeMpcController
       └─ bounded horizontal acceleration feedforward

future position target
+ current deck velocity feedforward
+ current-relative MPC acceleration feedforward
→ PX4 Offboard TrajectorySetpoint
```

关键点：

- B1 只改变 horizontal position reference；
- MPC QP、权重、约束、horizon、warm start、OSQP 配置全部保持现状；
- nominal MPC velocity path仍只有 current estimated deck velocity，不叠加 rule-based relative-speed damping，避免重复反馈；
- 不使用 `DeckMotionPrediction` 的 future horizontal velocity/acceleration；
- 不使用 position-derived preview velocity，因为 frozen 4×3 已得到 `POSITION_DERIVED_PREVIEW_FF_NOT_SUPPORTED`。

## 4. 为什么这个组合仍然有意义

B1 position-only smoke 已把 dynamic lag 从约 0.45 s 降到约 0.25 s，但 current horizontal error 仍大；说明 PX4 位置环看到 ahead reference 后仍缺少足够快的相对运动校正。

Relative MPC 则把 lag进一步降到约 0.10–0.15 s，并显著降低 current horizontal RMSE，但它的位置 setpoint 仍来自旧 CV predictor，因此没有利用已经验证的 0.45 s 6-DoF future position geometry。

组合候选的作用分工为：

```text
B1 future position → 提供 receding-horizon spatial lead
Relative MPC       → 提供 current-relative acceleration correction
PX4                → 完成低层位置/速度/姿态闭环
```

它不是把同一个 position error反馈两次：MPC 控的是 current deck-relative dynamic state，加速度作为 feedforward；PX4 position loop 跟踪的是 future absolute reference。

但二者可能发生对抗：当 UAV 已领先 current deck 时，MPC 会倾向把 current relative position拉回 0，而 future position reference 仍要求保持 lead。这个风险必须通过 safe-altitude SITL 实测，不允许靠理论假定其一定改善。

## 5. 正常、fallback 与安全语义

新增显式 tracking mode：

```text
PREDICTION_INFORMED_REFERENCE_MPC
```

### 5.1 B1 candidate 有效、MPC solved

- horizontal position target = B1 0.45 s future reference；
- velocity feedforward = existing current deck velocity feedforward；
- horizontal acceleration feedforward = existing Relative MPC first control。

### 5.2 B1 candidate invalid/stale

- position reference deterministic fallback 到旧 `PREDICTED_POSITION_VELOCITY_FF` 的 CV target；
- current Relative MPC 可以继续基于有效 current estimator state 求解；
- 不 hold 陈旧 future point。

### 5.3 MPC solve 失败

沿用现有安全语义：

- 禁止发布失败的 acceleration feedforward；
- reset MPC warm start；
- 使用现有 B0 adaptive rule-based fallback command；
- fallback count/status 必须可记录。

### 5.4 terminal / descent

本阶段启动和 node validation 双重禁止：

```text
PREDICTION_INFORMED_REFERENCE_MPC
+
relative descent / final descent / contact
```

因此本轮只验证约 5–7 m safe-altitude horizontal tracking。不得据此解锁 dynamic touchdown。

## 6. 实现落点

最小修改：

1. `MovingTargetTrackingController`
   - 新增 `kPredictionInformedReferenceMpc`；
   - position selection 与 B1 mode 相同：candidate 有效用 B1，无效 fallback 到 old predicted position；
   - velocity path 与 `kRelativeMpc` 相同：只保留 current deck velocity FF，不加 relative-speed damping。
2. `Px4ArucoLandingNode`
   - 新 mode 复用已有 `RelativeMpcController` 初始化、solve、debug、fallback、terminal-disengage 逻辑；
   - 同周期在线重新计算 `PredictionInformedReference`，不从 shadow topic回读；
   - B0、B1-position-only、RELATIVE_MPC 均保持原数学不变。
3. `start_sitl.sh` / formal runner
   - 新 mode 显式可选；
   - 自动把 `prediction_informed_reference.shadow_only=false`；
   - 任何 descent/final-descent flag 组合直接拒绝。

不新增 ROS message，不新增 Ground Truth 输入，不改 Landing Window 阈值。

## 7. 预注册验证顺序

首先只跑：

```text
Marine static seed1
Marine combined seed1
Marine rigid_body_motion seed1
30 s safe-altitude WAIT_LANDING_WINDOW
```

必须同时报告：

- Safety Gate / Planar Board Gate；
- OSQP solved fraction、fallback count、solve-time P95/max；
- horizontal error RMSE/P95；
- relative horizontal speed RMSE/P95；
- `error <= 0.15 m` fraction；
- `relative speed <= 0.15 m/s` fraction；
- Reactive Landing Window max satisfied duration / open count；
- static regression。

进入 4×3 formal 的门：

1. 三轮 Safety/Planar 无真实回退；
2. MPC solved fraction >= 99%，fallback count = 0 或有明确非结构性证据；
3. `combined_s1` 或 `rigid_body_motion_s1` 至少一个主要 current tracking 指标相对 standalone `RELATIVE_MPC` 继续改善；
4. dynamic `maximum_satisfied_duration_s` 相对 standalone MPC 有增加，或出现首次 Reactive Window open；
5. static 不出现明显发散/持续饱和。

若上述 3/4 均不满足，则结论冻结为：

```text
PREDICTION_INFORMED_REFERENCE_MPC_NOT_SUFFICIENT
```

不得通过事后修改 `τ_ref`、MPC 权重、Landing Window 阈值或 seed 制造通过。

## 8. 安全边界

本阶段明确禁止：

- Ground Truth 进入 controller；
- future horizontal velocity/acceleration直接进入 MPC/FF；
- 修改 `τ_ref=0.45 s`；
- 修改 frozen `0.15/0.25 m`、`0.15/0.25 m/s`、`5°/8°` Landing Window 阈值；
- 为通过 smoke 调 MPC 权重、约束或 seed；
- dynamic `rollpitch/combined/rigid_body_motion` descent/contact；
- `NAV_LAND`、自动 Disarm；
- NMPC 或 RL。

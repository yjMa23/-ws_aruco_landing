# Fixed-Lag Innovation MPC Safe-Altitude Control Authority 理论与安全边界

## 1. 研究问题

本阶段只回答一个闭环问题：冻结的 two-bin fixed-lag innovation reconstruction 若只修正 Relative-MPC 的**当前水平相对速度 state**，并在约 5 m 安全高度获得有限 control authority，是否能够改善真实闭环 tracking / readiness。

前序 safety-confidence expansion 已冻结：

```text
FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED
```

因此本阶段严格禁止把 reconstructed velocity 用于 Landing Window hard threshold、WAIT/DESCEND 授权、动态下降或接触判断。它只允许进入水平 Relative-MPC 的 control-state copy。

## 2. 坐标、时间与单位

全部水平状态使用 PX4 `local_ned`：

```text
x = North
y = East
velocity = m/s
acceleration = m/s^2
```

TargetStateEstimator innovation history 的事件时间使用 ArUco callback receipt ROS time：

```text
event_time_s = receipt_time_s
```

控制查询时间使用当前 control-cycle `now.seconds()`。history 只包含已经完成 `TargetStateEstimator::update()` 的事件，不读取未来消息、rosbag future timestamp、MotionProfile phase 或 Ground Truth。

## 3. 冻结 reconstruction

模型保持既有已验证常数，不新增 ROS 参数：

```text
history window W     = 0.40 s
recent boundary      = 0.20 s
latest event max age = 0.20 s
w_recent             = 1.0841008128249028
w_old                = -0.24123558180605872
```

令 accepted posterior horizontal velocity correction 为 `Delta v_j`，则：

```text
S_recent(t) = sum Delta v_j, 0 <= t-event_j <= 0.20 s
S_old(t)    = sum Delta v_j, 0.20 < t-event_j < 0.40 s

delta v_recon(t)
  = w_recent * S_recent(t)
  + w_old * S_old(t)
```

production 当前相对速度为：

```text
v_rel_prod = v_deck_est - v_uav_px4
```

候选 control-state 为：

```text
v_rel_candidate = v_rel_prod + delta v_recon
```

只替换 `RelativeMpcInput.relative_state.tail<2>()`。以下输入保持 production 值：

```text
relative position
prediction-informed relative-position reference
deck velocity
deck acceleration disturbance
dt
QP weights / horizon / constraints
```

## 4. Production 与 candidate 双解算

冻结 baseline 为：

```text
tracking mode = PREDICTION_INFORMED_REFERENCE_MPC
lookahead = 0.45 s
velocity_feedforward_gain = 0.25
relative_mpc.velocity_state_weight_scale = 1.0
max acceleration = 1.5 m/s^2
max increment = 0.25 m/s^2/cycle
acceleration_feedforward_scale = 1.0
use_deck_acceleration_disturbance = true
```

在启用 safe-altitude control authority 后，每个非 terminal Relative-MPC control cycle：

1. 用原始 `production_input` 调 production `RelativeMpcController`，得到 baseline result；
2. 查询 fixed-lag reconstruction；
3. reconstruction valid 时复制 `production_input`，只替换 horizontal relative velocity；
4. 用独立 candidate `RelativeMpcController` 解算 candidate result；
5. candidate result 只有满足全部 runtime gate 时才被发送；否则发送同周期 production result。

candidate solver 与 production solver 不共享 warm-start/internal state。

## 5. 实际 command-history 契约

两条解算都必须使用同一个：

```text
previous_control_xy = last actual Relative-MPC acceleration command sent to PX4
```

不能使用“上一次仅 shadow 计算但未发送的 candidate command”作为 active candidate 的 increment 基准。这样可以保证候选命令始终满足真实 actuator-facing `0.25 m/s^2/cycle/axis` contract。

当 candidate 被选中时：

```text
last_relative_mpc_control_xy = candidate first_control
```

当 candidate fallback 到 production 时：

```text
last_relative_mpc_control_xy = production first_control
candidate solver reset
```

因此下一周期 production/candidate 两条 QP 都从真实上一周期已发送 command 的 slew boundary 开始。

## 6. Candidate 有效门

candidate command 只有同时满足以下条件才允许获得 control authority：

```text
feature enabled
tracking mode == PREDICTION_INFORMED_REFERENCE_MPC
not terminal phase
relative descent disabled
final descent disabled
safe-altitude startup interlock passed
fixed-lag query valid
candidate solve success
candidate first control finite
candidate solve time finite
|a_x|, |a_y| <= 1.5 m/s^2
|a_k-a_(k-1)| per axis <= 0.25 m/s^2
```

任一条件失败即 fail closed 到同周期 production MPC result；绝不输出 zero/NaN 作为“安全 fallback”。若 production MPC 自身失败，则沿用既有 adaptive rule-based fallback，不新增第二套失败策略。

## 7. Landing Window 隔离

Landing Window 与状态机继续读取既有 production estimator：

```text
landing horizontal error = production TargetStateEstimator position - UAV position
landing relative speed   = production TargetStateEstimator velocity - UAV velocity
```

以下数据禁止进入 Landing Window：

```text
reconstructed relative velocity
candidate MPC result
candidate active/fallback status
candidate solver history
```

所以 control-authority candidate 只能通过改变真实 UAV 闭环轨迹间接影响之后的 production observation；不能直接改变当周期安全判据。

## 8. Runtime 参数与默认行为

新增且仅新增一个控制授权参数：

```text
fixed_lag_innovation_mpc_control_authority.enabled = false
```

冻结 reconstruction 常数不参数化。

`false` 时：

```text
production command path byte-for-byte保持既有路径
candidate solver不获得command authority
```

可保留已有 `fixed_lag_innovation_mpc_shadow.enabled` 作为纯诊断开关，但同一运行中 active control-authority 模式不依赖 shadow 开关，也不允许 shadow 的 private previous-control state 影响 active candidate。

## 9. Startup interlock

控制授权参数为 `true` 时，节点和启动脚本必须拒绝不满足以下条件的配置：

```text
tracking mode == PREDICTION_INFORMED_REFERENCE_MPC
prediction_informed_reference.shadow_only == false
relative descent == false
final descent == false
auto land == false
terminal contact active/rehearsal == false
safe-altitude rendezvous target >= 7.0 m PX4 local altitude
```

当前 Marine deck 顶面约在 PX4 local altitude 2 m 附近，因此 `rendezvous_altitude >= 7.0 m` 对应约 5 m deck-relative safe altitude。该门是实验启动安全约束，不改变 Landing Window `maximum_relative_height`。

## 10. Telemetry 与 provenance

active candidate 必须发布固定语义 telemetry，至少包括：

```text
control sequence
query time
candidate enabled
query valid
query fallback reason
production v_rel N/E
reconstruction N/E
candidate v_rel N/E
production first control N/E
candidate first control N/E
selected first control N/E
candidate solve success/status/solve time
command contract valid
candidate command active
fallback reason
```

Ground Truth、future horizontal twist 和 motion phase 不进入该消息的 runtime input。

## 11. 失效条件

以下任一情况都不能把本方法描述为可生产动态降落 controller：

- design closed-loop readiness 无预注册改善；
- candidate 造成任一 design episode readiness 回退超过 0.10 s；
- relative-speed RMSE 回退超过 10%；
- solver/nonfinite/deadline/command-contract 出现 safety regression；
- runtime Ground Truth/future horizontal twist usage 非 0；
- 需要按 seed/scenario 调 coefficient、threshold 或 dwell 才能通过；
- 必须让 reconstructed velocity 直接进入 Landing Window 才能获得结果。

## 12. 能力边界

即使后续 held-out safe-altitude Gate C PASS，本方法也只得到：

```text
SAFE_ALTITUDE_HORIZONTAL_CONTROL_CANDIDATE_SUPPORTED
```

它不自动获得：

```text
dynamic descent authority
final descent authority
touchdown/contact authority
NAV_LAND
automatic Disarm
Landing Window safety-state authority
```

动态下降仍必须另立计划，并满足 reproducible true readiness `>=1.00 s`、online GT-valid open、false-open transition=`0`、static/rollpitch no-material-regression 等现有退出门。

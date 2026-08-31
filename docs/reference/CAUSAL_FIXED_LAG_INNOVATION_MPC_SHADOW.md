# Causal Fixed-Lag Innovation MPC Shadow 理论与安全边界

## 1. 目标与阶段边界

本文件冻结 `FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN` 之后的第一版 production-shadow 设计。

本阶段的目标不是把 reconstruction 接入生产控制，而是建立一个 **default-off、MPC-only、无 command authority** 的在线 shadow，用真实 production estimator 更新历史重建 current relative velocity，并在独立的 Relative-MPC 实例中计算候选 first control，供 causal equivalence、command isolation 和后续 safe-altitude A/B 评估。

本阶段继续禁止：

- 修改 production `TargetStateEstimator` 状态或参数；
- 用 reconstruction 改 production Relative-MPC input；
- 用 shadow first control 改 PX4 setpoint / acceleration feedforward；
- 修改 Landing Window、状态机、下降/接触逻辑；
- Ground Truth、MotionProfile phase 或 future horizontal twist 进入 runtime candidate；
- dynamic `rollpitch/combined/rigid_body_motion` 下降与接触；
- `NAV_LAND`、automatic Disarm；
- runtime coefficient fitting、parameter sweep、scenario/seed 特例。

即使本 shadow 后续全部通过，也只允许另立阶段设计 **safe-altitude production-control A/B**；不能直接解锁 dynamic descent。

## 2. 已审计的 production 数据流

### 2.1 TargetStateEstimator update

`Px4ArucoLandingNode::aruco_pose_callback()` 在 callback 入口记录：

```text
receipt_time = get_clock()->now()
```

图像采样时间来自 `PoseStamped.header.stamp`：

```text
sample_time_s = header.stamp.sec + 1e-9 * header.stamp.nanosec
```

production estimator 调用保持：

```text
target_state_estimator_->update(marker_pose_ned.translation, sample_time_s)
```

`TargetStateUpdateStatus` 固定语义为：

```text
kInitialized
kUpdated
kReinitialized
kRejectedInvalidInput
kRejectedNonMonotonicTime
kRejectedOutlier
```

当前节点已经在每次 estimator update 后发布：

```text
/landing/target_state_estimator/replay_provenance/update
```

14-field replay schema 已包含：

```text
sequence
receipt_time_s
sample_time_s
measurement position N/E/D
status
estimate_valid
posterior position N/E/D
posterior velocity N/E/D
```

因此 online shadow 不需要新增 Ground Truth 或未来量来构造 innovation history。

### 2.2 Frozen accepted velocity-correction semantics

frozen offline evaluator 并不读取 Kalman gain 或 measurement innovation 本身，而是从 estimator posterior velocity 重建“accepted velocity correction”。

令第 `k` 个 replay event 的有效 estimator posterior horizontal velocity 为：

```text
v_post,k = [v_N,k, v_E,k]
```

令 `v_internal,k-1` 为前一 event 后 estimator 的最后一个 valid posterior velocity。则只有当：

```text
status_k == kUpdated
estimate_valid_k == true
sample_time_k strictly increases
v_internal,k-1 exists
```

时定义：

```text
Delta v_k = v_post,k - v_internal,k-1
```

任何 `estimate_valid=true` 的 event 都会更新 `v_internal`，包括 estimator 内部时间已经推进但 measurement 最终被 reject 的 event；但是只有 `kUpdated` 的 `Delta v_k` 可进入 accepted history。

这必须与现有 Python replay parser 完全一致，不允许在 production shadow 中改成：

- position innovation；
- raw measurement difference；
- Kalman gain times innovation 的新接口；
- 只相对“上一个 accepted update”求差；
- future velocity difference。

### 2.3 Production Relative-MPC current state

production control cycle 当前构造：

```text
relative_position_xy = deck_position_xy - uav_position_xy
relative_velocity_xy = deck_velocity_xy - uav_velocity_xy
```

并写入：

```text
RelativeMpcInput.relative_state = [e_N, e_E, vrel_N, vrel_E]
RelativeMpcInput.deck_velocity_xy = production deck velocity
RelativeMpcInput.deck_acceleration_xy = existing production value
RelativeMpcInput.previous_control_xy = production previous control
```

第一版 shadow **只允许替换 `relative_state.tail<2>()`**。`deck_velocity_xy`、`deck_acceleration_xy`、position state、dt、QP weights/constraints/horizon 和 production reference 均保持不变。

这与 frozen sequential evaluator 的 `helper_row_with_relative_velocity()` 语义一致：candidate 改 current relative velocity 输入，但不同时改 MPC deck-velocity/disturbance channel。

## 3. Frozen two-bin reconstruction

运行时模型固定为：

```text
history window = 0.40 s
recent bin     = 0.00 <= age <= 0.20 s
old bin        = 0.20 < age < 0.40 s

w_recent =  1.0841008128249028
w_old    = -0.24123558180605872
```

定义：

```text
S_recent(t) = sum Delta v_j, 0.00 <= t - t_event,j <= 0.20 s
S_old(t)    = sum Delta v_j, 0.20 <  t - t_event,j < 0.40 s

delta v_recon(t)
  = w_recent * S_recent(t)
  + w_old    * S_old(t)

vrel_shadow(t)
  = vrel_production(t) + delta v_recon(t)
```

N/E 共用同一对 scalar coefficient；禁止 intercept、cross-axis mixing、ridge、online adaptation 和 coefficient clamp。

系数 provenance 固定来自：

```text
design/train:
  combined_s1
  rigid_body_motion_s1

held-out:
  combined_s2
  combined_s3
  rigid_body_motion_s2
  rigid_body_motion_s3
```

frozen fit：

```text
rank(X)   = 2
kappa2(X) = 3.152733894265189
w_recent  = 1.0841008128249028
w_old     = -0.24123558180605872
```

held-out offline promotion 已通过，完整证据见：

```text
docs/results/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md
```

## 4. Runtime causality 与时间语义

### 4.1 Runtime event time

第一版 online shadow 使用现有 callback `receipt_time_s` 作为 estimator event 的 runtime causal age time：

```text
event_time_s = receipt_time_s
```

原因：

- 它在 estimator update 前已经由 production node 在线获得；
- 不依赖 message future stamp、Ground Truth 或 rosbag metadata；
- 已由现有 replay provenance 明确记录；
- production freshness bookkeeping 已使用 receipt-time 语义。

history event 只允许在 `TargetStateEstimator::update()` 返回后提交到 shadow history。因此即使 event metadata 的 `receipt_time_s` 早于 update completion，candidate 也不可能在该 update 完成之前看到该 correction；不会产生 future leakage。

### 4.2 Frozen-bag timebase compatibility gate

历史 frozen evaluator 以 rosbag message publish timestamp 作为 `bag_time_s` 做 event age。production shadow 改用 replay field 中的 `receipt_time_s` 前，下一 implementation stage **必须先**增加 receipt-time replay 模式，并在同一 frozen six-bag split 上重新执行全部 gate。

必须同时满足：

```text
conclusion = FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN
rank / coefficient source unchanged
4/4 held-out candidate finite
all qualifying held-out events available
improving fraction >= 70%
worsening fraction <= 15%
mean one-step true-speed reduction >= 0.005 m/s
4/4 held-out episode mean effect > 0
worst held-out relative-velocity P95 ratio <= 1.10
Ground Truth runtime leakage = 0
future horizontal twist usage = 0
```

若 receipt-time semantics 使任一 gate 失败，立即停止 production C++ 集成；不得通过改 bin、window、coefficient 或 seed 重新获得 PASS。

## 5. History continuity 与 fail-closed

shadow history 必须保持 replay evaluator 的连续段语义。

### 5.1 Segment reset

以下任一条件出现时，当前 valid history segment 立即失效：

```text
kInitialized
kReinitialized
kRejectedInvalidInput
kRejectedNonMonotonicTime
kRejectedOutlier
estimate invalid
nonfinite posterior velocity
nonfinite reconstructed Delta v
sequence gap / duplicate
sample_time non-monotonic
```

sequence 必须严格 `+1`。如果发生 gap/duplicate，shadow 不得猜测缺失 correction。

### 5.2 Query availability

在 control query time `t`，candidate 只有同时满足以下条件才 `valid=true`：

```text
latest event is a valid continuous kUpdated event
0 <= t - latest_event_time <= 0.20 s
valid continuous segment covers complete open-left 0.40 s history
at least one accepted update lies in the requested history
all bin sums and reconstructed correction finite
```

完整窗口边界固定为：

```text
(t - 0.40 s, t]
```

recent/old 分界固定为：

```text
recent: [t - 0.20 s, t]
old:    (t - 0.40 s, t - 0.20 s)
```

也就是 exact `0.20 s` event 属于 recent；exact `0.40 s` event 被排除。

### 5.3 Identity fallback

history 不可用时：

```text
vrel_shadow = vrel_production
correction  = [0, 0]
candidate_valid = false
```

必须发布唯一 fallback reason；不得使用 partially covered window、last-known correction 或 zero-order hold 伪造可用 candidate。

## 6. Shadow Relative-MPC 结构

### 6.1 独立 solver state

shadow 必须使用独立的 `RelativeMpcController` 实例，不得复用 production solver 的 warm-start/internal state。

shadow solver 参数必须逐项复制 production frozen Relative-MPC 参数：

```text
sample_period_s
horizon_steps
state weights / terminal state weights
control / increment weights
speed slack weight
maximum UAV speed
maximum acceleration
maximum acceleration increment
acceleration/deck-disturbance settings
maximum speed slack
OSQP iterations/tolerances/time limit/warm start
active constraint tolerance
```

不新增 shadow-only QP 参数。

### 6.2 独立 previous-control history

frozen sequential evaluator 中每个 variant 都传播自己的 previous control。因此 online shadow 必须维护：

```text
last_shadow_relative_mpc_control_xy
```

shadow input：

```text
shadow_input = exact copy of production mpc_input
shadow_input.relative_state.tail<2>() = vrel_shadow
shadow_input.previous_control_xy = last_shadow_relative_mpc_control_xy
```

shadow solve 成功且 first control finite 时更新 shadow previous control；shadow solve 失败/nonfinite 时 shadow controller 自身 reset、shadow previous control 清零，但**不得**触发 production fallback 或修改 production counter。

### 6.3 Terminal / non-MPC phases

当 production Relative-MPC 本来就不参与求解，例如 terminal rule-based tracking 或当前 tracking mode 不是 Relative-MPC family 时：

- 不执行 candidate shadow solve；
- shadow solver reset；
- shadow previous control 清零；
- estimator innovation history可以继续由 estimator update 独立维护；
- 发布明确 `NOT_SOLVED_*` status。

第一版允许的 production tracking modes 仅为当前已经使用 Relative-MPC 的模式：

```text
RELATIVE_MPC
RELATIVE_MPC_ACCELERATION_ONLY_XY
PREDICTION_INFORMED_REFERENCE_MPC
```

## 7. Default-off 与 command isolation

唯一新运行参数预注册为：

```text
fixed_lag_innovation_mpc_shadow.enabled: false
```

默认 YAML 必须为 `false`。

以下值**不得**做成可调 ROS parameter：

```text
history window
bin boundary
w_recent
w_old
```

它们作为 frozen constants 实现并在 diagnostics 中发布。

当 `enabled=false`：

- 不执行 reconstruction query；
- 不执行第二个 QP solve；
- 不改变 production timing path 之外的任何 command state；
- 可保持 publisher 存在，但不得发布伪造的“有效 shadow result”。

当 `enabled=true`：

- shadow 输出只写 shadow-owned members/topics；
- production `relative_mpc_result_`、`last_relative_mpc_control_xy_`、fallback counter、position/velocity/acceleration setpoint、Landing Window、state transition 和 safety monitor 均不得由 shadow 写入；
- shadow failure 只能改变 shadow status。

## 8. 预注册 telemetry / replay contract

实现阶段必须新增一条 control-cycle replay provenance topic：

```text
/landing/fixed_lag_innovation_mpc_shadow/replay_provenance/control
```

message 第一版使用 `std_msgs/msg/Float64MultiArray`，字段顺序固定为：

```text
0  sequence
1  query_time_s
2  candidate_valid
3  fallback_reason_code
4  latest_age_valid
5  latest_age_s
6  recent_sum_n_mps
7  recent_sum_e_mps
8  recent_count
9  old_sum_n_mps
10 old_sum_e_mps
11 old_count
12 reconstruction_n_mps
13 reconstruction_e_mps
14 production_vrel_n_mps
15 production_vrel_e_mps
16 shadow_vrel_n_mps
17 shadow_vrel_e_mps
18 shadow_previous_control_n_mps2
19 shadow_previous_control_e_mps2
20 shadow_solve_status
21 shadow_success
22 shadow_first_control_n_mps2
23 shadow_first_control_e_mps2
24 shadow_solve_time_ms
25 shadow_command_contract_valid
26 production_first_control_n_mps2
27 production_first_control_e_mps2
28 production_success
29 terminal_phase
30 tracking_mode
```

所有 fields 必须 finite；不可用 scalar 使用 `0.0`，并由对应 valid/status field 区分，禁止用 NaN 作为日志 sentinel。

同时新增：

```text
/landing/fixed_lag_innovation_mpc_shadow/status
```

`std_msgs/msg/String`，用于人类可读状态；正式 evaluator 只依赖 fixed numeric replay schema，不解析自由文本。

`fallback_reason_code` 预注册：

```text
0 = NONE
1 = DISABLED
2 = NO_ESTIMATOR_EVENT
3 = HISTORY_RESET_OR_GAP
4 = LATEST_EVENT_STALE
5 = INSUFFICIENT_0P40S_COVERAGE
6 = NONFINITE_HISTORY
7 = PRODUCTION_INPUT_INVALID
8 = TERMINAL_PHASE
9 = NON_RELATIVE_MPC_MODE
10 = SHADOW_SOLVE_FAILED
11 = SHADOW_RESULT_NONFINITE
12 = SHADOW_COMMAND_CONTRACT_VIOLATION
```

不得根据结果新增“忽略失败继续用 candidate”的 code path。

## 9. Command contract

shadow first control 必须服从与 production 相同的硬约束：

```text
abs(a_N) <= 1.5 m/s^2
abs(a_E) <= 1.5 m/s^2
abs(a_N - a_prev_N) <= 0.25 m/s^2/cycle
abs(a_E - a_prev_E) <= 0.25 m/s^2/cycle
```

contract violation 只作为 shadow FAIL 证据，不能 clamp 后继续宣称原始 solve PASS。

## 10. 分阶段授权门

### 10.1 文档冻结阶段（当前）

只允许完成本文件与 build guide，并同步活跃文档后提交。禁止 production code / YAML / launch / SITL 修改。

### 10.2 Implementation-only stage（文档 commit 之后）

顺序固定：

1. 先实现 receipt-time frozen-bag compatibility replay；
2. 兼容性 gate PASS 后，才实现 ROS-free history/reconstruction class；
3. 加入 node default-off shadow integration、独立 solver 和 replay telemetry；
4. 补齐单元/集成静态测试；
5. `colcon build/test` 全通过；
6. 不运行新 SITL；
7. 同步文档并提交 implementation commit。

若第 1 步失败，不得继续第 2–4 步。

### 10.3 Clean-commit production-shadow validation stage

只能从 implementation clean commit 运行 safe-altitude validation。最少必须证明：

```text
Ground Truth runtime leakage = 0
future horizontal twist usage = 0
production command-value difference caused by shadow = exactly 0
production state-transition difference caused by shadow = 0
shadow replay strict equivalence = PASS
candidate reconstruction strict equivalence = PASS
shadow solve failure/nonfinite/contract violation = 0
production Relative-MPC fallback/deadline regression = 0
static/rollpitch safety regression = 0
```

production command-value equality 指位置/速度/加速度 setpoint 数值、enable flags 和状态转换一致；不要求 wall-clock publish timestamp bitwise 相同。

只有上述隔离门通过后，才允许把 shadow first-control 的 tracking/readiness counterfactual 作为下一阶段设计依据。

## 11. Shadow validation 不等于动态着陆授权

production-shadow PASS 后仍必须新建计划并提交，才能考虑 safe-altitude command-authority A/B。任何后续 candidate 若要进入 production control，仍必须满足：

```text
Safety Gate = PASS
Ground Truth leakage = 0
false-open = 0
combined/rigid true readiness reaches frozen 1.00 s gate on pre-registered evidence
static/rollpitch no material regression
```

只有 Dynamic Landing Readiness Closure 真正通过后，才允许讨论动态下降；本 shadow 本身不改变这一边界。

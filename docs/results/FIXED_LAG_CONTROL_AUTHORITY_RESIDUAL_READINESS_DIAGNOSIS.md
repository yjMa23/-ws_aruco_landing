# Fixed-Lag Control-Authority Residual Readiness Diagnosis

## 1. 结论

本阶段只读取 clean commit `deb7818fb2e28cbb4ae34efa86003bd3b033679f` 生成的四个 seed1 design Bag，不运行新 SITL，不读取 seed2/3，不修改 production controller、Landing Window、fixed-lag 系数或任何安全阈值。

冻结结论：

```text
FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED
```

velocity-only fixed-lag control authority 之后确实仍存在 residual readiness break，但把此前冻结的 position innovation reconstruction 仅作为 Relative-MPC 当前水平 position state 增量，并不能产生足够大的 command-level 改善。该结果否定的是“在现有 velocity-only candidate 上直接叠加 frozen position correction”这条最小增量路线，不否定 position reconstruction 的离线 state-accuracy 正证据。

## 2. 输入与数据隔离

唯一输入：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_baseline/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_baseline/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

Ground Truth 只用于：

- residual-break 分类；
- 单步真实 horizontal-error / relative-speed scoring；
- deck/UAV source-error decomposition。

Ground Truth 不进入 runtime，也不用于重新拟合系数。

冻结 position reconstruction：

```text
history window = 0.40 s
recent boundary = 0.20 s
w_p_recent = 0.2412413368420786
w_p_old    = -0.09532652847865214
```

## 3. evaluator 双时钟修复

初版 evaluator 曾错误得到 `0%` position availability。根因不是 reconstruction 失效，而是 control-authority telemetry 同时包含：

- `ControlAuthorityRecord.bag_time_s`：rosbag receipt-time；
- `query_time_s`：ROS / simulation clock。

而 residual `SampleInput.time_s` 位于 rosbag receipt-time 域。初版错误使用 `query_time_s` 与 `SampleInput.time_s` 配对，导致 telemetry pairing 全部失败。

修复后统一使用 `record.bag_time_s` 做 telemetry pairing；position fixed-lag history 本身仍按已冻结的 receipt-time/query-clock 契约计算。新增单测显式覆盖“bag time 与 ROS query time 相差约千秒/几十秒时仍必须按 bag receipt time 配对”的情况。

修复后：

```text
combined_s1_control position availability = 60/60 = 100%
rigid_s1_control    position availability = 62/62 = 100%
aggregate           position availability = 122/122 = 100%
```

因此初版临时 `0% availability` 输出不构成研究结论。

## 4. residual cohort

只统计 formal GT-safe 连续区间达到 `>=0.20 s`、但在冻结 `1.00 s` dwell 前被打断的事件。

### combined_s1_control

```text
residual events = 13
POSITION_ONLY = 2
SPEED_ONLY = 10
NON_TARGET_ONLINE_GATE = 1
tail samples = 60
```

### rigid_body_motion_s1_control

```text
residual events = 13
POSITION_ONLY = 2
SPEED_ONLY = 11
tail samples = 62
```

aggregate tail cohort=`122` samples / `2` episodes，超过预注册 `>=20 samples / >=2 episodes` sufficiency gate。残差明显仍以 relative-speed break 为主，而不是 position-only break。

## 5. helper provenance

V0 使用 runtime telemetry 中已经实际进入 active candidate 的 reconstructed relative velocity、production position、production disturbance 和上一周期真实 acceleration；P0 使用 production relative velocity，其余输入保持相同。

结果：

```text
candidate_vrel telemetry vs control sample state error = 0 exactly
```

V0 replay selected-control P95：

```text
combined = 2.9610e-05 m/s^2
rigid    = 7.5623e-05 m/s^2
```

P0 replay production-control P95：

```text
combined = 1.0373e-07 m/s^2
rigid    = 1.0998e-06 m/s^2
```

均远小于 frozen `0.03 m/s^2` provenance gate，因此 ROS-free helper 与 active runtime command provenance 足够一致。

## 6. P1：仅加入 frozen position correction

P1 保持：

- velocity = runtime active velocity candidate；
- deck velocity / acceleration = production input；
- previous control = 上一周期真实发送 acceleration；
- Relative-MPC cost / horizon / constraints = production frozen config；
- Landing Window = 不修改。

唯一变化：

```text
[e_x, e_y] -> [e_x + delta_p_n, e_y + delta_p_e]
```

122 个 residual tail sample 全部 solve 成功且 command contract 合法：

```text
solve failure = 0
command contract violation = 0
```

但 command-level material effect 明显不足。

### combined

```text
mean one-step horizontal-error reduction = 3.2755e-05 m
mean one-step relative-speed reduction    = 0.0015745 m/s
position improving fraction (>0.005 m)   = 0%
position worsening fraction (<-0.005 m)  = 0%
increment binding                         = 32/60
```

### rigid

```text
mean one-step horizontal-error reduction = 1.6338e-05 m
mean one-step relative-speed reduction    = 0.0010765 m/s
position improving fraction (>0.005 m)   = 0%
position worsening fraction (<-0.005 m)  = 0%
increment binding                         = 34/62
```

aggregate：

```text
mean one-step horizontal-error reduction = 2.4412e-05 m
material position improving fraction     = 0%
material position worsening fraction     = 0%
```

虽然两轮 mean effect 均为正、relative-speed 也没有 material regression，但改善量比预注册 `0.005 m` material-effect threshold 小约两个数量级，因此 promotion gate FAIL。

## 7. source-error context

residual tail 仍同时存在 deck/UAV state error。

combined tail：

```text
deck position error mean/P95 = 0.0967 / 0.1516 m
deck velocity error mean/P95 = 0.1675 / 0.2492 m/s
UAV  position error mean/P95 = 0.0816 / 0.1614 m
UAV  velocity error mean/P95 = 0.0639 / 0.0898 m/s
```

rigid tail：

```text
deck position error mean/P95 = 0.0912 / 0.1599 m
deck velocity error mean/P95 = 0.1429 / 0.2289 m/s
UAV  position error mean/P95 = 0.0936 / 0.1516 m
UAV  velocity error mean/P95 = 0.0632 / 0.0840 m/s
```

velocity error 仍主要集中在 deck-state side；position 则仍表现为 deck/UAV mixed error。这与此前 multi-channel diagnosis 一致。

## 8. Gate

```text
cohort sufficient                    PASS
position availability >=95%          PASS
P1 solve                             PASS
P1 command contract                  PASS
helper provenance                    PASS
position material-effect             FAIL
positive mean effect both episodes   PASS
relative-speed non-regression        PASS
promotion                            FAIL
```

最终冻结：

```text
FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED
```

加入 bag-time/query-time regression test 后，fresh 全工作区回归为：

```text
492 tests, 0 errors, 0 failures, 0 skipped
```

禁止下一步把 position coefficients、history window、MPC position weight 或 acceleration increment 当成调参旋钮继续试。

## 9. 下一步边界

下一步只允许继续做 residual **speed** headroom diagnosis：在两个现有 control Bag 的 residual tail 上，保持相同上一周期真实 acceleration、相同 position、相同 production disturbance/constraints，比较 runtime fixed-lag velocity candidate 与 offline oracle current relative velocity 的 command/one-step speed headroom，并单独检查 deck-acceleration disturbance oracle upper bound。

该诊断只用于区分：

- velocity reconstruction accuracy bottleneck；
- acceleration / slew control-authority bottleneck；
- deck-acceleration disturbance-model bottleneck；
- mixed bottleneck。

在该分类完成前仍禁止新 active controller、held-out seed2/3、dynamic descent/contact、`NAV_LAND` 与 automatic Disarm。

# Landing Window Accepted-Marker Position Envelope Guard 理论

## 1. 背景

split-channel qualification 已冻结：

```text
velocity persistent guard: SUPPORTED, T_v=0.20 s
position control-cycle raw guard: NOT_SUPPORTED
```

position mandatory horizontal false-open 前 1 s 中：

```text
raw marker candidate availability = 20/20
baseline/raw/GT max = 0.13364 / 0.17158 / 0.20968 m
```

accepted marker event cadence 实测约 `0.05 s`，但 raw error 在约 `0.14/0.16 m` 间交替，使单周期 `raw>0.15 m` evidence 无法持续最短 `0.10 s`。

本设计不降低原 `0.15 m` safety threshold，也不缩短 persistence dwell，而是只对 accepted marker event stream 做一个**因果保守上包络**。

## 2. 输入与时间语义

允许输入：

```text
/landing/marker_pose_ned
/fmu/out/vehicle_local_position_v1
production horizontal-error estimate
rosbag/runtime receipt time
```

禁止：

- Ground Truth candidate input；
- future marker event；
- scenario phase；
- future horizontal twist；
- covariance safety margin。

marker event 必须满足：

```text
t_event <= t_query
age <= 0.20 s
```

## 3. Raw marker relative-position error

每个 accepted marker event `k`：

```text
r_raw(k) = p_marker,xy(k) - p_uav,xy(k)
e_raw(k) = ||r_raw(k)||
```

PX4 local position只允许 latest-before-event causal pairing。

## 4. Causal max envelope

固定 event envelope window：

```text
W_env = 0.10 s
```

在 event `k` 处：

```text
e_env(k) = max { e_raw(j) | t_k - W_env <= t_j <= t_k }
```

这是纯 causal max，不平均、不拟合、不使用未来值。

性质：

```text
e_env(k) >= e_raw(k)
```

因此它是 conservative unsafe evidence：不会把一个 raw-unsafe event 变成 safe，只可能让 unsafe evidence 保留更久。

control query `t` 使用 latest accepted envelope event：

```text
e_env(t) = e_env(k*)
k* = max{k | t_k <= t}
```

且要求 latest event age `<=0.20 s`。

## 5. Position unsafe evidence

保持 production enter threshold：

```text
E_enter = 0.15 m
```

只在 production horizontal estimate 判 safe 时记录 disagreement：

```text
E_p_env(t) = valid(e_env)
             && e_est(t) <= 0.15 m
             && e_env(t) > 0.15 m
```

该 evidence 本身不直接授权或改变 estimate。

## 6. Persistent veto

仍使用上一 split-channel stage 冻结的 dwell grid：

```text
T_p ∈ {0.10, 0.15, 0.20, 0.25, 0.30} s
```

`E_p_env` 连续至少 `T_p` 才产生 position veto。

选择规则不变：design set 中满足 hard gates 的**最大 dwell**。

## 7. Velocity guard 继承

velocity 不重新设计、不重新调参：

```text
T_v = 0.20 s
fixed-lag coefficients unchanged
```

只有 position envelope guard 单独 PASS 后，才允许与 frozen velocity guard 做 combined offline replay。

## 8. Design / held-out split

保持上一阶段完全相同：

### Design

```text
NEW rigid baseline
combined_s1
rigid_body_motion_s1
```

### Held-out

```text
static_s1_shadow
rollpitch_s1_shadow
combined_s2
combined_s3
rigid_body_motion_s2
rigid_body_motion_s3
```

held-out 不得参与 `T_p` 选择。

## 9. Position promotion gates

```text
candidate availability >=95% every held-out episode
mandatory NEW rigid horizontal false-open hit = PASS
held-out augmented false-open = 0
true-safe false-veto aggregate <=15%
true-safe false-veto per episode <=25%
```

## 10. Combined promotion gates

使用 frozen velocity `T_v=0.20 s` + selected position `T_p`：

```text
NEW rigid augmented false-open = 0
held-out dynamic augmented false-open = 0
GT-valid open retention = 100%
true-safe false-veto aggregate <=20%
true-safe false-veto per episode <=30%
```

## 11. 失败边界

若 position envelope guard 仍无 design dwell 通过，或 held-out retention/false-open 失败，则冻结：

```text
LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED
```

不得在同阶段继续调 `W_env`、阈值、dwell grid、marker age 或 fixed-lag coefficients。

失败后下一诊断方向应转向 accepted marker position 的来源级偏差（marker identity/board geometry/pose timing/PX4-local contribution），而不是继续堆 safety wrapper。

## 12. 授权边界

即使 offline PASS，也只允许下一阶段另存计划实现 default-off safety shadow；当前仍禁止 production Landing Window 修改、dynamic SITL expansion、command authority、dynamic descent/contact。

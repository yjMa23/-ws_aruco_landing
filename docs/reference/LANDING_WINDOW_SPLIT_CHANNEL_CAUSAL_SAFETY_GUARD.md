# Landing Window Split-Channel Causal Safety Guard 理论

## 1. 问题定义

现有 Reactive Landing Window 使用两个水平进入判据：

```text
||e_xy,est|| <= 0.15 m
||v_rel,est|| <= 0.15 m/s
```

并要求连续满足 `1.00 s`。frozen-Bag multi-channel diagnosis 已证明：

```text
TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR
```

即：

- velocity false-safe 主要由 deck-state estimator error 主导；
- position false-safe 是 deck-position 与 PX4 UAV-position mixed error；
- 两通道可在不同时间独立形成 false-open；
- 当前 covariance 不支持直接作为 calibrated safety margin。

因此本设计不替换 production estimate，也不调整原阈值，而是在原 Landing Window 之前定义两个**只增加拒绝**的 causal safety guard。

## 2. 安全单调性

记原 Reactive Window 单周期条件为：

```text
B(t) ∈ {false, true}
```

velocity/position guard 分别为：

```text
G_v(t), G_p(t) ∈ {false, true}
```

其中 `true` 表示额外拒绝。组合后：

```text
B_aug(t) = B(t) && !G_v(t) && !G_p(t)
```

因此恒有：

```text
B_aug(t) => B(t)
```

即该结构不能比现有 Landing Window 更早或更多授权，只能 veto。Ground Truth 仅用于离线 qualification，不进入任何 candidate feature。

## 3. Velocity channel

### 3.1 输入

沿用已经冻结、通过 causal receipt-time compatibility 的 two-bin fixed-lag reconstruction：

```text
history = 0.40 s
recent bin = [t-0.20, t]
old bin    = (t-0.40, t-0.20)

w_recent = 1.0841008128249028
w_old    = -0.24123558180605872
```

production baseline relative velocity：

```text
v_b(t) = v_deck,est(t) - v_uav,PX4(t)
```

fixed-lag candidate：

```text
v_c(t) = v_b(t) + w_recent * Δv_recent(t) + w_old * Δv_old(t)
```

只允许 accepted TargetStateEstimator velocity innovation history；future twist、Ground Truth、scenario phase 禁止进入 candidate。

### 3.2 单周期 unsafe evidence

固定 production threshold：

```text
V_enter = 0.15 m/s
```

只在 production velocity 判据本身认为 safe 时评估 disagreement：

```text
E_v(t) = valid(v_c)
         && ||v_b(t)|| <= V_enter
         && ||v_c(t)|| > V_enter
```

该 evidence 不直接 veto；必须持续满足预注册 dwell `T_v`。

### 3.3 Persistent velocity veto

若 `E_v` 在连续时间区间内保持至少 `T_v`：

```text
G_v(t) = true
```

一旦 evidence 消失，persistent timer 清零。candidate invalid/nonfinite 时 qualification 视为不可用；生产设计若未来获授权必须 fail closed，但本阶段先通过 availability gate 证明该路径足够可用。

## 4. Position channel

### 4.1 独立 causal raw-visual candidate

使用已被 online pipeline 接受并发布的：

```text
/landing/marker_pose_ned
```

记最新 accepted marker absolute deck position：

```text
p_marker(t_m)
```

匹配当前 PX4 local position：

```text
p_uav(t)
```

构造 raw visual relative-position candidate：

```text
r_raw(t) = p_marker,xy(t_m) - p_uav,xy(t)
```

只在：

```text
0 <= t - t_m <= 0.20 s
```

时有效。这里不使用 estimator covariance、Ground Truth 或 future prediction。

### 4.2 单周期 unsafe evidence

固定 production threshold：

```text
E_enter = 0.15 m
```

当 production position estimate 判 safe、但 raw visual candidate 判 unsafe：

```text
E_p(t) = valid(r_raw)
         && ||e_xy,est(t)|| <= E_enter
         && ||r_raw(t)|| > E_enter
```

### 4.3 Persistent position veto

若 `E_p` 持续至少 `T_p`：

```text
G_p(t) = true
```

一旦 evidence 消失，timer 清零。

## 5. 为什么采用 persistence 而不是新的 magnitude margin

上一 qualification 已证明，把 fixed-lag candidate 直接放进 `0.15 m/s` threshold 会导致 held-out physically-safe false-veto=`47.69%`。因此本阶段不新加事后 magnitude margin，也不重新拟合 fixed-lag 系数，而只检验：

> “candidate 与 production 在安全边界上的分歧是否具有足够时间持续性，能够区分短时噪声与会形成 1.00 s false-open 的系统性 false-safe。”

同理 raw visual position 只作为 independent veto evidence，不替代 estimator state。

## 6. Dwell 候选与选择规则

在观察 qualification 结果前固定：

```text
T ∈ {0.10, 0.15, 0.20, 0.25, 0.30} s
```

velocity 与 position 分别选择 `T_v / T_p`。

选择只允许使用 design episodes。确定性规则：

1. 必须消除 design set 中所有对应 channel false-open；
2. design physically-true-safe false-veto aggregate `<=15%`；
3. 每 episode `<=25%`；
4. 若多个 dwell 通过，选择**最大的 dwell**，优先保留 true-safe 状态；
5. 无任何 dwell 通过则该 channel=`NOT_SUPPORTED`，不得转向 held-out 调参。

## 7. Design / held-out split

### 7.1 Design

```text
NEW rigid false-open baseline:
results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/
  rigid_body_motion_s1_baseline/bag

historical design controls:
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
```

### 7.2 Held-out

```text
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag
results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

held-out 不参与 `T_v/T_p` 选择。

## 8. Promotion gates

### 8.1 Channel-level

每个 channel 必须：

```text
candidate availability >= 95% in every held-out episode
all design false-opens of that channel eliminated
held-out new Ground-Truth false-open count = 0
held-out physically-true-safe false-veto aggregate <= 15%
held-out physically-true-safe false-veto per episode <= 25%
```

### 8.2 Combined guard

只有 velocity 和 position 两条都单独通过，才组合：

```text
B_aug = B && !G_v && !G_p
```

组合后必须：

```text
NEW rigid augmented false-open = 0
held-out dynamic false-open = 0
no new GT-invalid open
GT-valid production-open transition retention = 100%
physically-true-safe false-veto aggregate <= 20%
per episode <= 30%
```

static/rollpitch 中若原 open 本身为 GT-invalid，不要求 retention；只要求不新增 false-open。任何 GT-valid open 必须 100% 保留。

## 9. 失败边界

以下任一成立则冻结 `NOT_SUPPORTED`：

- velocity 或 position 无 design dwell 通过；
- held-out 需要重新选 dwell；
- candidate availability 不足；
- false-open 仍存在；
- true-safe false-veto 超门；
- 需要改变 `0.15 m / 0.15 m/s / 1.00 s`；
- 需要 Ground Truth、future horizontal twist 或 scenario phase 才能工作。

## 10. 授权边界

即使 offline qualification PASS，也只允许下一阶段另存计划实现 default-off safety shadow。当前仍禁止：

- 修改 production Landing Window；
- dynamic shadow seed 扩展；
- command authority；
- dynamic descent/contact；
- `NAV_LAND` / auto Disarm。

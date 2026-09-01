# DeckMotion UAV-Origin Compensation Input-Consistency Upper-Bound Diagnosis

## 1. 问题定义

`DeckMotionEstimator` 的 translation state 使用：

```text
x = [p_rel, v_deck, a_deck]
p_rel = p_deck - p_uav
```

其中 position measurement 是相对位置，但 velocity / acceleration state 表示甲板自身 NED 运动。因此从 `t_{k-1}` propagation 到 `t_k` 时，模型先按甲板状态推进，再显式扣除 UAV 原点位移：

```text
p_rel,k^- = p_rel,k-1^+
           + v_deck,k-1^+ Δt
           + 1/2 a_deck,k-1^+ Δt²
           - Δp_uav,input
```

production 使用梯形积分：

```text
Δp_uav,input = 1/2 (v_uav,k-1 + v_uav,k) Δt
```

上一阶段 ideal relative-position upper bound 表明：

- ideal relative-position value + production R 能明显降低 acceleration RMSE，但 best lag 仍为 `0.30 s`；
- 把 horizontal R 进一步压到 near-exact 后 best lag 可降到 `0 s`，但 acceleration 出现严重 spike。

因此必须先判断：高带宽 spike / residual lag 是否来自 `p_rel` measurement 与 UAV-origin velocity input 在同一 sample interval 上不一致，而不是继续调 CA/Singer/R/Q。

## 2. 坐标、时间与单位

所有 horizontal state / measurement 均使用 local NED：

```text
x -> North [m]
y -> East  [m]
velocity -> [m/s]
acceleration -> [m/s²]
```

formal estimator `INPUT.sample_time_s` 是 estimator measurement sample time。offline physical deck/UAV Ground Truth 使用 simulation message header time。

Ground-Truth UAV velocity来自 `/simulation/uav/ground_truth_pose` 的 position，按 simulation header time做 centered finite difference；在 formal `INPUT.sample_time_s` 上仅做线性插值：

```text
v_uav,NE^GT(t_k) = linear_interp(header_time, physical_uav_velocity)
```

禁止使用 receipt-time 对 UAV oracle velocity 做插值，因为 estimator origin compensation发生在 measurement sample-time dynamics 上。

## 3. 冻结 production CA semantics

所有 candidate 均保持：

- state `[p_rel, v_deck, a_deck]`；
- production constant-acceleration transition；
- production white-jerk process covariance；
- production initial covariance；
- production maximum prediction substep；
- vertical position / UAV velocity value；
- formal event ordering；
- formal `INITIALIZED / UPDATED / REINITIALIZED / rejected` status sequence；
- trajectory source query timing。

candidate 不允许根据自身 NIS改变 accepted measurement set。

Python recorded-input CA replay必须先复现 C++ K0：

```text
622/622 source pairing per episode
sample-time max error = 0
acceleration max error <= 1e-8 m/s²
```

否则所有 oracle结论无效。

## 4. Ideal UAV horizontal velocity

定义：

```text
v_uav,k^oracle = [v_N^GT(t_k), v_E^GT(t_k), v_D^recorded(t_k)]
```

只替换 horizontal velocity，vertical 保持 recorded，避免扩大诊断范围。

初始化时 production translation velocity state 本身使用 `uav_velocity_ned_mps`。因此 U0/U1/U2 必须在 initialization / reinitialization 输入上同步替换 horizontal UAV velocity，不能只在后续 origin displacement 中替换，否则候选语义不完整。

## 5. 三个固定 oracle

### U0 — recorded position + ideal UAV velocity + production R

```text
z_xy = z_xy^recorded
v_uav,xy = v_uav,xy^GT
R_xy = R_xy^production
```

只问：UAV-origin velocity input error单独是否足够解释 K0 current acceleration gap。

### U1 — ideal position + ideal UAV velocity + production R

```text
z_xy = p_deck,xy^GT - p_uav,xy^GT
v_uav,xy = v_uav,xy^GT
R_xy = R_xy^production
```

问：当 measurement value 与 origin input 同时物理一致，production bandwidth是否已有足够能力。

### U2 — ideal position + ideal UAV velocity + near-exact offline R

```text
z_xy = p_deck,xy^GT - p_uav,xy^GT
v_uav,xy = v_uav,xy^GT
σ_xy = 1e-6 m
```

U2 只用于理论 upper bound，绝不是 production parameter candidate。

## 6. Cross-stage oracle provenance

为防止 scorer 漂移，本阶段必须在同一实现中重新得到上一阶段：

```text
O1 = ideal position + recorded UAV velocity + production R
O2 = ideal position + recorded UAV velocity + near-exact R
```

冻结数值：

```text
combined O1 RMSE = 0.2476726658 m/s², lag=0.30 s, shared=26
rigid    O1 RMSE = 0.2292776291 m/s², lag=0.30 s, shared=30
combined O2 RMSE = 1.1535982274 m/s², lag=0.00 s, shared=46
rigid    O2 RMSE = 0.4834326821 m/s², lag=0.00 s, shared=45
```

超过 `1e-9` 数值容差或整数 count不一致即 `PROVENANCE_FAILURE`。

## 7. Input-consistency diagnostics

### 7.1 UAV velocity error

对所有 formal INPUT sample：

```text
e_v,k = v_uav,xy^recorded(t_k) - v_uav,xy^GT(t_k)
```

报告 horizontal vector error RMSE/P95/max，以及 N/E signed bias。

### 7.2 UAV displacement consistency

对相邻 production-accepted INPUT interval：

```text
Δp_uav^GT = p_uav^GT(t_k) - p_uav^GT(t_{k-1})
Δp_uav^rec = 1/2(v_uav,k-1^rec + v_uav,k^rec)Δt
Δp_uav^ideal = 1/2(v_uav,k-1^GT + v_uav,k^GT)Δt
```

报告：

```text
||Δp_uav^rec - Δp_uav^GT||
||Δp_uav^ideal - Δp_uav^GT||
```

### 7.3 Implied deck-displacement consistency

ideal relative position满足：

```text
Δp_rel^GT = Δp_deck^GT - Δp_uav^GT
```

因此使用某个 origin displacement输入时，measurement + origin所隐含的 deck displacement为：

```text
Δp_deck^implied = Δp_rel^GT + Δp_uav^input
```

分别计算 recorded-origin 与 ideal-origin 的：

```text
||Δp_deck^implied - Δp_deck^GT||
```

这直接量化上一阶段 ideal measurement 与 origin compensation之间的 interval-level physical inconsistency。

## 8. Scoring cohort

继续使用已冻结 full-future INNER cohort：

```text
combined = 127
rigid = 114
```

Ground Truth acceleration仍只用于 offline scoring / shared-feasibility oracle，不进入 runtime。

每个 U candidate报告：

- availability；
- future source usage；
- current horizontal acceleration RMSE/P95/max；
- RMSE/K0；
- fixed lag-grid `0:0.05:0.30 s` best lag；
- current-ZOH shared-feasible count。

## 9. 预注册 material-recovery gate

每个 episode必须同时：

```text
availability >= 95%
future source usage = 0
current RMSE <= 0.60 * K0 RMSE
best lag <= 0.15 s
current-ZOH shared >= 2.0 * K0 shared
```

即 shared最低：

```text
combined >= 20
rigid >= 30
```

## 10. 分类

优先级严格按 U0 -> U1 -> U2：

1. `UAV_ORIGIN_VELOCITY_ERROR_DOMINANT`：U0 两场景通过。
2. `JOINT_RELATIVE_POSITION_UAV_ORIGIN_INFORMATION_SUPPORTED`：U0不通过，U1两场景通过。
3. `HIGH_BANDWIDTH_CA_PATH_SUPPORTED_WITH_CONSISTENT_UAV_ORIGIN`：U0/U1不通过，U2两场景通过。
4. `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT`：U2两场景均未通过。
5. `UAV_ORIGIN_INPUT_CONSISTENCY_MIXED`：场景归因不一致。
6. `UAV_ORIGIN_INPUT_CONSISTENCY_PROVENANCE_FAILURE`：任何 formal/cross-stage provenance gate失败。

不允许看到结果后改变 gate、补 candidate 或单独按 scenario挑选路径。

## 11. 安全边界

本诊断是 offline upper bound。即使 U0/U1/U2通过，也只授权后续独立设计，不授权：

- Ground Truth runtime input；
- production UAV state source switch；
- measurement R/Q 修改；
- Landing Window threshold修改；
- dynamic descent/contact；
- future horizontal twist production authority；
- `NAV_LAND` / automatic Disarm。

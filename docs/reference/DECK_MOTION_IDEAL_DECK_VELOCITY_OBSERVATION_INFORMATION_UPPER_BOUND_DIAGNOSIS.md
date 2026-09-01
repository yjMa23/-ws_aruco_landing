# DeckMotion Ideal Deck-Velocity Observation Information Upper-Bound Diagnosis

## 1. 问题定义

当前 DeckMotion translation state 为：

```text
x = [p_rel, v_deck, a_deck]
```

其中：

```text
p_rel = p_deck - p_uav
v_deck = deck velocity in local NED
a_deck = deck acceleration in local NED
```

production 只通过 relative-position measurement 直接观测 translation state。上一轮 ideal-position / ideal-UAV-origin upper bound 已证明：

- production-bandwidth position update可显著改善 current acceleration RMSE，但约 `0.30 s` lag仍存在；
- near-exact position trust可降低 lag，却把微小离散 position variation放大为 acceleration spike。

因此本阶段只研究一个信息架构变化：在保持 position update带宽不变的条件下，给 `v_deck` state增加同 sample time 的 direct horizontal velocity observation。

## 2. 坐标、时间、单位

坐标：local NED。

```text
v_N, v_E [m/s]
a_N, a_E [m/s²]
```

formal measurement time：

```text
INPUT.sample_time_s
```

Deck Ground Truth来自 `/simulation/deck/ground_truth`，其 velocity由 simulator直接给出；oracle按 message header time线性插值到 `INPUT.sample_time_s`。

禁止 receipt-time interpolation和 extrapolation。

## 3. 冻结 CA prediction / position update

candidate继续使用：

```text
p_dot = v_deck - v_uav
v_deck_dot = a_deck
a_deck_dot = w_j
```

以及 production：

- white-jerk process covariance；
- initial covariance；
- maximum sample dt substep；
- UAV-origin trapezoidal compensation；
- position measurement model / covariance；
- formal accepted/rejected/reinitialized sequence。

velocity observation不会改变 position measurement acceptance。

## 4. Horizontal deck-velocity observation model

令：

```text
z_v = [v_N^GT, v_E^GT]^T
```

从 9-state `[p_N,p_E,p_D,v_N,v_E,v_D,a_N,a_E,a_D]` 取 horizontal deck velocity：

```text
H_v = [[0,0,0,1,0,0,0,0,0],
       [0,0,0,0,1,0,0,0,0]]
```

measurement covariance：

```text
R_v = σ_v² I_2
```

innovation：

```text
y_v = z_v - H_v x
S_v = H_v P H_v^T + R_v
K_v = P H_v^T S_v^-1
```

state update：

```text
x^+ = x + K_v y_v
```

Joseph covariance update：

```text
P^+ = (I-K_v H_v) P (I-K_v H_v)^T + K_v R_v K_v^T
```

所有 matrix/value必须 finite。

## 5. 同 sample update 顺序

production accepted INPUT sample `t_k` 的 candidate顺序固定为：

```text
1. propagation to t_k + UAV-origin compensation
2. production-semantics position update
3. ideal deck horizontal velocity update at exactly t_k (dt=0)
4. expose candidate source for subsequent trajectory query
```

对于 `INITIALIZED / REINITIALIZED`：

```text
1. production-semantics initialize/reinitialize at t_k
2. immediately apply velocity observation at t_k
```

对于 production rejected INPUT：

```text
no candidate velocity observation
```

原因：本阶段只比较“在 production accepted observation clock 上增加 first-derivative channel”的信息价值，不引入额外 measurement timing/event count。

## 6. 三个固定 candidate

### V0

```text
recorded relative position
recorded UAV velocity/origin compensation
production position R
ideal deck velocity observation
σ_v = 0.10 m/s
```

### V1

```text
ideal relative position
ideal UAV horizontal velocity/origin compensation
production position R
ideal deck velocity observation
σ_v = 0.10 m/s
```

### V2

```text
V1 inputs
production position R
ideal deck velocity observation
σ_v = 1e-6 m/s
```

V2只把 velocity channel设为 near-exact；position channel绝不使用 near-exact R，避免重复上一阶段已经证明会产生 spike的 high-bandwidth position update。

## 7. 为什么固定 0.10 m/s 与 1e-6 m/s

`0.10 m/s` 是项目现有 deck GNSS velocity sensor配置的 nominal std 量级，因此可作为“现实噪声尺度的 measurement trust”上界比较。注意：measurement value仍是无噪声 GT，所以 V0/V1 PASS只证明信息架构在该 trust scale下有 headroom，不证明真实 GNSS源合格。

`1e-6 m/s` 只作为 near-exact velocity-observation upper bound，用于回答：如果 velocity state几乎直接可观测，position-bandwidth trade-off是否还能阻碍 acceleration lag/RMSE闭合。

不允许插入其它 std。

## 8. Formal scoring

同一 frozen full-future INNER cohort：

```text
combined = 127
rigid = 114
```

每 candidate输出：

- availability；
- future usage；
- current acceleration RMSE/P95/max；
- RMSE/K0；
- lag grid `0.00..0.30 s` step `0.05 s` best lag；
- current-ZOH shared-feasible count；
- velocity-update NIS（diagnostic only）。

## 9. Material gate

固定：

```text
availability >= 95%
future usage = 0
RMSE/K0 <= 0.60
best lag <= 0.15 s
shared >= 2.0 * K0 shared
```

即：

```text
combined >= 20
rigid >= 30
```

## 10. Cross-stage provenance

必须复现 U1/U2 frozen result：

```text
combined U1 = RMSE 0.216027550, lag 0.30, shared 30
rigid    U1 = RMSE 0.200338692, lag 0.30, shared 34
combined U2 = RMSE 1.129901255, lag 0.00, shared 58
rigid    U2 = RMSE 0.410982303, lag 0.05, shared 61
```

这里 U2是上一阶段 near-exact **position** result，仅作 scorer provenance，不属于本阶段 V2。

## 11. 预注册分类

按 V0 -> V1 -> V2 优先：

1. `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`
2. `JOINT_POSITION_ORIGIN_VELOCITY_OBSERVATION_SUPPORTED`
3. `HIGH_QUALITY_DECK_VELOCITY_OBSERVATION_REQUIRED`
4. `DECK_VELOCITY_OBSERVATION_INFORMATION_PATH_NOT_SUFFICIENT`
5. `DECK_VELOCITY_OBSERVATION_INFORMATION_MIXED`
6. `DECK_VELOCITY_OBSERVATION_INFORMATION_PROVENANCE_FAILURE`

## 12. 适用范围与安全边界

这是 offline information upper bound，不是 sensor-selection 结论。

任何 PASS都不能直接授权：

- GT runtime；
- GNSS进入最终精确下降；
- existing Fv/Kv runtime source switch；
- R/Q修改；
- Landing Window threshold修改；
- dynamic descent/contact；
- `NAV_LAND` / automatic Disarm。

若 V2也无法两场景同时通过，则应停止在 low-order `[p,v,a]` position/velocity observer上继续局部 rescue，转向直接 acceleration information / model-aware planning 或重新审视最终 readiness指标链路，而不是继续参数试验。

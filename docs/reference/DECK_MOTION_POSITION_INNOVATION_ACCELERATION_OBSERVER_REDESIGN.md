# DeckMotion Position-Innovation Acceleration Observer Redesign Theory

## 1. 问题定义

当前 DeckMotionEstimator 的 horizontal translation 使用 position-only 9-state CA-KF：

```text
x = [p_N, p_E, p_D, v_N, v_E, v_D, a_N, a_E, a_D]^T
```

已有冻结证据表明：

- production quadratic-fit acceleration F0 的 current horizontal RMSE 约 `0.97/1.01 m/s²`；
- underlying CA-KF acceleration K0 的 current RMSE 已降到 `0.397/0.372 m/s²`，但存在至少约 `0.30 s` 的 lag-dominant 成分；
- fitted velocity Fv 与 underlying velocity Kv 都不足以成为可靠的 acceleration measurement source。

因此下一步不再从已有 velocity source 间接估计 acceleration，而直接检查 position measurement residual 是否包含可用于降低 K0 lag 的因果信息。

## 2. 坐标系、时间与单位

所有 translation 量均在 local NED 轴表达：

```text
N/E/D position      : m
N/E/D velocity      : m/s
N/E/D acceleration  : m/s²
sample time         : s
```

DeckMotionEstimator 的 position state 是以 UAV 当前观测原点表达的 deck-relative position；velocity/acceleration state 表示 deck 自身的 NED 运动。由于观测原点随 UAV 移动，update 前的 position mean propagation 必须扣除 UAV displacement。

## 3. Production mean propagation

对相邻两个 accepted update `k-1 -> k`：

```text
dt = t_k - t_{k-1}
```

在 CA mean model 下，上一时刻 underlying state 为：

```text
p_{k-1}, v_{k-1}, a_{k-1}
```

忽略 process-noise mean 后，deck-relative pre-update position 为：

```text
p_k^- = p_{k-1}
        + v_{k-1} dt
        + 0.5 a_{k-1} dt²
        - Δp_uav
```

其中 production 使用梯形积分：

```text
Δp_uav = 0.5 (v_uav,k-1 + v_uav,k) dt
```

因此 accepted position measurement `z_k` 的 innovation 为：

```text
r_k = z_k - p_k^-
```

该式与 estimator 内部 position innovation 的物理语义一致；本阶段只在 replay 中重建，不改变 estimator 本体。

## 4. 为什么 position innovation 可能包含 acceleration-error 信息

若上一时刻 position/velocity error 足够小，而 acceleration estimate 存在误差 `δa`，则在一个短采样间隔内 position prediction error 的 acceleration contribution 近似为：

```text
r_k ≈ 0.5 δa dt² + lower-order state-error terms + measurement noise
```

于是可定义仅用于方向诊断的量：

```text
q_k = 2 r_k / dt²
```

`q_k` 的单位为 m/s²，但它并不是 acceleration estimate，因为其中仍混合 position/velocity state error 与 measurement noise。它只用来回答：当前 innovation 是否在统计上指向真实 K0 acceleration error。

## 5. Offline information upper bound

在 frozen scorer 中定义：

```text
e_a = a_GT - a_K0
```

并计算：

```text
dot(q, e_a) > 0
```

若成立，则沿 `q` 的正方向至少存在某个非负修正能够降低当前 acceleration vector error。

进一步定义每样本 projection oracle：

```text
g* = max(0, dot(e_a,q) / dot(q,q))
a_oracle = a_K0 + g* q
```

这相当于把 GT 误差正交投影到 `q` 的正半射线上，只用于计算“当前 innovation direction 最多能解释多少 K0 error”。`g*` 不可用于 production、参数拟合或后续 runtime gain。

## 6. 因果性

本阶段 source 必须满足：

```text
innovation sample_time <= control/query time
```

禁止使用：

- query 时刻之后的 measurement；
- future trajectory；
- Ground Truth 生成 source；
- 离线平滑后的未来信息。

Ground Truth 只在 causal source 完成以后用于 accuracy/oracle scoring。

## 7. 为什么先做 information gate 而不是直接写新 observer

现有失败路线已经证明，仅从 Fv/Kv 做 measurement source 替换不足以解决 acceleration lag。如果 position innovation 与真实 acceleration error 的方向关系本身也很弱，则继续设计 gain、window 或新滤波器只会在同一数据上增加自由度，容易产生过拟合。

因此先用无 runtime 参数的 direction/projection test 判断“信息是否存在”。只有 information gate 通过，后续 dedicated observer 才有结构性依据。

## 8. 适用范围与失效条件

该诊断仅适用于：

- 当前 Marine DeckMotionEstimator 的 causal replay event ordering；
- 已通过 formal provenance 的 accepted position measurements；
- 当前设计 Bag 中的 motion/noise/timing regime。

若出现大范围 measurement reject、reinitialize、时间倒退、UAV velocity invalid、创新源 availability 不足或 replay provenance 失败，本阶段不得给出 observer promotion 结论。

## 9. 安全边界

本理论不改变任何 production 状态估计或控制输出。即使 information gate PASS，也只说明值得进入下一阶段 dedicated observer design；dynamic descent/contact、future horizontal twist、Landing Window production promotion 与 automatic Disarm 均不因此解锁。

# DeckMotion Velocity Source Architecture Diagnosis Theory

## 1. 背景

DeckMotionEstimator 当前在 `translation_fit_valid=true` 时，用 quadratic position fit 的 velocity/acceleration 覆盖 underlying 9-state CA-KF 的 velocity/acceleration 输出。已有证据表明：

- fitted acceleration 明显劣于 underlying K0 acceleration；
- fitted velocity current RMSE 约 `0.24 m/s`，不足以作为 VA0 的高质量 direct measurement；
- fitted velocity covariance 明显 over-conservative。

因此需要先分离 velocity source，而不是继续调 observer。

## 2. 两个 velocity source

underlying CA-KF state：

```text
x = [p_N,p_E,p_D,v_N,v_E,v_D,a_N,a_E,a_D]^T
```

定义：

```text
Kv = x[3:6]
Fv = quadratic-fit coefficient row 1
```

两者都只使用当前及过去 position observations，均为 causal；本 diagnosis 只读取内部值，不改变 production source selection。

## 3. 时间对齐

在每个 production control query，选择已经 causal 可用的 estimator replay origin。对 source time `t`，fixed lag diagnosis 比较：

```text
v_source(t) vs v_GT(t-L)
L ∈ {0,0.05,...,0.30} s
```

best lag 只用于判断 source phase delay，不用于 runtime compensation。

## 4. Dominance gate

Kv 只有在两个 design episode 同时达到：

```text
RMSE(Kv) <= 0.75 RMSE(Fv)
RMSE(Kv) <= 0.15 m/s
best_lag(Kv) <= 0.15 s
```

才称为 architecture-level dominance。

`0.75×` 要求 material source improvement；`0.15 m/s` 与 Landing Window relative-speed threshold 同量级，但该 gate 只用于继续 research，并不授权 Kv 直接进入 safety decision。

## 5. Covariance

Kv covariance 直接读取 underlying translation covariance velocity diagonal。coverage/MSE ratio 只作为 secondary diagnostic；本阶段不会据此调 process noise 或 measurement noise。

## 6. 后续解释

若 Kv dominates Fv，下一阶段才允许研究 Kv history/innovation 是否能构造更低 lag 的 acceleration observer。由于 Kv acceleration K0 仍存在至少约 300 ms lag，Kv velocity dominance 本身不等于 acceleration problem 已解决。

若 Kv 也不能通过 source-quality gate，则说明现有 CA-KF/fitted 两条 velocity representation 都不足，后续必须从 accepted position innovation 或独立 observer architecture 入手，而不是继续 source switching。

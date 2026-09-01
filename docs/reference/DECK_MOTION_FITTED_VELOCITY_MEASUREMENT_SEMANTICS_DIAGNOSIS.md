# DeckMotion Fitted-Velocity Measurement Semantics Diagnosis Theory

## 1. 问题定义

VA0 使用 quadratic-fit velocity 作为直接 measurement：

```text
z_v = v_fit
R_v = diag(P_fit,vv)
```

但正式 design replay 中 `R_v` 的典型量级约为 `1 (m/s)^2`，而 innovation NIS 远低于 1，使 velocity update 对 acceleration state 的作用很弱。

必须区分两种完全不同的根因：

1. `v_fit` 本身有明显误差/相位滞后，此时继续依赖它做 acceleration observer measurement 没有意义；
2. `v_fit` 本身较准确且低延迟，但 `R_v` 对实际 error 明显过度保守，此时问题在 measurement-noise semantics，而不是 velocity source。

## 2. 坐标、时间和单位

所有量均为 local NED horizontal axes：

```text
v = [v_N, v_E]          m/s
R_v                      (m/s)^2
```

`KINEMATIC_SOURCE` 只在 production replay 的 `PREDICT` query 后读取当前 estimator 内部 fitted velocity/covariance。offline physical Ground Truth 只用于评分，不进入 replay 或 source construction。

对 lag `L>=0`，比较：

```text
v_fit(t)  vs  v_GT(t-L)
```

因此 `best lag > 0` 表示当前 fitted velocity 更像过去的真实 velocity。

## 3. Accuracy metrics

current vector error：

```text
e_v = ||v_fit(t) - v_GT(t)||_2
```

报告 RMSE/P95/max，并在固定 lag grid：

```text
L ∈ {0,0.05,0.10,0.15,0.20,0.25,0.30} s
```

选择最小 vector RMSE 的 diagnostic best lag。该 lag 只用于 diagnosis，不作为 runtime compensation。

source-quality gate 使用：

```text
current vector RMSE <= 0.10 m/s
best lag <= 0.15 s
```

`0.10 m/s` 明显低于 Landing Window `0.15 m/s` relative-speed threshold，用于判断 deck-velocity measurement 是否至少具备继续研究价值，而不是声明其可直接用于 safety gate。

## 4. Covariance calibration metrics

每轴 error：

```text
e_i = v_fit,i - v_GT,i
sigma_i = sqrt(R_ii)
NSE_i = e_i^2 / R_ii
```

经验覆盖率：

```text
coverage(kσ) = P(|e_i| <= k sigma_i)
```

同时计算：

```text
rho_i = mean(e_i^2) / mean(R_ii)
```

若 covariance 与 error 量级匹配，`rho` 不应远小于 1。预注册 over-conservative gate：

```text
2σ coverage >=99%
rho <=0.25
```

两者同时要求，避免仅凭单一 coverage 或均值比值下结论。

## 5. 解释边界

即使得到 `FITTED_VELOCITY_SOURCE_ACCURATE_COVARIANCE_OVERCONSERVATIVE`，也不能把 offline `rho` 直接写成 runtime R scale。Ground Truth-derived scale 会造成数据泄漏，也可能只对 design episode 成立。

该结论最多授权下一阶段研究 online-only measurement-noise semantics，例如基于 fit residual、sample geometry 或 estimator internal innovation 构造可因果的 R，而不是手工常数缩放。

## 6. 失效条件

以下任一情况都不能解释为 covariance 问题：

- fitted velocity current RMSE 本身超过 gate；
- best lag 仍明显大于 0.15 s；
- 两个场景 source-quality 结论不一致；
- replay/causal pairing 不成立。

此时应关闭 fitted-velocity-assisted observer 路线。

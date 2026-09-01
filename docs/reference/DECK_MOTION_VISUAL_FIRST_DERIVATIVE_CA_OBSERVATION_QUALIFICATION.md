# DeckMotion Visual First-Derivative CA Observation Qualification Theory

## 1. 问题定义

DeckMotion horizontal translation 使用 9-state constant-acceleration model：

```text
x = [p_N,p_E,p_D,v_N,v_E,v_D,a_N,a_E,a_D]^T
```

formal visual INPUT 的 position measurement 语义为：

```text
r_xy(t) = p_deck,xy(t) - p_uav,xy(t)
```

目标是在不增加新传感器、不过度调参的前提下，从 causal visual position history 构造 current deck horizontal velocity observation。

## 2. 固定视觉一阶导数

本阶段严格复用历史 direct-visual candidate 的 trailing quadratic形式，不重新选 window。

对当前 sample time `t_k`，取窗口：

```text
t_i in [t_k - 0.20 s, t_k]
```

至少 6 个真实 visual INPUT，且：

```text
t_last - t_first >= 0.15 s
```

令：

```text
tau_i = t_i - t_k
r_i   = [r_N(t_i), r_E(t_i)]^T
```

拟合：

```text
r_i ~= c0 + c1*tau_i + 0.5*c2*tau_i^2
```

则当前 visual relative velocity：

```text
v_rel,visual(t_k) = c1
```

整个拟合只使用 `t_i <= t_k` 的当前及历史样本，因此不使用 future visual sample。

## 3. 转换为 deck velocity

由于：

```text
r = p_deck - p_uav
```

所以：

```text
dot(r) = v_deck - v_uav
```

使用 formal INPUT 已记录、runtime 可获得的 UAV NED velocity：

```text
v_deck,visual(t_k)
= v_rel,visual(t_k) + v_uav,recorded(t_k)
```

只构造 N/E 两轴；vertical state 不由本 candidate 更新。

## 4. CA velocity observation

在 production position update 完成后，若该 INPUT 的 frozen production status 为：

```text
INITIALIZED / UPDATED / REINITIALIZED
```

且 visual first derivative 有效，则在同一 sample time追加：

```text
z_v = [v_deck,N,visual, v_deck,E,visual]^T

H_v = [[0,0,0,1,0,0,0,0,0],
       [0,0,0,0,1,0,0,0,0]]

R_v = 0.10^2 I_2
```

posterior 使用 Joseph covariance update：

```text
K = P H_v^T (H_v P H_v^T + R_v)^-1
x+ = x + K(z_v - H_v x)
P+ = (I-KH_v)P(I-KH_v)^T + K R_v K^T
```

velocity update不推进时间，也不改变 UAV-origin compensation。rejected position INPUT不新增 velocity observation。

## 5. 时间与因果边界

- candidate只使用当前及历史 formal visual INPUT；
- current UAV velocity直接读取当前 formal INPUT；
- 不允许 future INPUT、future deck trajectory、future horizontal twist；
- Ground Truth只在 candidate source生成后用于 offline source accuracy、lag与acceleration/readiness scoring；
- production status sequence、position covariance、CA F/Q、initial covariance与UAV-origin compensation全部保持冻结语义。

## 6. Source-quality 评价

physical deck velocity仅作 offline truth。报告 visual deck-velocity：

```text
availability
current vector RMSE / P95
fixed lag-grid best lag
future sample usage
```

冻结 gate：

```text
availability >= 95%
RMSE <= 0.15 m/s
P95  <= 0.25 m/s
best lag <= 0.15 s
future usage = 0
```

## 7. Acceleration/readiness 评价

candidate CA acceleration source继续使用现有 frozen scoring：

```text
current horizontal acceleration vector RMSE
fixed lag-grid best lag
full-future INNER cohort source availability
current-ZOH shared feasible count
```

冻结 material-recovery gate：

```text
availability >= 95%
RMSE(candidate) <= 0.60 * RMSE(K0)
best lag <= 0.15 s
shared(candidate) >= 2 * shared(K0)
future source usage = 0
```

## 8. 为什么这不是重新调视觉滤波器

历史 direct visual stage已扫描 0.15–0.60 s window并给出 relative-velocity负结果。本阶段不重新做 window selection，只固定其中已有、最有代表性的 `0.20 s` formula，唯一新增问题是 measurement architecture：

```text
relative-position derivative
-> deck velocity
-> original 9-state CA H_v update
```

因此若失败，不能继续在同一 design Bag 搜索 window、gain、smoothing、R/Q；应关闭 simple polynomial visual first-derivative route。

## 9. 安全边界

本阶段只产生 offline evidence，不修改 production estimator/controller。即使 PASS，也只允许后续独立文档化的 default-off shadow；Landing Window hard source、dynamic descent、contact、NAV_LAND、automatic Disarm继续禁止。

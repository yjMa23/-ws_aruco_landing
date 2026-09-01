# DeckMotion Raw GNSS Velocity Source Qualification Theory

## 1. 问题定义

DeckMotionEstimator 的 horizontal translation state 为：

```text
x = [p_N, p_E, p_D, v_N, v_E, v_D, a_N, a_E, a_D]^T
```

其中 `p` 是 deck-uav relative position，`v/a` 是 deck motion in local NED。position observation来自 ArUco relative position；UAV velocity只用于 relative-origin displacement compensation。

上一阶段证明：若在每个 accepted visual sample后增加准确的 deck horizontal velocity observation，则现有 CA observer可以显著降低 acceleration lag。因此本阶段不再验证“velocity observation是否有用”，而是验证 frozen Bag 中 raw deck GNSS velocity在其真实 sampling/release semantics下能否提供同类信息。

## 2. 坐标系与单位

Raw topic `/deck/gps/velocity` 使用 world ENU：

```text
[x, y, z] = [East, North, Up] m/s
```

DeckMotion state使用 local NED：

```text
[N, E] = [ENU.y, ENU.x]
```

只研究 horizontal N/E，不修改 vertical state。

## 3. 时间语义

每个 GNSS record包含：

```text
t_s = header sample time, ROS/sim time
t_b = rosbag bag time, wall/system epoch
```

formal estimator input provenance同时包含：

```text
t_b,input = estimator-input bag time
t_r,input = callback receipt time, ROS/sim time
```

因此先冻结同 Bag wall→ROS offset：

```text
o_i = t_b,input - t_r,input
o = median(o_i)
```

并要求：

```text
max(o_i) - min(o_i) <= 0.01 s
```

当前两 Bag审计 span约 `3.72/3.99 ms`，满足该门。GNSS release ROS time定义为：

```text
t_r,gnss = t_b,gnss - o
```

Simulator通过 sensor model生成 measurement并在 release时发布；header保留原 sample timestamp。因此 causal ordering直接在共同的 bag-time轴上判断，release latency则在映射后的 ROS-time域计算。

对 visual INPUT k：

```text
t_k^s = visual sample time
t_k^b = visual input bag time
t_k^r = visual callback receipt time
```

causal source selector：

```text
j(k) = max { j | t_j^b <= t_k^b }
```

若集合为空，则当前 INPUT 不执行 velocity update。

定义：

```text
sample_age_k = t_k^s - t_j^s
release_age_k = t_k^r - t_j^r
```

只要 `t_j^b > t_k^b`，就是 future receipt usage，必须拒绝。

## 4. Raw source accuracy

GNSS value在其自身 sample time评分：

```text
e_v,j = v_gnss,j - v_deck_GT(t_j^s)
```

报告 vector norm RMSE/P95/max 与 N/E signed bias。

Ground Truth只用于 offline scoring，不参与 selector和 runtime candidate输入。

## 5. Velocity observation update

主候选固定 measurement：

```text
z_v = [v_N^gnss, v_E^gnss]^T
```

observation matrix：

```text
H_v = [
  0 0 0 1 0 0 0 0 0
  0 0 0 0 1 0 0 0 0
]
```

fixed covariance：

```text
R_v = diag(0.10^2, 0.10^2) (m/s)^2
```

innovation：

```text
y = z_v - H_v x
S = H_v P H_v^T + R_v
K = P H_v^T S^-1
x+ = x + K y
```

Joseph covariance：

```text
P+ = (I-KH_v) P (I-KH_v)^T + K R_v K^T
```

update本身发生在 accepted visual INPUT处理完成后，不额外传播时间。

## 6. 为什么同一 GNSS record只能 update一次

GNSS nominal rate约 5 Hz，而 visual accepted INPUT频率更高。若每个 visual INPUT都重复使用同一 5 Hz GNSS record做独立 Kalman measurement，等价于人为把一条 measurement复制多次，会虚假缩小 posterior covariance并放大其信息权重。

因此定义 `last_used_gnss_identity`。只有当 causal selector选择的新 record identity不同于上一已使用 GNSS record时，才执行 Joseph update。重复 availability仍记录，但不重复测量更新。

## 7. 与 ideal V0 的区别

Ideal V0：

```text
每个 accepted visual INPUT
+ same-sample exact deck velocity value
+ sigma_v=0.10 m/s
```

Raw G0：

```text
每个 accepted visual INPUT
+ latest already-released raw GNSS velocity
+ each GNSS record update at most once
+ sigma_v=0.10 m/s
```

因此 G0同时暴露 value noise、5 Hz rate、release latency和staleness，不对任何一项做补偿。

## 8. Acceleration-level评价

保持上一阶段完全相同的 formal full-future INNER cohort、K0 baseline、GT acceleration scoring与 current-ZOH shared-feasibility。

候选 current horizontal acceleration：

```text
a_G0(t)
```

指标：

- current vector acceleration RMSE；
- fixed lag grid `[0,0.05,...,0.30] s` 的 best lag；
- candidate/K0 RMSE ratio；
- current-ZOH shared feasible count；
- availability/future usage。

## 9. 支持判据

两个 design episode同时满足：

```text
availability >= 0.95
future usage = 0
RMSE(G0) <= 0.60 * RMSE(K0)
best lag <= 0.15 s
shared(G0) >= 2 * shared(K0)
```

才允许进入 runtime shadow design。

Source-quality context gate：

```text
raw GNSS velocity RMSE <= 0.15 m/s
raw GNSS P95 <= 0.25 m/s
```

它只用于区分 value-quality 与 timing/rate failure，不可替代 acceleration-level gate。

## 10. 失效模式与安全边界

可能失败模式：

- raw GNSS noise使 value error过大；
- 100 ms级 release latency使 best lag仍偏大；
- 5 Hz update不足以支撑 acceleration state；
- stale value在 reversal附近造成错误 acceleration correction；
- visual/GNSS clocks或receipt pairing异常。

无论结果如何，本阶段都不授权：

- GNSS进入 final precision landing safety threshold；
- production source switch；
- dynamic descent/contact；
- `NAV_LAND` / automatic Disarm；
- fusion weight、delay compensation、smoothing或extrapolation tuning。

# Dynamic Readiness Causal Acceleration-Evolution Diagnosis Theory

## 1. 目的

当前 production trajectory 的 horizontal acceleration 在单条 trajectory 内为常值，无法表达已由 offline oracle 证明关键的约 `0.20 s` disturbance evolution。本诊断只定义一个最小 causal extension：用 production acceleration 历史的固定 0.20 s backward difference 构造 jerk，并线性外推前 0.20 s acceleration。

本模型仅用于 frozen-Bag offline diagnosis，不具 runtime authority。

## 2. 信号与时间域

所有 candidate 输入必须来自 control query 时刻已发布的：

```text
/landing/deck_motion_shadow/trajectory
```

当前时刻 acceleration：

```text
a0 = a_prod(t)
```

历史 acceleration：

```text
a_prev = a_prod(t-Δt)
0.17 <= Δt <= 0.23 s
```

`a_prev` 必须来自当时已经发布且 origin 不晚于目标历史时刻的 production trajectory，不能向未来找最近样本。

## 3. 冻结模型

```text
j_hat = (a0 - a_prev) / Δt
```

对预注册 preview points：

```text
τ = 0, 0.05, 0.10, 0.15 s
a_hat(τ) = a0 + j_hat τ
```

之后：

```text
τ >= 0.20 s: a_hat = a_hat(0.15 s)
```

不使用：

- gain；
- clipping；
- jerk limit；
- smoothing/filter；
- GT bias；
- adaptive window。

## 4. shared-control-set 语义

复用已验证 LP。对同一 offline GT initial relative state 与上一周期真实 acceleration，要求一条共同 `u[0..19]` 同时满足：

1. actual future GT disturbance；
2. E1 causal jerk forecast disturbance。

约束保持：

```text
|u_axis| <= 1.5 m/s²
|Δu_axis| <= 0.25 m/s²/cycle
INNER position/velocity component bound = 0.15/sqrt(2)
```

## 5. 因果与安全边界

Ground Truth 只用于 offline scoring 与 actual-future LP branch。任何 forecast 输入、history selection、jerk calculation 均不得使用 GT。

E1 PASS 也不授权 production future acceleration；只允许后续 default-off safe-altitude shadow controller design。

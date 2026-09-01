# DeckMotion Fixed-Lag/OOS GNSS Velocity CA Qualification Plan

## 1. 目的

上一阶段冻结：

```text
RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT
```

两份 design Bag 均使用 `gnss_profile=ideal`，raw velocity value对GT误差为0；latest-arrival G0 已显著降低 acceleration RMSE/shared，但 best lag 仍为 `0.25/0.30 s`。因此本阶段只检验：在不提前使用 measurement 的前提下，measurement release后按其 header sample time做 fixed-lag out-of-sequence update并重放 CA event history，能否恢复 ideal same-sample V0的 phase/headroom。

## 2. 数据边界

只读：

```text
combined_s1_control
rigid_body_motion_s1_control
```

禁止新 SITL、seed2/3、production修改、alpha/noise/delay grid、extrapolation/smoothing、future GNSS使用。

## 3. Provenance

必须精确复现：

```text
K0 RMSE/shared = 0.3971665641/10, 0.3723672141/15
ideal V0       = 0.082527282/0.15/63, 0.085869357/0.15/54
latest G0      = 0.1573692953/0.25/51, 0.1674547979/0.30/46
raw GNSS value error = 0
```

## 4. Fixed candidate OOS0

固定：

```text
sigma_v = 0.10 m/s
```

对每个当前 accepted visual INPUT k：

1. 只允许 `gnss.bag_time <= current_visual.bag_time` 的 GNSS measurement；
2. 收集截至当前已因果 release的所有 GNSS measurement；
3. 按 sample/header time把 position INPUT event与GNSS velocity event排序；同 sample time position先、velocity后；
4. 从 episode 起点重放到当前 visual sample time；
5. 每个 GNSS measurement在单次重放中仅使用一次；
6. 输出当前 `[p,v,a]` source；
7. 不保留 future-released measurement。

这是离线 fixed-lag/OOS upper-bound implementation，runtime实现成本不在本阶段讨论。

## 5. 固定 gate

与 ideal V0/raw G0一致：

```text
availability >= 95%
future usage = 0
acceleration RMSE <= 0.60 * K0
best lag <= 0.15 s
shared >= 2 * K0 shared
```

两个episode同时通过才支持。

另报告：

- 每次current replay中velocity updates used数量；
- max replay history span；
- GNSS sample age；
- nonfinite/replay failure；
- computational cost offline，仅作架构成本背景，不作promotion gate。

## 6. 分类

- `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_SUPPORTED_FOR_RUNTIME_SHADOW_DESIGN`
- `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED`
- `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_MIXED`
- `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_PROVENANCE_FAILURE`

## 7. 退出

PASS只允许下一阶段设计 default-off runtime shadow/OOS buffer；FAIL则停止当前5 Hz GNSS velocity route。无论结果均不授权下降、接触、NAV_LAND、automatic Disarm。完成后同步全套文档并提交 clean checkpoint。

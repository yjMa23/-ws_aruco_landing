# Dynamic Readiness Online Predictor 0.20 s Acceleration Qualification Plan

## 1. 目的

shared-sequence preview robustness 已把 disturbance anticipation 的关键时尺度冻结到 `0.20 s`：perfect GT prefix 在 combined/rigid full-future INNER cohort 上分别恢复 `126/127=99.21%` 与 `114/114=100%` 的 actual-vs-forecast shared feasible-control overlap，`SH80=SH90=0.20 s`。

下一问题不是继续增加 preview horizon，而是验证**当前已经在线运行并记录到 Bag 的 DeckMotionEstimator / trajectory predictor**，在 causal `0.20 s` 范围内是否能提供足够的 horizontal deck-acceleration forecast，使 forecast 与真实 future disturbance 的 shared feasible-control set 仍保持可用。

本阶段只做 frozen-Bag 离线 qualification，不修改 production controller，不运行新 SITL。

## 2. 唯一数据输入

只读取：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

主 cohort 必须精确复现上一阶段 full-future INNER feasible starts：

```text
combined = 127
rigid    = 114
```

禁止读取 seed2/3、static、rollpitch 或其他 Bag 来调 gate。

## 3. runtime predictor provenance

forecast 只能来自 Bag 中 production runtime 已发布的：

```text
/landing/deck_motion_shadow/trajectory
```

对每个 control start：

1. 选择在该 control start **已经可用**的最新 trajectory message；
2. trajectory publish/bag receipt time 必须 `<= control bag time + 1 ms`；
3. prediction origin/query time 不得晚于 control query time；
4. 禁止使用 start 之后才发布的 trajectory；
5. 禁止使用 Ground Truth 构造、修正、选择或重排序 online forecast。

Ground Truth 只用于 offline truth comparison 与 actual-future shared-sequence scoring。

## 4. 0.20 s forecast 定义

冻结 control interval：

```text
dt = 0.05 s
```

对未来 1.00 s LP disturbance：

- `tau = 0.00, 0.05, 0.10, 0.15 s`：使用 causal runtime trajectory 对应 point 的 horizontal `acceleration_ned_mps2`；
- `tau >= 0.20 s`：ZOH 最后一个 causal preview acceleration；
- 不插入额外 horizon；
- 不重拟合 acceleration；
- 不对 runtime trajectory 做 GT-based bias correction。

若 trajectory 的 production semantics 本身在 0.20 s 内保持 constant acceleration，必须按原值使用，并如实报告，不得人为构造变化率。

## 5. 必报 forecast quality

分别对 combined/rigid 报告：

```text
causal forecast availability
trajectory age / origin age
0.00 / 0.05 / 0.10 / 0.15 s horizontal acceleration vector error
pooled acceleration-error RMSE / P95 / max
```

同时报告 runtime forecast 与 start-time runtime acceleration ZOH 是否数值等价，以及非等价样本比例。

这些误差指标仅作解释；最终 promotion gate 以 shared-control-set overlap 为主。

## 6. shared-sequence qualification

复用已经通过 correctness gate 的 INNER shared-sequence LP：

- trajectory A：actual future GT deck acceleration；
- trajectory B：causal online `0.20 s` acceleration forecast + 后段 ZOH；
- 两套 trajectory 必须共享同一 `u[0..19]`；
- 初始 relative state 使用 offline GT，仅用于可达性诊断；
- previous control 使用 Bag 中真实上一周期 acceleration；
- control limits 继续冻结：

```text
|u_axis| <= 1.5 m/s^2
|u[k]-u[k-1]| <= 0.25 m/s^2/cycle
```

## 7. 预注册 promotion gate

必须同时满足：

```text
full-future cohort provenance = exact 127 / 114
causal online-forecast availability >= 95% in each episode
future-published trajectory usage = 0
nonfinite forecast count = 0
shared/full-future feasible fraction >= 80% in combined
shared/full-future feasible fraction >= 80% in rigid
```

### PASS

```text
ONLINE_0P20S_ACCELERATION_FORECAST_SUPPORTED_FOR_SHADOW_SEQUENCE_DESIGN
```

只有 PASS 才允许下一阶段编写 readiness-constrained sequence shadow controller 的理论/构建文档。

### FAIL：coverage / causality

```text
ONLINE_0P20S_ACCELERATION_FORECAST_PROVENANCE_NOT_SUPPORTED
```

若 coverage、causality、nonfinite 任一失败，停止 runtime candidate。

### FAIL：control-set overlap

```text
ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED
```

若 provenance PASS 但任一场景 shared overlap `<80%`，停止直接使用当前 predictor acceleration 的路线；不得通过扩大 horizon、调 MPC weight 或放宽 control/readiness limits救结果。

## 8. correctness tests

实现 evaluator 前/同时必须覆盖：

1. latest causal trajectory selection 不得选择 future-published message；
2. exact-origin trajectory 可正确提取 0/0.05/0.10/0.15 s acceleration；
3. 0.20 s 后严格 ZOH 最后 preview acceleration；
4. nonfinite / incomplete trajectory 必须判 unavailable；
5. full-future cohort 必须精确复现 `127/114`；
6. shared-sequence solver 继续保持已有 acceleration/slew contract。

## 9. 禁止事项

- 不运行新 SITL；
- 不读取 seed2/3；
- 不修改 DeckMotionEstimator；
- 不重拟合 predictor；
- 不使用 Ground Truth 修正 runtime forecast；
- 不启用 future horizontal twist production authority；
- 不修改 `0.15 m / 0.15 m/s / 1.00 s`；
- 不修改 `1.5 / 0.25` acceleration/slew limits；
- 不启用 relative/final descent、touchdown/contact、`NAV_LAND` 或 automatic Disarm。

## 10. 后续授权边界

本阶段即使 PASS，也只允许进入**default-off safe-altitude shadow sequence design**。必须先冻结理论、接口、fallback、solver contract 与同输入隔离，再允许任何 closed-loop candidate；dynamic descent 仍需独立 safety qualification。

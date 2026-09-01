# Dynamic Readiness Shared-Sequence Preview Robustness Diagnosis Plan

## 1. 目的

causal-ZOH shared-sequence feasibility 已冻结 `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`：在 full-future INNER cohort 上，H=0 current-acceleration ZOH 与 actual future disturbance 的共享可行控制序列只覆盖 combined `65.35%`、rigid `65.79%`。

下一阶段只回答：

```text
增加多少 offline GT disturbance preview，
才能让“forecast trajectory 与 actual future trajectory 共享同一 legal control sequence”的覆盖率达到 80%？
```

这是 forecast mismatch / robustness timescale diagnosis，不是 runtime predictor qualification。

## 2. 数据与 cohort

仍只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

主 cohort 固定为 full-future INNER feasible starts：

```text
combined = 127
rigid    = 114
```

不运行新 SITL，不读取 seed2/3。

## 3. 预注册 horizons

严格复用 minimum-preview 阶段的集合：

```text
H = {0.00, 0.10, 0.20, 0.30, 0.40, 0.55, 0.70, 1.00} s
```

禁止看到结果后新增中间值。

## 4. forecast 语义

对每个 H：

```text
0 <= tau < H : GT deck acceleration
 tau >= H     : ZOH 最后一个 preview acceleration
H = 0         : start-time current GT acceleration 全 1 s ZOH
H = 1.00      : 与 actual future 完全相同
```

## 5. shared-sequence LP

每个 start、每个 H 建立两套 trajectory：

```text
ACTUAL_FUTURE
FORECAST_H
```

共享一套 `u[0..19]`，并同时满足冻结 INNER state box、`1.5 m/s^2` acceleration 与 `0.25 m/s^2/cycle` slew。

报：

```text
shared feasible count
shared/full-future recovery fraction
```

## 6. provenance / correctness gates

必须满足：

1. H=0 精确复现上一阶段 shared count `83/75`；
2. H=1.00 shared count 必须等于 full-future cohort `127/114`；
3. forecast prefix semantics 与 minimum-preview stage 完全相同；
4. shared feasible => ACTUAL-only 与 FORECAST-only 均 feasible；
5. 分类阈值固定，不对实际曲线做人工单调化。

## 7. 固定统计量

定义：

```text
SH50 = 最小 H，使 combined/rigid shared/full-future 均 >= 50%
SH80 = 最小 H，使 combined/rigid shared/full-future 均 >= 80%
SH90 = 最小 H，使 combined/rigid shared/full-future 均 >= 90%
```

若不存在则为 null。

## 8. 冻结分类

### `SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT`

```text
SH80 <= 0.20 s
```

说明非常短的 disturbance preview 即可使 actual/forecast feasible-control sets 大范围重叠。

### `SHARED_SEQUENCE_ROBUSTNESS_WITHIN_0P55S_SUFFICIENT`

```text
0.20 < SH80 <= 0.55 s
```

说明所需 preview timescale 落在当前 horizontal-position trusted horizon `0.55 s` 内，但 future acceleration 仍未授权。

### `SHARED_SEQUENCE_ROBUSTNESS_GT_0P55S_REQUIRED`

```text
SH80 > 0.55 s
```

说明要获得足够 robust shared set 需要超过当前已验证 horizontal-position horizon 的 disturbance preview；不能直接接现有 predictor。

### `SHARED_SEQUENCE_ROBUSTNESS_PROVENANCE_FAILURE`

若 H=0 或 H=1.00 不能精确复现冻结 counts，停止并修 evaluator。

## 9. 禁止事项

- 不运行新 SITL；
- 不读取 seed2/3；
- 不增加 horizon 候选；
- 不放宽 control limits；
- 不修改 Landing Window；
- 不调 MPC weights；
- 不把 GT future acceleration 接 runtime；
- 不实现 controller；
- 不启用下降/contact。

## 10. 后续边界

若 SH80 `<=0.55 s`，下一阶段才允许检查**现有在线 DeckMotionEstimator / motion predictor 的 causal forecast**在相同 horizon 下，是否能提供足够的 disturbance trajectory approximation 与 shared-control-set overlap；仍先做 offline replay，不直接 runtime integration。

若 SH80 `>0.55 s`，则当前 predictor 已验证 horizon 与 robustness 需求不匹配，应先解决 prediction model/confidence，而不是实现新的 readiness MPC。

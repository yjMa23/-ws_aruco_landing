# Dynamic Readiness Causal-ZOH Shared-Sequence Feasibility Plan

## 1. 目的

minimum-preview diagnosis 已冻结 `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`：在 full-future INNER-feasible cohort 上，仅用 start-time current GT deck acceleration 的 1 s ZOH forecast 即可恢复 combined `99.21%`、rigid `100%` 的模型可行性，`H80=0`。

但“ZOH 模型可行”不代表该模型中的某个 control sequence 在真实 future deck acceleration 下仍可行。下一阶段只回答：

```text
在同一个真实初始状态与同一个上一周期真实 acceleration 下，
是否存在一条共享 control sequence，
既满足 current-acceleration ZOH disturbance 模型的 INNER readiness，
又满足 actual future disturbance 下的 INNER readiness？
```

若共享集合很大，说明长 future preview 不是结构前置条件；后续才值得研究如何用 causal online state/disturbance 选择该 sequence。若共享集合很小，则 H=0 的模型可行性只是 forecast-model optimism，不能据此设计 runtime controller。

## 2. 数据边界

只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

主 cohort 继续固定为上一阶段 full-future INNER-feasible starts：

```text
combined = 127
rigid    = 114
```

不运行新 SITL，不读取 seed2/3。

## 3. 冻结 dynamics / constraints

完全继承 constrained-oracle LP：

```text
dt = 0.05 s
horizon = 1.00 s
|u_axis| <= 1.5 m/s^2
|u_axis[k]-u_axis[k-1]| <= 0.25 m/s^2/cycle
INNER position component limit = 0.15/sqrt(2) m
INNER velocity component limit = 0.15/sqrt(2) m/s
```

初始 relative position/velocity 与 previous actual acceleration 使用同一个 frozen start 的离线 GT / runtime provenance，与上一阶段保持完全一致。

## 4. 两条 disturbance trajectory

对每个 start：

### A. `ACTUAL_FUTURE`

未来 1 s GT deck acceleration sequence，与 constrained-oracle full-future stage 相同。

### B. `CURRENT_ZOH`

```text
a_deck[k] = a_deck_GT(start), k=0..19
```

即 H=0 minimum-preview 语义。

GT 仍只作为 offline oracle/provenance，禁止 runtime 使用。

## 5. Shared-sequence LP

每轴只有一组共同 control variables：

```text
u[0..19]
```

但建立两套 state trajectory：

```text
p_actual[k], v_actual[k]
p_zoh[k],    v_zoh[k]
```

两套 dynamics 使用各自 disturbance，却共享同一 `u[k]`。两套 trajectory 全部同时满足 INNER state box；control acceleration/slew constraint 只施加一次。

因此：

```text
shared feasible => 存在同一 acceleration sequence 同时兼容 ZOH forecast 与真实 future disturbance
```

这是结构存在性上界，不代表 online controller 已知道如何找到该 sequence。

## 6. Correctness gates

单测必须覆盖：

1. 两条 disturbance 完全相同时，shared feasibility 等价 single-trajectory feasibility；
2. zero state/zero disturbance 可行；
3. 构造两条相反且超出控制余量的 disturbance 时 shared infeasible；
4. first-cycle slew 约束仍相对同一 previous actual control；
5. shared feasible 必须蕴含 ACTUAL-only 与 ZOH-only 均 feasible；
6. full-future cohort count 精确复现 `127/114`。

## 7. 固定评分

每个 episode 报告：

```text
full_future_inner_count
zoh_only_feasible_count
shared_feasible_count
shared_fraction_of_full_future
shared_fraction_of_zoh_feasible
```

以及两场景 aggregate。

## 8. 预注册分类

### `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_SUPPORTED`

要求：

```text
combined shared/full_future >= 80%
rigid    shared/full_future >= 80%
```

说明 current-acceleration ZOH 与 actual future 的 feasible-control sets 大范围相交；下一阶段允许研究 causal online state/disturbance 下的 readiness-constrained sequence selection，但仍不允许 runtime integration。

### `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`

两个 episode 都 `>=50%`，但至少一个 `<80%`。

说明存在部分鲁棒共享 headroom，需要先做 forecast-error/robustness diagnosis，不直接实现 controller。

### `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_NOT_SUPPORTED`

任一 episode `<50%`。

说明 H=0 的高模型-feasibility 不能转化为足够的 disturbance-robust shared sequence；后续必须回到 disturbance prediction/robust modeling，而不是把 current acceleration ZOH 直接用于新 controller。

### `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PROVENANCE_FAILURE`

若 full-future cohort 不能精确复现 `127/114`，停止并修 evaluator，不输出研究结论。

## 9. 禁止事项

- 不运行新 SITL；
- 不读取 held-out seed2/3；
- 不增加/放宽 control limits；
- 不修改 Landing Window；
- 不改 estimator/fixed-lag coefficients；
- 不重新调 MPC cost；
- 不把 GT acceleration 接 runtime；
- 不实现 production controller；
- 不启用下降/contact。

## 10. 后续边界

只有 `SUPPORTED` 才允许下一阶段建立“production/fixed-lag online state + estimated current acceleration ZOH”的 shared-feasibility / sequence-selection diagnosis。任何 runtime controller 仍需单独理论文档、构建说明、default-off shadow、clean-commit safe-altitude validation 与独立 safety gate。

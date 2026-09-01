# Dynamic Readiness Causal-ZOH Shared-Sequence Feasibility

## 1. 冻结结论

本阶段严格只读取两个既有 active-control seed1 design Bag，不运行新 SITL、不读取 seed2/3、不修改 Landing Window、MPC 参数、estimator 或 control limits。

冻结结论：

```text
CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL
```

上一阶段 `H=0` current-GT-acceleration ZOH 在“单独 forecast model feasibility”上恢复了 combined `99.21%`、rigid `100%` 的 full-future INNER cohort。但本阶段要求更强：**同一 `u[0..19]` 必须同时使 actual-future disturbance trajectory 与 current-ZOH disturbance trajectory 满足 INNER readiness**。

结果：

```text
combined shared/full-future = 83/127 = 65.35%
rigid    shared/full-future = 75/114 = 65.79%
```

两场景都 `>=50%` 但 `<80%`，因此按预注册规则冻结 `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`。

这说明 current-acceleration ZOH 与真实 future disturbance 的可行控制集合存在稳定而非偶然的交集，但交集不足以直接支持 runtime controller 设计。约三分之一 full-future INNER headroom 对 disturbance forecast mismatch 敏感，需要继续做 preview/robustness diagnosis。

## 2. 数据边界

唯一输入：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

Ground Truth 仅用于 offline：

- full-future INNER cohort；
- actual future deck acceleration；
- start-time current deck acceleration ZOH disturbance。

没有 GT 进入 runtime，没有生成新 Bag。

## 3. Provenance

full-future INNER cohort 精确复现：

```text
combined = 127 / expected 127
rigid    = 114 / expected 114
```

PASS。

同时复现 H=0 ZOH-only feasibility：

```text
combined = 126
rigid    = 114
```

与 minimum-preview stage 一致。

## 4. Shared-sequence LP

每轴建立：

```text
p_actual[k], v_actual[k]
p_zoh[k],    v_zoh[k]
u[k]
```

两套 dynamics 使用不同 disturbance，但共享同一 `u[k]`。

冻结：

```text
dt = 0.05 s
steps = 20
|u_axis| <= 1.5 m/s^2
|u_axis[k]-u_axis[k-1]| <= 0.25 m/s^2/cycle
INNER position component <= 0.15/sqrt(2) m
INNER velocity component <= 0.15/sqrt(2) m/s
```

若 shared feasible，表示存在同一 legal acceleration sequence 可以同时兼容 current-ZOH forecast 与真实 future disturbance。该结果仍只是 offline existence upper bound，不说明 online controller 已知道如何选择该 sequence。

## 5. Correctness

新增合成测试覆盖：

1. 两条 disturbance 相同 => shared feasibility 与 single feasibility 一致；
2. zero state/zero disturbance => shared feasible；
3. 大幅相反 disturbance => shared infeasible；
4. first-cycle slew 仍相对 recorded previous control；
5. shared feasible => 两个 single problem 均 feasible；
6. `80%/50%` 分类边界与 provenance failure 固定。

结果：

```text
6/6 PASS
```

## 6. combined_s1_control

```text
samples                        = 598
record-pair failures           = 0
future coverage failures       = 17
full-future INNER              = 127
current-ZOH only feasible      = 126
shared feasible                = 83
shared / full-future           = 65.35%
shared / ZOH-feasible          = 65.87%
```

## 7. rigid_body_motion_s1_control

```text
samples                        = 598
record-pair failures           = 0
future coverage failures       = 17
full-future INNER              = 114
current-ZOH only feasible      = 114
shared feasible                = 75
shared / full-future           = 65.79%
shared / ZOH-feasible          = 65.79%
```

## 8. 解释

当前证据链已经形成三个清晰层次：

1. full-future oracle：结构性 1 s readiness headroom 存在；
2. H=0 ZOH forecast model：几乎全部 full-future starts 仍“模型可行”；
3. actual-future 与 H=0 ZOH **共享** sequence：只有约 65.5%。

因此 `H=0` 的高 model-feasibility 不能直接解释成 current acceleration ZOH 已足够用于真实控制。主要剩余问题是 forecast mismatch 改变了 feasible-control set，而不是绝对 control limit 不足。

两个场景的 shared fraction 非常接近（65.35% / 65.79%），说明该现象不是单场景偶发。

## 9. 禁止错误外推

本结果不授权：

- current GT acceleration runtime input；
- production estimated acceleration ZOH runtime controller；
- future acceleration runtime input；
- 调 MPC cost 或 control limits；
- 修改 Landing Window；
- dynamic descent/contact。

下一步只允许在同一 `127/114` cohort 上，按预注册 horizon 集合计算“actual future vs H-second-preview+ZOH forecast”的 shared-sequence recovery curve，确定达到 80% 共享可行性需要多少 disturbance preview。

## 10. 回归门

本阶段新增 shared-sequence LP correctness/classification regression 后执行完整工作区验证：

```text
colcon build = PASS
colcon test  = PASS
496 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```
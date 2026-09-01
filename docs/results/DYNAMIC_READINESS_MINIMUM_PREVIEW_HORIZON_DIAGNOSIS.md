# Dynamic Readiness Minimum Preview Horizon Diagnosis

## 1. 冻结结论

本阶段严格只读取两个既有 active-control seed1 design Bag，不运行新 SITL、不读取 seed2/3、不修改 Landing Window、MPC 参数、acceleration/slew limits 或任何 runtime predictor。

冻结结论：

```text
DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT
```

预注册 preview horizons：

```text
H = {0.00, 0.10, 0.20, 0.30, 0.40, 0.55, 0.70, 1.00} s
```

在上一阶段 full-future `INNER_CONSERVATIVE` feasible cohort 上，`H=0`（只使用 start-time current GT deck acceleration，并在整个 1 s horizon 内 ZOH）已经恢复：

```text
combined = 126 / 127 = 99.21%
rigid    = 114 / 114 = 100.00%
```

因此：

```text
H50 = 0.00 s
H80 = 0.00 s
```

按预注册分类冻结 `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`。这说明对“LP 模型可行性”而言，不需要 future deck-acceleration preview 才能重新获得上一阶段的结构性 headroom；current acceleration 的 1 s ZOH 已几乎完全恢复 full-future feasibility。

该结论**不是**实际闭环控制成功证据：truncated forecast 下求得“feasible”只表示预测模型中存在 admissible sequence，不保证该 sequence 在真实未来 disturbance 下仍满足 readiness。因此下一步必须检查 current-acceleration ZOH 与真实 future disturbance 是否存在足够大的**共享可行控制序列集合**，不能直接把 H=0 解释成生产控制已解决。

## 2. 数据边界

唯一输入：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

Ground Truth 仅用于 offline：

- full-future INNER cohort reconstruction；
- deck acceleration preview/ZOH forecast construction。

没有 Ground Truth 进入 runtime，没有生成新 Bag。

## 3. Forecast 语义

对每个 full-future INNER-feasible start：

```text
0 <= tau < H : 使用 GT deck acceleration
 tau >= H     : ZOH 最后一个 preview acceleration
H = 0         : start-time current GT acceleration 全 1 s ZOH
H = 1.00      : 与 full-future oracle 完全一致
```

冻结 dynamics/constraints：

```text
dt = 0.05 s
horizon = 1.00 s
|u_axis| <= 1.5 m/s^2
|u_axis[k]-u_axis[k-1]| <= 0.25 m/s^2/cycle
INNER component limit = 0.15/sqrt(2)
```

## 4. Provenance gate

`H=1.00 s` 必须恢复上一阶段 full-future cohort `>=99%`。

实际：

```text
combined = 127/127 = 100%
rigid    = 114/114 = 100%
```

PASS。

## 5. Recovery curve

### combined_s1_control

| H / s | recovered | recovery |
| ---: | ---: | ---: |
| 0.00 | 126/127 | 99.21% |
| 0.10 | 127/127 | 100.00% |
| 0.20 | 127/127 | 100.00% |
| 0.30 | 127/127 | 100.00% |
| 0.40 | 127/127 | 100.00% |
| 0.55 | 127/127 | 100.00% |
| 0.70 | 127/127 | 100.00% |
| 1.00 | 127/127 | 100.00% |

### rigid_body_motion_s1_control

| H / s | recovered | recovery |
| ---: | ---: | ---: |
| 0.00 | 114/114 | 100.00% |
| 0.10 | 114/114 | 100.00% |
| 0.20 | 114/114 | 100.00% |
| 0.30 | 114/114 | 100.00% |
| 0.40 | 114/114 | 100.00% |
| 0.55 | 114/114 | 100.00% |
| 0.70 | 114/114 | 100.00% |
| 1.00 | 114/114 | 100.00% |

## 6. 解释

上一阶段证明：full-future disturbance oracle 下，冻结 control limits 存在 1 s readiness headroom。

本阶段进一步证明：如果只问“预测模型是否仍有 admissible sequence”，把 future disturbance 简化为 current acceleration ZOH 几乎不损失这份可行性。因此瓶颈不能继续归因为“需要超过 0.55 s 的 future acceleration preview”。

结合此前：

- current-cycle oracle state/disturbance 对既有 MPC first-control 的单步 leverage 很弱；
- current acceleration ZOH 下 1 s constrained sequence 又几乎总是可行；

当前最合理的结构性假设是：**问题在于如何选择/保持一个 readiness-compatible sequence，而不是缺少长 horizon future disturbance 信息。**

## 7. 禁止错误外推

本结果不授权：

- future acceleration runtime input；
- Ground Truth current acceleration runtime input；
- 直接复活此前失败的 soft speed-envelope / trajectory-MPC 版本；
- 增大 acceleration/slew limits；
- 修改 Landing Window；
- dynamic descent/contact。

下一阶段只能先做 current-acceleration ZOH 与 actual-future disturbance 的 shared-sequence feasibility，验证是否存在同一 admissible acceleration sequence 能同时满足两种 disturbance trajectory；在该 gate 通过前不得实现新的 runtime controller。

## 8. 回归门

本阶段新增 preview semantics/classification regression 后执行完整工作区验证：

```text
colcon build = PASS
colcon test  = PASS
495 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```

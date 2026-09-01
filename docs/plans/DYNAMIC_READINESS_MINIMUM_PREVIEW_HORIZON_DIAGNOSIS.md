# Dynamic Readiness Minimum Preview Horizon Diagnosis Plan

## 1. 目的

constrained oracle feasibility 已证明在冻结 `1.5 m/s^2 / 0.25 m/s^2-per-cycle` control limits 下，combined 与 rigid 两个 design episode 都存在大量 INNER 1 s feasible starts。上一阶段 current-cycle oracle 又证明瞬时 current-state/current-disturbance 改进不足。

因此下一问题收敛为：

```text
要把 full-future structural headroom 变成可用的序列控制，
至少需要多长的 future deck-disturbance preview？
```

本阶段只做离线 preview-timescale diagnosis，不运行新 SITL，不读取 held-out seed2/3，不修改 production controller。

## 2. 输入

只读取：

```text
combined_s1_control
rigid_body_motion_s1_control
```

并复用上一阶段相同 LP、真实上一周期 acceleration、GT initial relative state 与冻结 control limits。

## 3. 预注册 preview horizons

固定集合：

```text
H = {0.00, 0.10, 0.20, 0.30, 0.40, 0.55, 0.70, 1.00} s
```

禁止看到结果后新增中间 horizon。

## 4. truncated-oracle disturbance forecast

对每个 start：

1. `0 <= tau < H`：使用 offline GT deck acceleration；
2. `tau >= H`：zero-order hold 最后一个已预览 acceleration；
3. `H=0`：整个 1 s 使用 start-time current GT acceleration ZOH；
4. `H=1.00`：等价 full-future oracle，应复现上一阶段 INNER feasibility。

GT 仍仅用于 offline upper-bound timescale diagnosis，不能进入 runtime。

## 5. scoring cohort

主 cohort 只使用上一阶段 **full-future INNER feasible** 的 starts：

```text
combined full-future INNER = 127 starts
rigid full-future INNER    = 114 starts
```

这样问题是“给定已经证明物理可达的 start，需要多少 preview 才能恢复其可达性”，而不是被一开始就物理不可达的 start 稀释。

对每个 H 报告：

```text
recovered INNER feasible count
recovery fraction relative to full-future INNER set
```

并分别给 combined/rigid。

## 6. 固定恢复门

定义：

```text
H80 = 最小 H，使两个 episode 的 recovery fraction 均 >= 80%
H50 = 最小 H，使两个 episode 的 recovery fraction 均 >= 50%
```

若不存在则为 null。

## 7. 冻结分类

### `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`

```text
H80 <= 0.20 s
```

说明短时 anticipation 已可恢复绝大多数 full-future headroom。

### `DYNAMIC_READINESS_PREVIEW_WITHIN_0P55S_SUFFICIENT`

```text
0.20 < H80 <= 0.55 s
```

说明所需前瞻时尺度落在当前 horizontal-position trusted horizon `0.55 s` 内，但不代表 future acceleration 已获生产授权。

### `DYNAMIC_READINESS_PREVIEW_GT_0P55S_REQUIRED`

```text
H80 > 0.55 s
```

说明绝大多数结构可达性需要超过当前 trusted horizontal-position horizon 的 disturbance anticipation；不得直接用现有 predictor 接生产控制。

### `DYNAMIC_READINESS_PREVIEW_RECOVERY_INSUFFICIENT`

若 `H=1.00 s` 不能对 full-future INNER cohort 达到 `>=99%` recovery，说明 evaluator/truncation provenance 不一致，停止并修复，不输出控制结论。

## 8. correctness gates

单测必须覆盖：

1. H=1.00 的 forecast 与 full-future disturbance完全一致；
2. H=0 为 current acceleration 全程 ZOH；
3. preview horizon 单调增加时 forecast 的 GT-prefix 长度不减少；
4. full-future INNER cohort 在 H=1.00 recovery >=99%；
5. classification boundary `0.20/0.55 s` 固定。

不强制 feasibility recovery 对 H 数学单调，因为 ZOH approximation 与 slew interaction 可能使个别 start 非单调；必须报告实际曲线，不能人工单调化。

## 9. 禁止事项

- 不运行新 SITL；
- 不读取 seed2/3；
- 不调 preview horizon 集合；
- 不改变 acceleration/slew limits；
- 不修改 Landing Window；
- 不复活此前失败的 future-position trajectory MPC 版本；
- 不把 GT future acceleration 当成 runtime feature；
- 不启用下降/contact。

## 10. 后续授权边界

若 H80 `<=0.55 s`，下一阶段才允许检查**现有在线可用 predictor 输出**是否能在同一时尺度提供足够的 causal anticipation；优先验证 forecast quality/command leverage，再谈 runtime integration。

若 H80 `>0.55 s`，则当前已验证 predictor horizon 与所需 anticipation 时尺度不匹配，必须先解决预测结构/可信度或重新审视 dynamic benchmark，而不是直接接 future acceleration。

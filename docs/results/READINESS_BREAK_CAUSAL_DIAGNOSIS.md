# Dynamic Landing Readiness Break — Local Causal Diagnosis

## 1. 目的与边界

本诊断只使用已经冻结的 Marine dynamic 六个正式 Bag：

```text
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

不运行新的 SITL，不修改 production 参数，不改变已经冻结的 Landing Window：

```text
horizontal error enter threshold = 0.15 m
horizontal relative-speed enter threshold = 0.15 m/s
required continuous duration = 1.00 s
```

Ground Truth 只用于离线物理评分和因果分解，绝不进入控制器。当前 dynamic descent、final descent、touchdown、contact、`NAV_LAND` 和 automatic Disarm 仍保持禁止。

离线分析入口：

```text
scripts/analyze_readiness_break_local_dynamics.py
```

## 2. Readiness 口径

本诊断明确区分三种 streak，避免把“水平物理包络”误写成正式 Landing Window readiness：

1. **online zero-reject streak**：`/landing/window_reject_reasons == 0`。
2. **formal GT counterfactual readiness**：只把 online mask 中的 horizontal-error 与 relative-speed 两个 bit 替换为 Ground Truth 判定，其余视觉、姿态、相对高度等在线安全 bit 原样保留。
3. **GT horizontal envelope**：只检查 Ground Truth `horizontal error <= 0.15 m` 且 `relative speed <= 0.15 m/s`，仅作为物理上界分解，不作为授权口径。

正式结论以第 2 种为准，与 `scripts/analyze_landing_window_truth_rejects.py` 的冻结语义一致。

## 3. 冻结 Bag 重新核算

对六个 Bag 重新按统一脚本核算后，online 与 formal GT counterfactual 最长连续时间为：

| Episode | online zero-reject max (s) | formal GT counterfactual max (s) | GT horizontal envelope max (s) |
|---|---:|---:|---:|
| combined s1 | 0.551 | 0.600 | 0.600 |
| combined s2 | 0.300 | 0.550 | 0.600 |
| combined s3 | 0.450 | 0.650 | 0.650 |
| rigid s1 | 0.150 | 0.300 | 0.550 |
| rigid s2 | 0.250 | 0.550 | 0.550 |
| rigid s3 | 0.200 | 0.600 | 0.700 |

因此结论保持不变但数值口径被纠正：

```text
6/6 dynamic episodes formal GT counterfactual readiness < 1.00 s
maximum formal GT counterfactual readiness = 0.650 s
DYNAMIC_DESCENT_NOT_AUTHORIZED
```

同一批 Bag 中，online relative-speed reject 相对 GT 的 `estimated unsafe / GT safe` false-reject 占 online speed rejects 约 `39.4%`。这说明 estimator 仍影响 online window，但即使离线消除 position/speed false reject，物理 readiness 仍达不到 `1.00 s`，所以 estimator threshold error 不是唯一阻塞项。

## 4. 重点 cohort

对 formal GT counterfactual streak 中 `duration >= 0.20 s` 且最终被 relative speed 或 position+speed 打断的事件，共得到：

```text
combined: 13 events
rigid:     8 events
total:    21 events
```

六个 episode 的 break-endpoint 中位数具有高度一致的方向性：

| Episode | estimated-vrel / GT-vrel direction cosine median | estimated vrel projected on GT vrel (m/s) median | true relative accel along GT vrel (m/s²) median | UAV accel along GT vrel (m/s²) median | MPC accel FF along GT vrel (m/s²) median |
|---|---:|---:|---:|---:|---:|
| combined s1 | -0.722 | -0.099 | +0.910 | -0.415 | -0.269 |
| combined s2 | -0.598 | -0.076 | +0.937 | -0.364 | -0.512 |
| combined s3 | -0.980 | -0.106 | +0.823 | -0.341 | -0.291 |
| rigid s1 | -0.421 | -0.079 | +1.036 | -0.660 | -0.021 |
| rigid s2 | -0.942 | -0.138 | +0.843 | -0.306 | -0.225 |
| rigid s3 | -0.658 | -0.096 | +0.835 | -0.210 | -0.215 |

这里使用：

```text
v_rel = v_deck - v_uav
```

因此 `true relative accel along GT vrel > 0` 表示当前真实相对速度模长正被继续放大；`UAV accel along GT vrel < 0` 表示无人机实际加速度方向在这一时刻反而推动 `v_rel` 增长。

21 个 speed-break 事件中：

```text
absolute MPC acceleration limit binding = 0 / 21
increment-limit binding                = 8 / 21
prediction age median by episode       = 0.036–0.052 s
```

所以不存在“绝对加速度能力被 1.5 m/s² 上限普遍卡死”的证据；控制增量约束也不是 6 个 seed 一致的必要条件；prediction age 同样没有出现足以解释 break 的跨 seed 激增。

## 5. 条件匹配反证

为了避免只看 break endpoint 的选择偏差，脚本把 speed-break 前最后一个 safe sample 与同 scenario、相同 physical phase，并按下列固定 bin 匹配的“随后至少继续 safe 0.30 s”样本比较：

```text
horizontal error bin = 0.05 m
relative speed bin   = 0.05 m/s
deck acceleration bin = 0.25 m/s²
physical phase = exact match
```

严格匹配覆盖为：

```text
combined: 5 / 13 speed-break events
rigid:    2 / 8 speed-break events
```

覆盖率有限，因此该分析只作为机制加强证据，不单独作为 production promotion gate。

### 5.1 Combined

break 相对 matched-stable 的主要变化：

```text
true relative accel along vrel:        +1.525 m/s², Cohen d = +5.40
UAV accel along vrel:                  -1.324 m/s², Cohen d = -3.38
MPC accel FF along vrel:               -0.907 m/s², Cohen d = -2.70
estimated-vrel direction cosine:       -1.292,       Cohen d = -3.47
estimated vrel projected on GT vrel:   -0.194 m/s,   Cohen d = -4.02
estimated-vrel vector error:           +0.106 m/s,   Cohen d = +2.07
prediction age:                        +0.0004 s,    Cohen d = +0.04
```

上述关键方向在 combined s1/s2/s3 三个 episode 上保持一致。

### 5.2 Rigid-body motion

虽然严格匹配只覆盖两个 episode，但方向仍与 combined 一致：

```text
true relative accel along vrel:        +1.448 m/s², Cohen d = +5.63
UAV accel along vrel:                  -1.112 m/s², Cohen d = -2.36
estimated-vrel direction cosine:       -0.878,       Cohen d = -2.26
estimated vrel projected on GT vrel:   -0.217 m/s,   Cohen d = -2.48
prediction age:                        +0.011 s
absolute acceleration binding:          0
```

MPC acceleration FF 在 rigid 的严格 matched subset 中没有达到同样强的跨 episode 一致性，因此不能把“某一个 MPC 输出项符号错误”单独写成完整根因。

## 6. 主导机制

当前六 Bag 支持的最小跨 seed 因果结论是：

```text
READINESS_BREAK_DOMINANT_MECHANISM =
LOCAL RELATIVE-VELOCITY PHASE/DIRECTION ERROR
+ MPC/PX4 CLOSED-LOOP COUPLING
```

更具体地说：

1. 当系统已经进入接近成功的 readiness streak 后，online Relative-MPC current relative-velocity state 在 break 前经常出现与真实 `v_rel` 明显错相甚至反向；六个 episode 的 speed-break endpoint median direction cosine 全为负。
2. 在同一时刻，真实 `v_rel` 的沿自身方向加速度在六个 episode 全为正，说明物理相对速度正在被推离着陆包络。
3. combined 中 MPC acceleration feedforward 与真实所需纠偏方向存在强冲突；rigid 中该项不够一致，但实际 UAV acceleration 仍在六个 episode 一致表现为促进 `v_rel` 增长。
4. PX4 position/velocity loop 同时在试图恢复位置/速度，因此最终表现不是单一 estimator 或单一 MPC 参数错误，而是 current relative-velocity phase error 与低层闭环叠加后的局部方向冲突。

因此当前不支持以下简单归因：

- **不是纯 solver/算力问题**：六轮 fallback/non-solved/deadline miss 都为 0。
- **不是绝对 acceleration authority saturation**：21 个 speed-break endpoint 的 1.5 m/s² absolute limit binding 为 0。
- **不是 prediction age 主导**：matched combined 几乎无 age 差异；episode median 仍处于约 36–52 ms。
- **不是仅 online false reject**：formal GT counterfactual 仍 6/6 `<1.00 s`。
- **不是单纯 deck acceleration spike**：matched 中 deck acceleration 变化显著小于 UAV/relative acceleration 变化，且方向并非唯一解释。

## 7. 对下一结构修复的约束

诊断已经满足“存在跨 seed 可泛化局部机制”的要求，因此不是 `NO_GENERALIZABLE_LOCAL_FIX_YET`。下一步允许进入 frozen-data 最小结构 counterfactual，但仍禁止直接修改 production controller。

下一候选应针对**readiness 内部的 acceleration-direction conflict**，而不是重新做全局参数 sweep。优先候选定义为：

```text
readiness-preserving acceleration-direction governor
```

设计约束：

1. 只使用 online 可用量，禁止 Ground Truth、仿真 motion phase 和未授权 future horizontal velocity/acceleration。
2. 只在现有 Landing Window capture/readiness envelope 内作用；离开 envelope 立即退回已冻结 baseline。
3. 不替换当前 strongest tracker，也不改变 `0.15 m / 0.15 m/s / 1.00 s` 阈值。
4. 只限制“与 PX4 当前有效速度纠偏方向冲突”的 acceleration-feedforward 分量；不新增更大 acceleration authority。
5. frozen-bag counterfactual 必须先证明 finite、limits、no-new-false-open，并给出可验证的 local closed-loop scoring；若不能证明 worst readiness 改善，则不得接入 production。

## 8. 当前授权状态

```text
local causal diagnosis: COMPLETE
production controller change: NOT AUTHORIZED YET
dynamic descent/contact: NOT AUTHORIZED
next gate: readiness-preserving acceleration-direction governor frozen-bag counterfactual
```

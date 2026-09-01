# Landing Window Split-Channel Causal Safety Qualification

## 1. 结论

本阶段按冻结理论、build guide 和 design/held-out split 完成 offline qualification。最终结论：

```text
LANDING_WINDOW_POSITION_CAUSAL_GUARD_NOT_SUPPORTED
```

但该结论包含一个可保留的正结果：

```text
velocity persistent guard = SUPPORTED_FOR_LATER_SHADOW_DESIGN
selected T_v = 0.20 s
```

position control-cycle persistence 没有通过 design mandatory gate，因此：

- 不选择 `T_p`；
- 不做 combined guard promotion；
- 不修改 production Landing Window；
- 不恢复 dynamic shadow expansion / command authority / descent。

## 2. 冻结输入和候选

Velocity：

```text
fixed-lag history = 0.40 s
w_recent = 1.0841008128249028
w_old    = -0.24123558180605872
unsafe evidence:
  baseline speed <= 0.15 m/s
  candidate speed > 0.15 m/s
```

Position：

```text
raw candidate = latest accepted marker_pose_ned.xy - causal PX4 local_position.xy
marker age <= 0.20 s
unsafe evidence:
  baseline horizontal error <= 0.15 m
  raw candidate horizontal error > 0.15 m
```

两个 channel 的 dwell 都只能从：

```text
{0.10, 0.15, 0.20, 0.25, 0.30} s
```

在 design set 内选择，held-out 不参与 selection。

## 3. Baseline replay contract

所有 held-out Bag 在不加 guard 时，离线 Landing Window replay 均复现 recorded open-transition count；有 open 的 static/rollpitch transition time 也在冻结 `0.15 s` tolerance 内匹配：

```text
static replay delta     ~= 0.00018 s
rollpitch replay delta  ~= 0.04977 s
combined_s2/s3          0 recorded / 0 replayed
rigid_s2/s3             0 recorded / 0 replayed
```

因此 promotion replay 没有因离线状态机语义不一致失效。

## 4. Velocity design selection

PRIMARY NEW rigid 原 false-open：

```text
open_time = 1788229557.24343 s
```

各 dwell：

```text
T_v=0.10 s  mandatory hit PASS, design true-safe false-veto=4/162=2.47%
T_v=0.15 s  mandatory hit PASS, design true-safe false-veto=0/162=0%
T_v=0.20 s  mandatory hit PASS, design true-safe false-veto=0/162=0%
T_v=0.25 s  mandatory hit FAIL
T_v=0.30 s  mandatory hit FAIL
```

按预注册“通过 hard gates 的最大 dwell”规则：

```text
selected T_v = 0.20 s
```

selection 明确记录：

```text
design_selection_used_held_out = false
```

## 5. Velocity held-out promotion

六个 held-out episode：

```text
candidate availability = 100% each episode
baseline replay contract = PASS each episode
held-out augmented false-open = 0 each episode
true-safe false-veto = 2/1050 = 0.1905%
aggregate threshold <=15% = PASS
per-episode threshold <=25% = PASS
```

其中：

- static 原 GT-invalid open 被 guard 打断，之后产生的 open 是 GT-valid；
- rollpitch 原 GT-valid open retention=`100%`；
- combined_s2/s3、rigid_s2/s3 继续保持 `0` false-open。

因此 velocity channel 可以冻结为：

```text
LANDING_WINDOW_VELOCITY_PERSISTENT_CAUSAL_GUARD_SUPPORTED_FOR_LATER_SHADOW_DESIGN
T_v = 0.20 s
```

该结论只允许以后在 position channel 闭合后，另存计划实现 default-off safety shadow；当前不能独立进入 production。

## 6. Position design failure

已知 speed-veto 后 horizontal-position false-open：

```text
open_time ~= 1788229560.99358 s
baseline horizontal-error max = 0.13364 m
GT horizontal-error max       = 0.20968 m
```

raw marker candidate 在该 preceding 1 s：

```text
availability = 20/20
raw candidate max = 0.17158 m
truth max         = 0.20968 m
baseline max      = 0.13364 m
raw-baseline mean delta ~= +0.04314 m
```

raw candidate 的方向是有用的：它比 estimator 更接近 unsafe 边界。但 unsafe evidence 只出现在：

```text
10 / 20 control cycles
```

且基本呈 20 Hz control clock 上隔周期交替：

```text
raw > 0.15, raw < 0.15, raw > 0.15, raw < 0.15, ...
```

这是 accepted marker event rate / latest-hold semantics 与 20 Hz control clock 的采样关系导致的，而不是 candidate unavailable：20/20 都有合法 marker。

因此最短 `T_p=0.10 s` 也无法形成连续 evidence，所有 frozen dwell：

```text
0.10 / 0.15 / 0.20 / 0.25 / 0.30 s
mandatory horizontal false-open hit = FAIL
```

按预注册规则：

```text
selected T_p = none
LANDING_WINDOW_POSITION_CAUSAL_GUARD_NOT_SUPPORTED
```

不得在本阶段事后把 timer 改为 marker-event count、降低 dwell、改变阈值或使用 held-out 调参。

## 7. 为什么不能 promotion combined guard

理论要求 velocity 与 position 两 channel 都先单独通过。

当前：

```text
velocity supported = true
position supported = false
```

所以：

```text
combined promotion = blocked
failure = missing_selected_channel_dwell
```

即使 velocity evidence 很强，也不能用它掩盖此前已经证明的独立 position false-safe。

## 8. 新增工具与测试

新增：

```text
scripts/evaluate_landing_window_split_channel_causal_safety_guard.py
src/aruco_precision_landing_cpp/test/test_landing_window_split_channel_causal_safety_guard.py
```

测试覆盖：

- causal latest-before pairing；
- persistent timer；
- false/gap reset；
- baseline-safe/candidate-unsafe evidence；
- largest-passing design dwell selection；
- guard break window dwell；
- CTest integration。

fresh workspace regression：

```text
487 tests, 0 errors, 0 failures, 0 skipped
```

## 9. 下一最高价值任务

position candidate 本身并非完全无信息：在 mandatory horizontal false-open 1 s 内，它把 max error 从 baseline `0.13364 m` 提升到 `0.17158 m`，且 10/20 cycles 正确指出 unsafe。失败点是**control-cycle persistence semantics**。

因此下一阶段只能先保存并提交一个 **accepted-marker event-domain position safety qualification** 计划，检验：

1. 是否可在 marker event clock 上定义连续 `N` 次 unsafe evidence，而不是要求 20 Hz control cycle 每帧连续；
2. event-domain guard 是否能命中 NEW rigid horizontal false-open；
3. static/rollpitch + dynamic held-out 的 true-safe false-veto/retention 是否满足冻结门；
4. 最终仍只能增加拒绝，不得新增授权。

velocity `T_v=0.20 s` 保留为已通过证据，不重新调参。position event-domain qualification PASS 前，production Landing Window、dynamic shadow、command authority、dynamic descent/contact 继续禁止。

# Landing Window Split-Channel Causal Safety Guard 构建与验证

## 1. 本阶段范围

本阶段只实现 offline evaluator 与 ROS-free 测试，不修改 production node、LandingWindow、YAML 或 launch 参数，不生成新 SITL。

输入、公式、dwell grid、design/held-out split 和 promotion gates 以：

```text
docs/reference/LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD.md
```

为唯一理论定义。

## 2. 复用模块

直接复用：

- `scripts/analyze_causal_fixed_lag_innovation_reconstruction.py`
  - receipt-time two-bin history
  - frozen coefficients
  - causal reconstruction candidate
- `scripts/diagnose_landing_window_multi_channel_false_safe.py`
  - online/GT channel labels
  - source attribution
  - false-safe interval helpers
- `scripts/evaluate_dynamic_landing_window_truth_gate.py`
  - Ground-Truth false-open scoring
- `/landing/marker_pose_ned`
  - accepted raw marker absolute position in local NED
- `/fmu/out/vehicle_local_position_v1`
  - PX4 UAV position/velocity
- `/landing/relative_mpc/current_state`
  - production relative state
- `/landing/window_reject_reasons`
  - original Reactive Window conditions

不得重新实现一套不同的 fixed-lag coefficients 或 history semantics。

## 3. 新 evaluator

新增：

```text
scripts/evaluate_landing_window_split_channel_causal_safety_guard.py
```

职责：

1. 加载 design/held-out frozen bags；
2. 在 production WAIT_LANDING_WINDOW control clock 上对齐：
   - baseline relative state；
   - fixed-lag velocity candidate；
   - latest accepted marker pose；
   - PX4 local position；
   - original reject mask/window state；
   - offline physical Ground Truth；
3. 生成 `E_v(t)` / `E_p(t)`；
4. 对 frozen dwell grid 分别做 persistence replay；
5. 只使用 design episodes 选择 `T_v/T_p`；
6. 用 held-out episodes 评分 channel-level gates；
7. 两 channel 都 PASS 后才评分 combined guard；
8. 输出 JSON，最终 conclusion 只允许：

```text
LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD_SUPPORTED_FOR_SHADOW_DESIGN
LANDING_WINDOW_VELOCITY_CAUSAL_GUARD_NOT_SUPPORTED
LANDING_WINDOW_POSITION_CAUSAL_GUARD_NOT_SUPPORTED
LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_GUARD_NOT_SUPPORTED
```

失败返回非零。

## 4. 时间对齐

统一使用 rosbag receipt time 作为在线 availability clock。

### 4.1 Velocity

fixed-lag query 必须保持已有 production-shadow receipt-time semantics；不能使用 future estimator event。

### 4.2 Position

`marker_pose_ned` 只允许 latest-before-query：

```text
marker_receipt_time <= query_receipt_time
```

并要求：

```text
0 <= age <= 0.20 s
```

禁止 nearest-future pairing。

PX4 local position同样使用 latest-before-query 或已有 causal pairing，不能用未来样本。

## 5. Persistent timer

定义 ROS-free helper：

```text
persistent_veto(evidence, time, dwell)
```

规则：

- evidence `false` -> timer 清零，veto=false；
- evidence `true` 且连续 -> duration 累加；
- `duration >= dwell` -> veto=true；
- 时间回退/nonfinite -> fail closed for evaluator row，并计入 contract failure；
- control gap > 0.10 s -> continuity 清零。

## 6. Design-only selection

对每个 channel 的 dwell：

```text
0.10 / 0.15 / 0.20 / 0.25 / 0.30 s
```

生成 design summary。只保留通过理论文档 design hard gates 的 dwell，然后选最大值。

JSON 必须显式输出：

```text
design_selection_used_held_out = false
selected_velocity_dwell_s
selected_position_dwell_s
```

如果代码路径读取 held-out 指标参与 selection，测试必须失败。

## 7. Held-out scoring

每 episode 输出：

```text
velocity_candidate_availability_fraction
position_candidate_availability_fraction
velocity_true_safe_false_veto_count/fraction
position_true_safe_false_veto_count/fraction
combined_true_safe_false_veto_count/fraction
original_open_transition_count
original_false_open_transition_count
augmented_open_transition_count
augmented_false_open_transition_count
GT_valid_open_retention_count/fraction
```

还要输出每个 augmented transition 的 Ground-Truth dwell failure reason。

## 8. 测试

新增：

```text
src/aruco_precision_landing_cpp/test/test_landing_window_split_channel_causal_safety_guard.py
```

至少覆盖：

1. persistent timer 在 0.20 s 连续 evidence 后触发；
2. gap/false evidence 会 reset；
3. marker latest-before-query，禁止 future sample；
4. marker age >0.20 s invalid；
5. design selection 选最大 passing dwell；
6. held-out 不参与 selection；
7. augmented authorization 是原 authorization 的子集；
8. invalid/nonfinite input fail closed；
9. Ground Truth 只存在 scoring path，不进入 candidate construction。

注册到 package CTest。

## 9. 验证顺序

严格顺序：

```text
A. pure unit tests
B. NEW rigid mandatory design false-open replay
C. historical design combined_s1/rigid_s1
D. select T_v/T_p once
E. static/rollpitch held-out
F. dynamic held-out seed2/3
G. combined guard promotion
H. full workspace build/test
I. sync docs
J. commit stage
```

任何前置硬门 FAIL，后续仍可完成离线评分用于冻结负结果，但不得修改 dwell grid、阈值或 coefficient。

## 10. 最终构建回归

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose

git diff --check
```

阶段完成后同步：

- `docs/reference/SYSTEM_OVERVIEW.md`
- `docs/plans/NEXT_DEVELOPMENT_PLAN.md`
- `docs/results/DATA_PROVENANCE.md`
- 根 README
- package README
- `docs/README.md`
- `docs/guides/OPERATIONS.md`
- 本阶段结果文档

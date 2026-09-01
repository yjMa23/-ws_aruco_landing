# DeckMotion UAV-Origin Input-Consistency Upper-Bound Diagnosis — Build & Validation

## 1. 目标

本说明只实现离线 input-consistency scorer，不修改 production estimator/controller。阶段目标是比较 U0/U1/U2 三个固定 oracle，并冻结 attribution 结论。

## 2. 输入

仅允许：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

每个 episode 必须包含：

```text
bag/metadata.yaml
controller_config.yaml
```

依赖既有工具：

```text
scripts/replay_deck_motion_estimator.py
scripts/diagnose_deck_motion_ideal_relative_position_information.py
scripts/dynamic_physical_truth.py
scripts/diagnose_deck_motion_kf_acceleration_temporal_error_structure.py
scripts/evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility.py
```

不新增外部依赖。

## 3. 新 scorer 落点

新增：

```text
scripts/diagnose_deck_motion_uav_origin_input_consistency.py
```

优先复用上一阶段：

- `ConstantAccelerationTranslationReplay`；
- `replay_ca_sources`；
- `header_xy_samples` / `interpolate_header_xy` / `ideal_relative_xy`；
- production C++ replay / K0 pairing；
- frozen full-future INNER cohort；
- lag profile / shared-feasibility scoring。

不得复制 production replay parser 或重新定义 cohort 语义。

## 4. 实现步骤

### 4.1 加载 formal replay

对每个 episode：

1. 调用 production replay；
2. 获取 formal `replay_input`、update status sequence、C++ K0 sources；
3. 用 recorded input Python CA replay复现 C++ K0；
4. 验证 `622/622` source pairing 与 `<=1e-8 m/s²` max acceleration error。

失败即停止 episode attribution。

### 4.2 构造 header-time physical oracle

从 `load_physical_truth()` 得到 deck/UAV samples。

构造：

```text
p_deck,NE^GT(t)
p_uav,NE^GT(t)
v_uav,NE^GT(t)
```

均以 simulation header time为横轴，并在 `INPUT.sample_time_s` 上线性插值。

覆盖率必须 `100%`；不得 extrapolate。

### 4.3 构造五条 replay

为 cross-stage provenance + 当前候选，固定运行：

```text
O1: ideal position + recorded UAV velocity + production R
O2: ideal position + recorded UAV velocity + near-exact R
U0: recorded position + ideal UAV velocity + production R
U1: ideal position + ideal UAV velocity + production R
U2: ideal position + ideal UAV velocity + near-exact R
```

near-exact horizontal std固定：

```text
1e-6 m
```

不运行其他 std、gain、filter 或 tau。

vertical position/UAV velocity始终使用 recorded value。

### 4.4 复现 O1/O2

本 scorer 必须重现上一阶段每个 episode 的：

```text
RMSE
best lag
shared count
```

容差：

```text
RMSE absolute <= 1e-9
lag exact grid value
shared integer exact
```

否则 classification=`UAV_ORIGIN_INPUT_CONSISTENCY_PROVENANCE_FAILURE`。

### 4.5 Input consistency diagnostics

对所有 oracle-covered formal INPUT报告：

- recorded-vs-GT UAV horizontal velocity vector RMSE/P95/max；
- N/E signed bias。

对相邻 production-accepted interval报告：

- recorded trapezoidal UAV displacement vs GT UAV displacement；
- ideal trapezoidal UAV displacement vs GT UAV displacement；
- ideal relative-position delta + recorded origin displacement隐含的 deck displacement误差；
- ideal relative-position delta + ideal origin displacement隐含的 deck displacement误差。

这些 diagnostic 不参与 candidate选择。

### 4.6 Formal cohort scoring

复用 full-future INNER cohort：

```text
combined 127
rigid 114
```

对 U0/U1/U2分别输出：

```text
availability_fraction
future_source_usage_count
current acceleration RMSE/P95/max
current_rmse_to_k0_ratio
best_lag_s
current_zoh_shared_feasible_count
local_pass
```

material gate固定：

```text
availability >= 0.95
future_source_usage_count == 0
RMSE/K0 <= 0.60
best_lag <= 0.15 s
shared >= 20 (combined) / 30 (rigid)
```

## 5. 单元/回归测试

新增：

```text
src/aruco_precision_landing_cpp/test/test_deck_motion_uav_origin_input_consistency.py
```

至少覆盖：

1. header-time velocity interpolation；
2. out-of-range不 extrapolate；
3. horizontal UAV velocity replacement不改变 vertical；
4. U0不改 position；
5. U1/U2 ideal position + ideal velocity composition；
6. initialization同样使用 replaced UAV horizontal velocity；
7. displacement consistency公式；
8. O1/O2 cross-stage provenance comparison；
9. material gate边界；
10. 六类 classification priority。

接入 CTest。

## 6. 正式运行

先运行 scorer regression：

```bash
python3 src/aruco_precision_landing_cpp/test/test_deck_motion_uav_origin_input_consistency.py
```

然后 formal scorer：

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
python3 scripts/diagnose_deck_motion_uav_origin_input_consistency.py \
  --replay-executable install/aruco_precision_landing_cpp/lib/aruco_precision_landing_cpp/deck_motion_estimator_replay \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

正式 scorer 不应生成/修改 Bag。

## 7. 全工作区验证

结论写入结果页并同步文档后执行：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

必须：

```text
0 errors
0 failures
0 skipped
```

并执行：

```bash
git diff --check
git status --short --branch
```

## 8. 阶段交付

同步至少：

```text
README.md
docs/README.md
docs/guides/OPERATIONS.md
docs/reference/SYSTEM_OVERVIEW.md
docs/results/DATA_PROVENANCE.md
src/aruco_precision_landing_cpp/README.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
```

新增结果：

```text
docs/results/DECK_MOTION_UAV_ORIGIN_INPUT_CONSISTENCY_UPPER_BOUND_DIAGNOSIS.md
```

全部验证通过后提交 clean checkpoint。任何 oracle正结果都不允许直接修改 production source/R/Q 或解锁 dynamic descent。

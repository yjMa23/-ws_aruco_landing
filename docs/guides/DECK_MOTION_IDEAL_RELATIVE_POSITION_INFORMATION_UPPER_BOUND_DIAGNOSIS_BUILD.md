# DeckMotion Ideal Relative-Position Measurement Information Upper-Bound Diagnosis Build & Validation

## 1. 输入

只允许两个既有 design control episode：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

每个 episode 必须包含：

```text
bag/metadata.yaml
controller_config.yaml
```

需要的正式/离线数据：

```text
formal DeckMotionEstimator INPUT/PREDICT replay provenance
/simulation/deck/ground_truth
/simulation/uav/ground_truth_pose
active-control replay records
```

## 2. 实现落点

新增：

```text
scripts/diagnose_deck_motion_ideal_relative_position_information.py
src/aruco_precision_landing_cpp/test/test_deck_motion_ideal_relative_position_information.py
```

仅使用现有 C++ `deck_motion_estimator_replay` 作为 production K0 provenance source；不修改 production `DeckMotionEstimator`。

Python candidate replay复用 Singer diagnosis 已验证的：

```text
SingerConfig
constant_acceleration_axis_matrices
assemble_xyz
SingerTranslationReplay update/origin-compensation semantics
```

新建 CA replay 子类时只覆盖 propagation，使其严格使用 production constant-acceleration F/Q。

## 3. 实现顺序

### 3.1 Formal production replay

调用现有：

```text
run_production_replay()
```

取得：

```text
formal replay_input
production update-status sequence
production K0 source per PREDICT index
strict replay equivalence
```

### 3.2 Python CA baseline replay

用 recorded INPUT value + production status sequence重放 Python CA state。

每个 PREDICT index 比较：

```text
sample_time
K0 acceleration xyz
```

要求：

```text
source count = 622 / 622
sample-time max error <= 1e-9 s
acceleration vector max error <= 1e-8 m/s²
```

若失败，本阶段停止为 provenance failure。

### 3.3 Ground-Truth header-time interpolation

加载 physical deck/UAV truth 后按 `header_time_s` 排序。

对每个 formal INPUT sample time 做线性插值，构造：

```text
ideal_n = deck.north_m - uav.north_m
ideal_e = deck.east_m - uav.east_m
```

要求所有正式 INPUT 中进入 production initialized/updated/reinitialized sequence 的 sample 均有 ideal XY coverage。

### 3.4 O1 replay

复制 InputRecord：

```text
x <- ideal_n
y <- ideal_e
z <- recorded z
uav_velocity <- recorded
sample_time <- recorded
```

CA config完全 production。

### 3.5 O2 replay

输入与 O1 相同，只构造一个 offline config copy：

```text
measurement_horizontal_std_m = 1e-6
```

不得修改 controller YAML 文件。

### 3.6 Cohort scoring

复用 Singer diagnosis 的：

```text
full-future INNER cohort
truth acceleration lookup
fixed lag profile
shared-sequence feasibility
```

输出 K0/O1/O2：

```text
current RMSE/P95
RMSE/K0
best lag
current-ZOH shared count
availability/future-source usage
```

## 4. 分类

固定 gate：

```text
RMSE/K0 <= 0.60
best lag <= 0.15 s
shared >= 2 * K0 shared
availability >= 95%
future source usage = 0
```

分类只能是：

```text
IDEAL_RELATIVE_POSITION_MEASUREMENT_VALUE_DOMINANT
RELATIVE_POSITION_MEASUREMENT_WEIGHTING_OR_BANDWIDTH_DOMINANT
POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT
IDEAL_RELATIVE_POSITION_INFORMATION_MIXED
IDEAL_RELATIVE_POSITION_INFORMATION_PROVENANCE_FAILURE
```

不得看结果后调整 0.60/0.15/2× gate。

## 5. Unit tests

至少覆盖：

1. header-time exact interpolation；
2. header-time midpoint interpolation；
3. out-of-range interpolation reject；
4. ideal input 只替换 x/y；
5. CA propagation 使用 exact production F/Q；
6. production config copy 不被 O2 mutation；
7. source comparison detects acceleration mismatch；
8. O1 pass classification；
9. O1 fail/O2 pass classification；
10. O2 fail classification；
11. provenance failure classification。

并接入 CTest。

## 6. 运行命令

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
source install/setup.bash

python3 scripts/diagnose_deck_motion_ideal_relative_position_information.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

脚本应输出 machine-readable JSON，并用非零返回码表示非-supported attribution 结论；负结论不允许被 runner 当作程序错误吞掉。

## 7. 全工作区验证

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

## 8. 完成后同步

结果写入：

```text
docs/results/DECK_MOTION_IDEAL_RELATIVE_POSITION_INFORMATION_UPPER_BOUND_DIAGNOSIS.md
```

并同步根 README、docs index、OPERATIONS、SYSTEM_OVERVIEW、DATA_PROVENANCE、包 README、NEXT_DEVELOPMENT_PLAN 后提交 clean checkpoint。

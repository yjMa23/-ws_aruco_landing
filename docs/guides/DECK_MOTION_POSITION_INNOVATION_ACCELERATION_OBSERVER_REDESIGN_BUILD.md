# DeckMotion Position-Innovation Acceleration Observer Redesign Build & Validation

## 1. 输入边界

第一阶段严格只使用：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

禁止新 SITL、seed2/3、PRIMARY、参数重调或 production source switch。

## 2. Replay 最小改动

只修改：

```text
src/aruco_precision_landing_cpp/src/deck_motion_estimator_replay.cpp
```

新增独立只读 query：

```text
FILTER_STATE index
```

输出：

```text
sample_time_s
relative_position_ned_m[3]
underlying_kf_velocity_ned_mps[3]
underlying_kf_acceleration_ned_mps2[3]
```

数据只来自 `estimate()` 和已有 const diagnostic getter。不得修改 `DeckMotionEstimator::update()/predict()`、source selection、ROS topic、参数或控制器。

Scorer 在每个 formal `INPUT` **之前**插入 `FILTER_STATE`，因此记录严格表示该 measurement 到来前的 estimator posterior state；第一次初始化前 query 允许 invalid。

## 3. Innovation 重建

新增：

```text
scripts/diagnose_deck_motion_position_innovation_acceleration_information.py
```

流程：

1. 通过 `load_episode_inputs()` / `build_replay_input()` 构造 formal production replay；
2. 在每个 `INPUT` 前插入 `FILTER_STATE`，在每个 `PREDICT` 后插入既有 `ACCEL_SOURCE`；
3. 执行 `deck_motion_estimator_replay`；
4. 要求 production prediction strict equivalence、timing provenance、event ordering 全 PASS；
5. 逐个 INPUT 解析 pre-update state、measurement、UAV velocity 和 update status；
6. 仅对 `kUpdated` 且 pre-state/sample-time/last-accepted UAV velocity 均有效的 update 生成 causal innovation：

```text
dt = t_k - t_pre
uav_delta = 0.5 * (v_uav,pre + v_uav,k) * dt
p_minus = p_pre + Kv_pre * dt + 0.5 * K0_pre * dt^2 - uav_delta
r_k = z_k - p_minus
q_k = 2 r_k / dt^2
```

初始化/重初始化只更新“last accepted UAV velocity”，不产生 innovation source；reject 不更新 last accepted state/velocity。

7. 在既有 full-future INNER cohort 上，使用与 K0 formal source selection 相同的 causal source sample time；选取 `innovation.sample_time <= source.sample_time <= query_time` 的最新 accepted innovation；
8. Ground Truth 仅在 causal source 固定后用于 current acceleration error 与 projection-oracle scoring；
9. 输出 classification。

## 4. Baseline 与 cohort 必须精确复现

```text
combined_s1_control:
  strict replay origins = 622/622
  full-future INNER     = 127
  K0 current RMSE       ≈ 0.39717 m/s²

rigid_body_motion_s1_control:
  strict replay origins = 622/622
  full-future INNER     = 114
  K0 current RMSE       ≈ 0.37237 m/s²
```

实际 scorer 使用上一阶段冻结的更高精度常量做 provenance tolerance，不允许为了新结果修改 cohort 或 K0 baseline。

## 5. Regression tests

新增：

```text
src/aruco_precision_landing_cpp/test/test_deck_motion_position_innovation_acceleration_information.py
```

至少覆盖：

- `FILTER_STATE` parser valid/invalid；
- query insertion 顺序（FILTER_STATE 必须在 INPUT 前）；
- exact UAV-origin compensation 公式；
- reject/reinitialize 不错误生成 innovation；
- causal latest-source selection，不允许 future innovation；
- direction/projection-oracle 数学；
- supported / not-supported / mixed / provenance-failure classification。

加入 `CMakeLists.txt` / CTest。

## 6. 正式命令

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

/usr/bin/python3 scripts/diagnose_deck_motion_position_innovation_acceleration_information.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

该 scorer 对 `SUPPORTED` 返回 0；对可解释的预注册负结论可返回非零，但结果文档必须区分“科学 gate 失败”和“程序/provenance 失败”。

## 7. Stage exit

执行：

```bash
git diff --check
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

然后同步：

```text
README.md
src/aruco_precision_landing_cpp/README.md
docs/reference/SYSTEM_OVERVIEW.md
docs/plans/NEXT_DEVELOPMENT_PLAN.md
docs/guides/OPERATIONS.md
docs/results/DATA_PROVENANCE.md
```

新增正式结果页并提交 clean checkpoint。只有 `POSITION_INNOVATION_ACCELERATION_INFORMATION_SUPPORTED` 才允许下一阶段设计 fixed-architecture dedicated acceleration observer；本阶段不授权任何 production estimator/controller 改动或 dynamic descent/contact。

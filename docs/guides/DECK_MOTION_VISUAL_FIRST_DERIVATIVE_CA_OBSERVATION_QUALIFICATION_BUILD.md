# DeckMotion Visual First-Derivative CA Observation Qualification — Build & Validation

## 1. 目标

实现一个 offline scorer，固定复用历史 `0.20 s` trailing-quadratic visual relative-position derivative，构造 deck velocity并注入 production-equivalent 9-state CA，验证 source quality 与 acceleration material recovery。

本阶段不修改 production estimator/controller，不新增 runtime topic/YAML/parameter。

## 2. 新增文件

预期新增：

```text
scripts/diagnose_deck_motion_visual_first_derivative_ca_observation.py
src/aruco_precision_landing_cpp/test/test_deck_motion_visual_first_derivative_ca_observation.py
docs/results/DECK_MOTION_VISUAL_FIRST_DERIVATIVE_CA_OBSERVATION_QUALIFICATION.md
```

并将 Python regression 接入现有 CTest。

## 3. 复用依赖

优先直接复用：

```text
run_production_replay()
parse_input_records()
load_singer_config()
replay_ca_sources()
compare_ca_to_production()
VelocityObservedCAReplay / replay_velocity_observed_ca_sources()
score_candidate_set()
load_physical_truth()
header_velocity_xy_samples()/interpolate_header_velocity_xy()
```

不得复制 production CA F/Q、Joseph update或readiness LP实现。

## 4. 实现步骤

### 4.1 Visual derivative builder

新增纯 Python helper：

```text
trailing_quadratic_relative_velocity(records, end_index)
```

固定：

```text
window=0.20 s
minimum samples=6
minimum span=0.15 s
```

只遍历 `index <= end_index`，禁止 future sample。

### 4.2 Deck velocity builder

对有有效 derivative 的 current INPUT：

```text
v_deck_visual = v_rel_visual + current_record.uav_velocity_ned_mps[:2]
```

输出 observation map `{input_index: (vN,vE)}`，同时记录 coverage、sample count、fit span、nonfinite/future-use diagnostics。

### 4.3 Source-quality scorer

用 physical deck truth在相同 sample time插值，仅用于 scoring：

- current vector RMSE/P95；
- lag-grid profile与best lag；
- coverage。

不得用 GT修 candidate value。

### 4.4 CA observation replay

调用现有 `replay_velocity_observed_ca_sources()`：

```text
position/UAV input = recorded production INPUT
velocity observations = visual-derived deck velocity
velocity std = 0.10 m/s
```

只对 production accepted status做 velocity update。

### 4.5 Cross-stage provenance

同一 evaluator必须重新生成并核对：

- Python recorded-input CA vs C++ K0；
- ideal V0 candidate与 frozen `RMSE/lag/shared`；
- full-future INNER=`127/114`；
- K0 RMSE/shared。

任一漂移则 classification=`...PROVENANCE_FAILURE`。

## 5. 单元测试

至少覆盖：

1. quadratic derivative对已知常速度/加速度轨迹恢复正确；
2. current sample之后的数据不会参与 fit；
3. 少于6样本返回 unavailable；
4. span `<0.15 s` 返回 unavailable；
5. deck velocity严格等于 relative derivative + current recorded UAV velocity；
6. nonfinite input不能进入 observation；
7. source-quality gate边界值；
8. acceleration material gate边界值；
9. classification supported/source-insufficient/material-insufficient/mixed/provenance-failure；
10. rejected status不新增 velocity update（复用/间接验证 existing replay contract）。

## 6. 正式执行

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

python3 scripts/diagnose_deck_motion_visual_first_derivative_ca_observation.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

不得读取 seed2/3，不得根据输出重跑不同 window/R/Q。

## 7. Promotion gate

两个 episode必须同时：

```text
source coverage >=95%
source RMSE <=0.15 m/s
source P95 <=0.25 m/s
source best lag <=0.15 s
future usage=0

CA availability >=95%
CA RMSE <=0.60*K0
CA best lag <=0.15 s
CA shared >=2*K0
```

否则不支持 runtime shadow design。

## 8. 完整回归与提交

正式 gate 后：

```bash
git diff --check
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

同步：root README、package README、OPERATIONS、SYSTEM_OVERVIEW、DATA_PROVENANCE、docs index、NEXT_DEVELOPMENT_PLAN。全部通过后提交 clean checkpoint。

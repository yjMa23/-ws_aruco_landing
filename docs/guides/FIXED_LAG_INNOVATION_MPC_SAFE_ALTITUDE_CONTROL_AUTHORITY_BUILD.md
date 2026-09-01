# Fixed-Lag Innovation MPC Safe-Altitude Control Authority — Build and Validation

## 1. Scope

本指南实现 [`../reference/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY.md`](../reference/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY.md) 中的 active safe-altitude candidate。

只允许最小改动：复用现有 fixed-lag history/reconstruction、production Relative-MPC 与独立 shadow Relative-MPC 基础设施；不新增 estimator、学习模型、Landing Window guard 或下降能力。

## 2. 成功标准

实现阶段 Gate A 必须全部通过：

```text
default-off identity = PASS
startup interlock rejection = PASS
invalid/stale reconstruction fallback = production MPC
candidate solve/nonfinite/contract failure fallback = production MPC
actual-command acceleration contract = PASS
actual-command increment contract = PASS
Landing Window path remains production estimator only
Ground Truth runtime usage = 0
future horizontal twist runtime usage = 0
full workspace tests PASS
```

只有 Gate A 通过并提交后才允许运行新的 active-controller SITL。

## 3. 文件落点

### 3.1 Node state / integration

修改：

```text
src/aruco_precision_landing_cpp/include/aruco_precision_landing_cpp/px4_aruco_landing_node.hpp
src/aruco_precision_landing_cpp/src/px4_aruco_landing_node.cpp
```

新增一个 bool：

```text
fixed_lag_innovation_mpc_control_authority_enabled_
```

默认 `false`。

复用：

```text
FixedLagInnovationReconstruction
fixed_lag_innovation_shadow_mpc_controller_
```

当 shadow-only 与 active-control 任一开关为 true 时创建独立 candidate solver；不要创建第三个 Relative-MPC solver。

### 3.2 YAML / launch / runner

修改：

```text
src/aruco_precision_landing_cpp/config/px4_aruco_landing.yaml
src/aruco_precision_landing_cpp/launch/px4_aruco_landing.launch.py
scripts/start_sitl.sh
```

新增：

```text
fixed_lag_innovation_mpc_control_authority.enabled: false
--enable-fixed-lag-innovation-mpc-control-authority
```

禁止把 reconstruction constants 暴露为参数。

### 3.3 Tests

扩展或新增：

```text
src/aruco_precision_landing_cpp/test/test_fixed_lag_innovation_mpc_shadow_contract.py
```

必要时新增一个针对 active authority 的 Python source/runner contract test；优先不创建重复测试框架。

## 4. Node startup validation

当 active parameter 为 true，`validate_parameters()` 必须要求：

```text
tracking mode == PREDICTION_INFORMED_REFERENCE_MPC
prediction_informed_reference.shadow_only == false
relative_descent_enabled == false
final_descent_enabled == false
enable_auto_land == false
terminal_contact_stabilization_enabled == false
terminal_contact_stabilization_rehearsal_enabled == false
rendezvous_altitude_m >= 7.0
```

如果不满足，构造节点前即抛出 `invalid_argument`，不得启动后再静默降级。

`fixed_lag_innovation_mpc_shadow.enabled=true` 可以与 active authority 同时存在用于 telemetry，但不得改变 active command selection。

## 5. start_sitl 安全门

runner 新 flag：

```text
--enable-fixed-lag-innovation-mpc-control-authority
```

启用时必须在 `--dry-run` 阶段检查：

```text
--environment marine
--tracking-mode PREDICTION_INFORMED_REFERENCE_MPC
--rendezvous-altitude >= 7.0
relative descent disabled
final descent disabled
terminal active/rehearsal disabled
```

并自动把：

```text
prediction_informed_reference_shadow_only=false
```

保持当前 prediction-informed production reference 所需语义。

输出 dry-run summary：

```text
fixed_lag_innovation_mpc_control_authority_enabled=true|false
```

## 6. Candidate solve / selection 顺序

在现有 Relative-MPC family 非 terminal 分支：

### 6.1 Production solve 不改变

先执行：

```text
production_result = production_controller.solve(production_input)
```

此结果继续用于 debug/provenance，并作为 candidate fallback。

### 6.2 Candidate query

active authority 或 shadow telemetry 需要 candidate 时：

```text
query = fixed_lag_reconstruction.query(now, production v_rel)
```

active candidate 仅当 `query.valid` 时替换 velocity；invalid query 不允许“identity candidate solve 后仍标 active”。

### 6.3 Candidate previous-control

active candidate input 必须：

```text
candidate_input.previous_control_xy = production_input.previous_control_xy
```

也就是实际上一周期已发送的 Relative-MPC acceleration。

不能使用 shadow-only private history `last_fixed_lag_innovation_shadow_control_xy_` 作为 active command contract reference。

### 6.4 Candidate command gate

candidate active 需要：

```text
query.valid
candidate solve success
candidate first control finite
candidate solve time finite
abs(first_control) <= max acceleration + 1e-9
abs(first_control - production_input.previous_control) <= max increment + 1e-9
```

失败时：

```text
selected result = production result
candidate solver reset
```

production result 若成功，正常发送；若 production result 失败，保持已有 rule-based fallback 路径。

### 6.5 Actual last-control update

只有最终实际选择并发送的 MPC result 才能更新：

```text
last_relative_mpc_control_xy_
```

因此下一周期 QP slew reference 与真实 command history 一致。

## 7. Telemetry

保留现有 shadow replay topic，避免破坏 frozen 31-field schema。

active authority 单独新增固定 schema topic：

```text
/landing/fixed_lag_innovation_mpc_control_authority/replay_provenance/control
/landing/fixed_lag_innovation_mpc_control_authority/status
```

推荐 `Float64MultiArray` schema：

```text
0 sequence
1 query_time_s
2 enabled
3 query_valid
4 query_fallback_reason
5 production_vrel_n
6 production_vrel_e
7 reconstruction_n
8 reconstruction_e
9 candidate_vrel_n
10 candidate_vrel_e
11 previous_actual_control_n
12 previous_actual_control_e
13 production_success
14 production_control_n
15 production_control_e
16 candidate_success
17 candidate_status
18 candidate_control_n
19 candidate_control_e
20 candidate_solve_time_ms
21 candidate_contract_valid
22 candidate_active
23 selected_control_n
24 selected_control_e
25 terminal_phase
26 tracking_mode
```

所有字段必须 finite；invalid source 用零值 + explicit validity/reason 表达，不允许 NaN 进入 rosbag telemetry。

## 8. Unit / contract tests

至少覆盖：

1. YAML default false 且只有一个 active authority runtime bool；
2. launch argument default false 且映射到 YAML parameter；
3. runner help / parser / dry-run 输出；
4. runner 拒绝非 Marine、非 `PREDICTION_INFORMED_REFERENCE_MPC`、`rendezvous_altitude<7.0`；
5. runner 拒绝 active authority + relative descent；
6. runner 拒绝 active authority + final descent；
7. runner 拒绝 active authority + terminal contact rehearsal/active；
8. node validation 包含同等 startup interlock；
9. default-off control path 不调用 candidate command selection；
10. active path query invalid 时 production result 被选中；
11. candidate solve failure/nonfinite/contract failure 时 production result 被选中；
12. candidate contract 使用 `production_input.previous_control_xy` 而非 shadow private previous control；
13. Landing Window input construction不引用 fixed-lag query/candidate result；
14. active telemetry topics被 runner record list包含。

## 9. Gate A 命令

实现完成后：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
git diff --check
```

还必须 dry-run：

```bash
./scripts/start_sitl.sh --dry-run \
  --environment marine \
  --scenario combined \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --prediction-reference-lookahead 0.45 \
  --velocity-ff-gain 0.25 \
  --rendezvous-altitude 7.0 \
  --enable-fixed-lag-innovation-mpc-control-authority
```

以及至少一个预期失败 case：

```bash
./scripts/start_sitl.sh --dry-run \
  --environment marine \
  --scenario combined \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --rendezvous-altitude 5.0 \
  --enable-fixed-lag-innovation-mpc-control-authority
```

第二条必须非零退出。

## 10. Clean-commit design SITL

Gate A 通过、文档同步并提交 implementation commit 后，才生成新 evidence。

固定 design matrix：

```text
combined seed1: A0 baseline / A1 active candidate
rigid_body_motion seed1: A0 baseline / A1 active candidate
```

共同参数：

```text
environment=marine
tracking=PREDICTION_INFORMED_REFERENCE_MPC
prediction lookahead=0.45 s
velocity_ff_gain=0.25
relative_mpc velocity weight scale=1.0
max acceleration=1.5
max increment=0.25
use deck acceleration disturbance=true
rendezvous altitude=7.0 m
relative descent=false
final descent=false
NAV_LAND=false
automatic Disarm=false
```

A1 仅额外开启：

```text
fixed_lag_innovation_mpc_control_authority.enabled=true
```

## 11. Gate B 评测

必须使用现有 formal evaluator / frozen semantics，至少得到：

```text
Safety/Planar
formal GT counterfactual readiness longest duration
GT horizontal envelope longest duration
horizontal RMSE/P95
relative-speed RMSE/P95
physical 0.15m/0.15mps envelope fraction
online Landing Window opens + GT false-open
MPC solve mean/P95/max
solver/fallback/nonfinite/deadline count
acceleration saturation / increment violation
runtime GT/future-horizontal-twist usage
```

Gate B：

```text
Safety/Planar PASS
safety/solver regression = 0
formal readiness improves >=1/2 scenarios
no scenario readiness decrease >0.10 s
relative-speed RMSE <= baseline *1.10 in both
and at least one scenario:
  candidate readiness >=1.00 s
  OR improvement >=+0.25 s
```

Gate B FAIL 后立即停止，不运行 seed2/3，也不调 coefficient/threshold。

## 12. Held-out 与后续

只有 Gate B PASS 才允许运行固定 held-out seed2/3；只有 Gate C PASS 才运行 static/rollpitch regression。具体 promotion gate 以已提交计划 `docs/plans/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY.md` 为准。

任何 safe-altitude PASS 都不解锁动态下降/接触。动态下降必须另存、另提交、另验证。

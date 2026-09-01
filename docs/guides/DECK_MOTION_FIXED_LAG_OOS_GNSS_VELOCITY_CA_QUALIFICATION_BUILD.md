# DeckMotion Fixed-Lag/OOS GNSS Velocity CA Qualification 构建与验证

## 1. 范围

本阶段只实现离线 frozen-Bag scorer，用于回答：已经因果 release 的 5 Hz deck GNSS velocity，若按 header/sample time 插入 DeckMotion 9-state CA 历史并重放到当前 visual event，能否恢复 ideal same-sample velocity observation 已证明的 acceleration information headroom。

不修改 production `DeckMotionEstimator`、controller、Landing Window、state machine、YAML 或 ROS topic；不运行新 SITL，不读取 seed2/3。

## 2. 输入

固定 episode：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control
results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

使用：

- formal `deck_motion_estimator_replay` INPUT/status/source provenance；
- estimator `update_input` provenance 中的 `bag_time_s` 与 callback/sample time；
- `/deck/gps/velocity` 的 rosbag release order、header time、ENU velocity；
- frozen controller estimator config；
- Ground Truth 仅用于 candidate 生成后的 source-quality/acceleration scoring。

## 3. 时间与因果语义

对每个 replay `PREDICT`，令当前 causal boundary 为此前最后一个 INPUT 对应的 estimator provenance `bag_time_s`。只允许：

```text
gnss.bag_time_s <= current_input.bag_time_s
```

进入该次 OOS replay。禁止依据 header time提前使用尚未 release 的 GNSS。

GNSS event 的状态更新时间使用其 header/sample time；同 sample time event 顺序固定：

```text
accepted/rejected visual INPUT -> GNSS velocity
```

每个 GNSS record 在单次从头 replay 中最多使用一次。

## 4. OOS CA replay 语义

状态：

```text
x=[p_N,p_E,p_D,v_N,v_E,v_D,a_N,a_E,a_D]
```

CA propagation、Q、position R、initial covariance、status-driven accept/reject 全部复用 production-equivalent Python CA replay。

### 4.1 Visual bookkeeping

OOS replay必须分离：

```text
state_time_s
last_visual_sample_time_s
previous_visual_uav_velocity
```

GNSS event 允许把 `state_time_s` 推进到历史 header time，但不得修改 `last_visual_sample_time_s` 或 `previous_visual_uav_velocity`。

下一 accepted visual update 时：

1. 从当前 `state_time_s` 只传播剩余 deck kinematics 到 visual sample time；
2. UAV-origin displacement 仍按完整相邻 accepted visual interval计算：

```text
dt_visual = t_visual - last_visual_sample_time
Delta p_uav = 0.5*(v_uav_prev + v_uav_now)*dt_visual
p <- p - Delta p_uav
```

3. 再执行原 position Joseph update；
4. 更新 visual bookkeeping。

这样在没有 GNSS event 时必须数值退化为原 K0 replay；插入 velocity event 时只改变历史 posterior，不重复或截断 UAV-origin compensation。

### 4.2 GNSS velocity update

只更新 horizontal velocity：

```text
z=[v_N,v_E]
H[0,3]=1
H[1,4]=1
R=0.10^2 I
```

GNSS time必须满足 `header_time >= state_time`；早于首次初始化的 GNSS跳过。Joseph covariance update，禁止 nonfinite。

## 5. Scorer 实现

新增：

```text
scripts/diagnose_deck_motion_fixed_lag_oos_gnss_velocity_ca.py
src/aruco_precision_landing_cpp/test/test_deck_motion_fixed_lag_oos_gnss_velocity_ca.py
```

并接入 CTest。

每个 `PREDICT` 生成一个 OOS0 source：

1. 截取此前全部 recorded INPUT/status；
2. 截取到 causal boundary 已 release 的 GNSS；
3. 合并为 sample-time event sequence；
4. 从 episode 起点 deterministic replay；
5. 输出当前 acceleration source；
6. 使用现有 `score_candidate_set()` 计算 RMSE、lag profile、current-ZOH shared feasibility。

## 6. 必须先通过的 regression

至少覆盖：

1. GNSS future release不能进入当前 replay；
2. ENU→NED `[North,East]=[y,x]`；
3. equal-time visual-before-velocity ordering；
4. GNSS早于初始化时跳过；
5. GNSS propagation不消费 UAV-origin displacement；
6. 插入 GNSS 后下一 visual仍使用完整 visual-to-visual trapezoid displacement；
7. 无 GNSS时 OOS replay数值退化为普通 CA replay；
8. 每次 replay中同一 GNSS identity最多一次；
9. velocity Joseph update只观测 horizontal v；
10. nonfinite/逆时序 event拒绝；
11. classification；
12. frozen gate边界。

## 7. Frozen provenance gate

必须精确复现：

```text
K0 combined/rigid RMSE = 0.3971665641 / 0.3723672141 m/s²
K0 shared              = 10 / 15
V0 RMSE/lag/shared     = 0.082527282 / 0.15 / 63
                         0.085869357 / 0.15 / 54
G0 RMSE/lag/shared     = 0.1573692953 / 0.25 / 51
                         0.1674547979 / 0.30 / 46
raw GNSS value RMSE    = 0 / 0
```

任何 provenance 漂移都直接输出 `...PROVENANCE_FAILURE`，不得继续解释 candidate。

## 8. Promotion gate

两个 episode 同时满足：

```text
availability >= 95%
future GNSS usage = 0
current acceleration RMSE <= 0.60*K0
best lag <= 0.15 s
current-ZOH shared >= 2*K0 shared
nonfinite/replay failure = 0
```

才冻结：

```text
DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_SUPPORTED_FOR_RUNTIME_SHADOW_DESIGN
```

否则按预注册分类冻结 NOT_SUPPORTED/MIXED/PROVENANCE_FAILURE。不得根据结果调整 `sigma_v`、延迟、历史长度或 event ordering。

## 9. 执行命令

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
source install/setup.bash

python3 src/aruco_precision_landing_cpp/test/test_deck_motion_fixed_lag_oos_gnss_velocity_ca.py

python3 scripts/diagnose_deck_motion_fixed_lag_oos_gnss_velocity_ca.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

阶段收口后执行完整 `colcon build/test/test-result`，同步 README、package README、OPERATIONS、SYSTEM_OVERVIEW、DATA_PROVENANCE、docs index 与 NEXT_DEVELOPMENT_PLAN，再提交 clean checkpoint。

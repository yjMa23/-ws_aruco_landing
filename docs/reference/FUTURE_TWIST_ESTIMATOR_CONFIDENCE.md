# Future Twist estimator-confidence replay

## 1. 问题定义

本阶段原计划只回答一个可证伪问题：

> `DeckMotionEstimator` 自身的 acceleration / angular-acceleration uncertainty，是否能够识别会在 `0.5 s` Future Twist 中造成大尾部误差的 acceleration estimate？

但在读取 estimator covariance 和进行任何 Ground Truth correlation 之前，必须先证明固定 Bag 可以离线等价重放 production estimator。2026-08-15 旧固定 Bag 的首次执行因缺失 timing/event-order provenance 未通过；2026-08-30 新增 mapper checkpoint 与统一 estimator event sequence 后，Marine replay-observable 正式 4×3 已在 `results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07` 冻结，并达到 12/12 strict equivalence PASS。confidence correlation、quintile、tail capture、trusted horizon 与 confidence law 仍未执行。

## 2. 固定数据与因果边界

历史根因分析使用：

```text
results/deck_motion_shadow_planar_marine_refinelm_local7m_20260815
```

replay closure 使用：

```text
results/deck_motion_shadow_replay_order_smoke_20260830
```

覆盖：

```text
static / rollpitch / combined / rigid_body_motion
× seed 1 / 2 / 3
```

12 个 Bag 均可读取。每轮均包含：

```text
/aruco/pose
/aruco/id
/landing/active_marker_id
/landing/state
/landing/deck_motion_shadow/state
/landing/deck_motion_shadow/trajectory
/fmu/out/vehicle_odometry
```

本阶段没有读取 scenario phase、MotionProfile 未来状态或 future Ground Truth 来生成 replay 输入；没有换 seed、删除失败 episode 或修改旧正式 `evaluation.json`。Replay-observable Marine 正式 4×3 使用 `static / rollpitch / combined / rigid_body_motion × seed 1/2/3`，environment=`marine`，generation commit=`a0399b965addcdab7d1e709c20f5cca95ac8a2a9`，generation dirty state=false。

Ground Truth correlation 仍未执行；replay equivalence 阻塞已经关闭，当前唯一下一任务是 frozen `_07` 上的 estimator covariance / confidence validation。

## 3. Replay architecture

新增离线 C++ harness：

```text
deck_motion_estimator_replay
```

它直接链接现有 `aruco_landing_math`，复用 production：

```text
DeckMotionEstimator
VehiclePoseHistory
transform_marker_to_uav_centered_ned()
```

Python `scripts/replay_deck_motion_estimator.py` 只负责：

```text
rosbag2 读取
→ controller_config.yaml snapshot 参数恢复
→ causal event 编排
→ C++ harness stdin
→ production trajectory origin equivalence 评分
→ strict JSON
```

没有 Python clone `DeckMotionEstimator`、`VehiclePoseHistory` 或 coordinate transform。

### 3.1 Production estimator update input

真实 update 仍从 causal Bag 数据恢复：

```text
/aruco/pose.header.stamp
/aruco/pose.pose
/fmu/out/vehicle_odometry
/aruco/id
controller_config.yaml camera extrinsic
```

C++ harness 内部执行：

```text
VehiclePoseHistory::lookup_state(image_sample_time)
→ transform_marker_to_uav_centered_ned(...)
→ DeckMotionEstimator::update(...)
```

`/landing/deck_motion_shadow/state` 的 pose/twist 从未作为 estimator update 输入；`/landing/deck_motion_shadow/trajectory` 的 origin 也只用于 equivalence 评分。

## 4. Accepted sample reconstruction 的实际发现

原计划允许把 shadow state header 的唯一变化视为 estimator accepted sample schedule。固定 Bag 证明这一假设不完整。

原因是：

```text
ArUco ≈ 30 Hz
control/shadow publish = 20 Hz
```

两个 control tick 之间可能有不止一帧 ArUco 被 estimator 连续接受，而 shadow state 只在 control tick 发布“最后一个 accepted sample”。例如 `static_s1` 在第一条 shadow state 前可见：

```text
/aruco/pose sample 26.832 s
/aruco/pose sample 26.864 s
shadow state header    26.864 s
```

production estimator 实际先消费 `26.832 s`，再消费 `26.864 s`；若只 replay state header 的唯一变化，quadratic-fit history 会立即分叉。

因此最终 replay 使用：

1. `/landing/state` 只恢复当时是否处于 production `visual_state`；
2. visual state 中的 causal `/aruco/pose` 全部按原 sample stamp 重放；
3. state header 只用于约束每个 control tick 前“最后 accepted sample”及 trajectory 配对；
4. `/aruco/id` 恢复 update 的 marker ID；`/landing/active_marker_id` 只做 Bag presence/count 核对。

这仍不读取 shadow state pose/twist 作为 estimator 输入。

## 5. Publish-time semantics

production 语义保持：

```text
state.header.stamp
= estimator last accepted sample time

trajectory.header.stamp
= publish now

trajectory time_from_start=0
= estimator 从 sample time propagation 到 publish now 后的 causal origin
```

离线 harness 因此对每个真实 `trajectory.header.stamp` 调用：

```text
DeckMotionEstimator::predict(publish_time)
```

并将 `prediction.points[0]` 与 Bag 中同一个 trajectory origin 比较。

### 5.1 Replay Timing Provenance Contract

本轮在修改代码前冻结以下 replay 契约。目标不是让离线脚本重新推断 production 输入，而是让 production estimator 已经消费的时间量和原子输入可观测，使 offline replay 只做确定性重放。

#### Production causal dataflow

```text
PX4 VehicleOdometry timestamp/timestamp_sample [PX4 boot-time, us]
        ↓
vehicle_odometry_callback() ROS receipt time [ROS/Gazebo simulation time, s]
        ↓
filtered PX4→ROS offset
        ↓
VehiclePoseHistory mapped odometry sample time [ROS time, s]
        ↓
pose / NED velocity history
        ↓
image header sample time [ROS time, s]
        ↓
image-time pose / velocity interpolation
        ↓
relative_deck_pose_ned + image-time uav_velocity_ned
        ↓
DeckMotionEstimator::update(..., marker_id, image_sample_time)
        ↓
shadow estimator state
        ↓
DeckMotionEstimator::predict(trajectory publish ROS time)
        ↓
trajectory origin
```

时间量契约如下：

| quantity | source | domain / unit | monotonic rule | filtering / production math | old Bag | provenance replay |
| --- | --- | --- | --- | --- | --- | --- |
| PX4 sample timestamp | `VehicleOdometry.timestamp_sample`, fallback `timestamp` | PX4 boot time / us | effective sample history must map strictly forward | enters mapped sample time | recorded in `/fmu/out/vehicle_odometry` | consume recorded value only for timing audit |
| PX4 sync timestamp | `VehicleOdometry.timestamp`, fallback sample timestamp | PX4 boot time / us | duplicate rejected; backward timestamp resets mapping/history | offset observation uses this value | recorded | consume recorded value only for timing audit |
| odometry callback receipt | `get_clock()->now()` inside `vehicle_odometry_callback()` | ROS/Gazebo simulation time / s | backward receipt resets mapping/history | **directly enters filtered clock offset** | **not recorded** | record exactly |
| filtered PX4→ROS offset | low-pass clock mapper | ROS minus PX4 / s | follows accepted sync observations; large jump resets history | `offset += gain * error` | not recorded | record effective value for audit; replay need not infer it |
| mapped odometry sample time | `sample_us*1e-6 + filtered_offset` | ROS time / s | `VehiclePoseHistory` accepts strictly increasing finite values | defines pose/velocity interpolation abscissa | **not recorded** | record exactly |
| image sample time | `/aruco/pose.header.stamp` | ROS image sample time / s | ArUco callback rejects repeated/backward stamps | estimator update time and history lookup query | recorded | record again atomically with consumed update input |
| ArUco callback receipt | `get_clock()->now()` inside `aruco_pose_callback()` | ROS/Gazebo simulation time / s | callback execution order defines update-vs-predict causality | does not enter estimator equations, but is required to reproduce event ordering | not atomically recorded with update | record exactly with update input |
| trajectory publish time | shadow trajectory header | ROS/Gazebo simulation time / s | control timer order | `DeckMotionEstimator::predict(now)` | recorded | use directly |

`vehicle_odometry_callback()` receipt time affects result because production computes

```text
observed_offset = callback_ros_receipt_time - px4_sync_timestamp
filtered_offset = filtered_offset + gain * (observed_offset - filtered_offset)
mapped_sample_time = px4_sample_timestamp + filtered_offset
```

`VehiclePoseHistory` then interpolates body orientation and NED velocity at the image sample time. A millisecond change in the mapped odometry abscissae changes that interpolation, which changes both `relative_deck_pose_ned` and `image-time uav_velocity_ned`; these are direct inputs to `DeckMotionEstimator::update()` and therefore can change velocity/acceleration origins even when the estimator's final accepted image sample stamp is identical.

#### Minimum recorded provenance

不新增自定义消息包。固定使用三条只读 shadow diagnostic：

```text
/landing/deck_motion_shadow/replay_provenance/odometry_timing
  std_msgs/msg/Float64MultiArray
  [timing_sequence,
   callback_ros_receipt_time_s,
   px4_sample_timestamp_us,
   px4_sync_timestamp_us,
   mapped_odometry_sample_time_s,
   filtered_px4_to_ros_offset_s,
   history_reset_required,
   vehicle_pose_history_inserted,
   pre_filtered_offset_s,
   pre_last_receipt_time_s,
   pre_last_sync_timestamp_us,
   pre_have_filtered_offset,
   pre_have_last_observation]

/landing/deck_motion_shadow/replay_provenance/update_input
  std_msgs/msg/Float64MultiArray
  [estimator_event_sequence,
   aruco_callback_ros_receipt_time_s,
   image_sample_time_s,
   relative_position_ned_x_m,
   relative_position_ned_y_m,
   relative_position_ned_z_m,
   relative_quaternion_w,
   relative_quaternion_x,
   relative_quaternion_y,
   relative_quaternion_z,
   image_time_uav_velocity_ned_x_mps,
   image_time_uav_velocity_ned_y_mps,
   image_time_uav_velocity_ned_z_mps,
   marker_id]

/landing/deck_motion_shadow/replay_provenance/trajectory_origin
  std_msgs/msg/Float64MultiArray
  [estimator_event_sequence,
   trajectory_publish_time_s,
   production_estimator_sample_time_s]
```

`odometry_timing` 在 mapper update 前保存完整 checkpoint，并记录 production timing callback sequence；这样即使 recorder 开始时 mapper 已有 filter history，offline 也能从首个已录 event 的 pre-state 确定性恢复。`update_input` 只在 production 实际完成一次 `DeckMotionEstimator::update()` 调用后发布，是 estimator 的原子 causal update input。`trajectory_origin` 在 production 调用 PREDICT 的同一 control callback 内发布，并与 `update_input` 共用 `estimator_event_sequence`。

统一 event sequence 是跨 topic causality 的唯一 production-order truth。rosbag receive/write timestamp 仍保留用于 topic pairing 与诊断，但不能再用作 `INPUT/PREDICT` tie-break；2026-08-30 smoke 已观察到两轮各有 2 个 event 的 bag rank 与 production sequence rank 不同。

`/aruco/pose_source` 继续作为 detector/source 诊断记录，但它不是 `DeckMotionEstimator::update()` 的数学输入。`marker_id` 必须记录在原子 update input 中。

三条 diagnostic 只能 publish/record/offline consume：不得订阅回 controller，不得改变 estimator state，不得成为 landing window、下降、触地或 safety gate 输入。Ground Truth 仍只能由 offline evaluator 读取，绝不能用于构造 replay estimator input。

#### Production vs offline replay contract

新的 production-math replay 正式路径固定为：

```text
recorded update_input + trajectory_origin
→ restore unified production estimator_event_sequence
→ same C++ DeckMotionEstimator::update()/predict() in production order
→ compare recorded production origin
```

`odometry_timing` 用于证明 receipt→filtered offset→mapped sample time 的 production provenance 与边界行为可复现；正式 estimator-equivalence 不再通过 rosbag wall receipt 推断 callback ROS time，也不再把统一 `+1/+2/+3 ms` shift 当作 replay 输入。旧的 sensitivity scan 只保留为历史根因证据。

新的 equivalence 比较至少覆盖：sample time、relative position、orientation、linear velocity、linear acceleration、angular velocity、angular acceleration。预注册门保持：

```text
paired origin coverage >= 99%
sample time max abs error <= 1e-6 s

对每一个状态字段：
P95 error <= 1e-6
max error <= 1e-5
```

向量字段使用 Euclidean norm；orientation 使用四元数符号不变的最小旋转角。报告同时给出 RMSE、P95、max、worst origin timestamp / field / scenario。

#### Failure / stop condition

以下任一情况都视为 timing provenance 尚未闭合，并立即停止 confidence/covariance 扩展：

- 新 Bag 缺任一 provenance topic 或字段非有限/长度非法；
- recorded odometry timing 无法按同一 clock-mapper 规则复现 mapped sample time；
- mapper pre-state/history-reset provenance 不一致或 timing sequence 出现 gap；
- estimator event sequence 重复/缺失/gap，或 trajectory provenance 无法唯一匹配 production origin；
- estimator update-input coverage 不足以解释 production trajectory origin；
- strict equivalence 任一冻结门失败；
- production 与 replay 的第一个不同输入仍不可定位。

禁止通过放宽 `1e-6/1e-5` 门、修改 estimator 参数、换 seed 或人为 receipt-time shift 使结果通过。

## 6. Replay equivalence result

预注册门：

```text
paired origin coverage >= 99%
sample time max abs error <= 1e-6 s

linear velocity:
P95 <= 1e-6 m/s, max <= 1e-5 m/s

linear acceleration:
P95 <= 1e-6 m/s², max <= 1e-5 m/s²

angular velocity:
P95 <= 1e-6 rad/s, max <= 1e-5 rad/s

angular acceleration:
P95 <= 1e-6 rad/s², max <= 1e-5 rad/s²
```

默认、未人为校准 callback receipt time 的全矩阵结果：

```text
paired origin coverage                  7464 / 7464 = 100%
sample-time worst episode P95           0 s
sample-time max                          0 s

linear velocity worst episode P95       0.019300 m/s
linear velocity max                      0.031134 m/s

linear acceleration worst episode P95   0.071471 m/s²
linear acceleration max                 0.155767 m/s²

angular velocity worst episode P95      0.002175 rad/s
angular velocity max                     0.002780 rad/s

angular acceleration worst episode P95  0.003104 rad/s²
angular acceleration max                 0.004240 rad/s²
```

因此：

```text
REPLAY EQUIVALENCE = FAIL
```

### 6.1 Episode 结果

| episode | linear v P95 m/s | linear a P95 m/s² | angular v P95 rad/s | angular a P95 rad/s² |
| --- | ---: | ---: | ---: | ---: |
| static_s1 | 0.007827 | 0.033250 | 0.000842 | 0.001179 |
| static_s2 | 0.008769 | 0.027334 | 0.000861 | 0.001277 |
| static_s3 | 0.007238 | 0.024550 | 0.000776 | 0.001067 |
| rollpitch_s1 | 0.009593 | 0.036668 | 0.000990 | 0.001539 |
| rollpitch_s2 | 0.009179 | 0.038832 | 0.000992 | 0.001472 |
| rollpitch_s3 | 0.007375 | 0.027020 | 0.000762 | 0.001084 |
| combined_s1 | 0.017262 | 0.059320 | 0.001847 | 0.002775 |
| combined_s2 | 0.015838 | 0.056539 | 0.001848 | 0.002479 |
| combined_s3 | 0.019300 | 0.071471 | 0.002175 | 0.003104 |
| rigid_body_motion_s1 | 0.015380 | 0.054068 | 0.001736 | 0.002553 |
| rigid_body_motion_s2 | 0.019277 | 0.064140 | 0.002108 | 0.002881 |
| rigid_body_motion_s3 | 0.015564 | 0.058268 | 0.001765 | 0.002627 |

### 6.2 2026-08-30 provenance-complete strict replay closure

旧固定 Bag 的 FAIL 结果保留为缺失 provenance 的历史证据，不被覆盖。新增 mapper checkpoint、`trajectory_origin` 与统一 estimator event sequence 后，正式 replay-observable Marine 4×3 `_07` 已完成 strict `--require-provenance` 冻结：

```text
12/12 Safety Gate PASS
12/12 Planar Board Gate PASS
12/12 timing provenance PASS
12/12 estimator event ordering PASS
12/12 strict estimator equivalence PASS

paired origins = 7464 / 7464 = 100%
mapped sample time matrix worst max error = 0 s
filtered offset matrix worst max error = 0 s
sample time matrix worst max error = 0 s
all six estimator fields matrix worst P95 = 0
```

六项 strict replay 的 matrix worst max 为：relative position `1.1831170202396055e-14 m`、orientation `0`、linear velocity `1.647749061773549e-14 m/s`、linear acceleration `0`、angular velocity `5.416401477237875e-16 rad/s`、angular acceleration `0`。非零 worst max 均位于 `rigid_body_motion_s1`。bag-order disagreement 仅 `static_s2=2` 与 `combined_s3=2`，total=4；production estimator event sequence gap/duplicate 均为 0。

因此：

```text
REPLAY-OBSERVABLE MARINE 4×3 FORMAL DATASET FREEZE = PASS
```

该 PASS 只证明 frozen 数据可以精确恢复 production estimator，不等于 covariance/confidence hypothesis 已通过。

## 7. 历史数据流缺口与最终闭合根因

固定 Bag 中 `/fmu/out/vehicle_odometry` 的 rosbag timestamp 是 recorder 的 wall-clock receipt time，而 production node 在：

```text
vehicle_odometry_callback()
```

内部使用的是：

```text
get_clock()->now()
```

对应 simulation ROS time。然后该值进入 `update_px4_to_ros_time_offset()` 的低通 offset：

```text
observed_offset
= callback_ros_receipt_time
- px4_sync_timestamp

filtered_offset
← filtered_offset + 0.05 * offset_error
```

最终 `VehiclePoseHistory` 的 sample time 和图像时刻插值都依赖这条 filtered offset history。

但是固定 Bag：

```text
没有 /clock
没有 vehicle_odometry_callback() 内部 get_clock()->now() 的逐帧记录
没有最终写入 VehiclePoseHistory 的 mapped odometry sample time
```

因此离线只能通过 trajectory `header.stamp` 与 rosbag wall receipt 的 epoch 差来近似恢复 callback ROS receipt time。trajectory recorder latency 本身存在约毫秒级抖动，无法恢复 node subscription callback 的逐帧精确时刻。

这不是 `float`/JSON serialization 精度问题，而是 production input dataflow 中一个未记录的时间量。后续 provenance smoke 又证明有两个独立根因：

1. recorder 开始时 `Px4RosTimeMapper` 可能已经存在 filtered state / callback prehistory；通过在每个 timing event 中记录 update 前 mapper checkpoint，首个已录 event 可以恢复该状态；
2. 即使 callback ROS time 相同，rosbag 跨 topic receive/write timestamp 也不能代表单线程 executor 的真实 callback 执行顺序。`static_s1` 与 `combined_s1` 都实际观察到 production sequence 中 PREDICT 在 INPUT 前、但 bag write rank 相反的事件；通过 `update_input + trajectory_origin` 共用统一 estimator event sequence 后恢复 production order。

两项修复都只增加 shadow-only replay provenance；`Px4RosTimeMapper` filtering math 与 `DeckMotionEstimator` production math 均未修改。

## 8. Best-effort timing sensitivity check

为了确认剩余误差确实受该缺失时间量主导，在**未读取 covariance、未使用 Ground Truth**的前提下，只对所有 episode 统一施加 odometry ROS receipt-time 常量偏移，扫描：

```text
+1.0 / +1.5 / +2.0 / +2.5 / +3.0 ms
```

全矩阵 worst-episode P95：

| uniform correction | linear v m/s | linear a m/s² | angular v rad/s | angular a rad/s² |
| --- | ---: | ---: | ---: | ---: |
| +1.0 ms | 0.012605 | 0.046176 | 0.001386 | 0.001994 |
| +1.5 ms | 0.009173 | 0.032848 | 0.001013 | 0.001400 |
| +2.0 ms | 0.006022 | 0.020295 | 0.000648 | 0.000889 |
| +2.5 ms | 0.004335 | 0.022957 | 0.000279 | 0.000426 |
| +3.0 ms | 0.006437 | 0.031037 | 0.000583 | 0.000866 |

一个统一毫秒级 shift 能让四类 origin error 同时显著下降，支持“缺失 callback receipt-time history”是当前 replay 分叉主因；但即使选择最有利的 shift，误差仍远高于预注册的 `1e-6` P95 门。

本阶段没有把该 shift 固化成 replay 参数，也没有据此放宽 equivalence tolerance，因为它是从 production output 反推的 nuisance calibration，不能替代真实 causal timing input。

## 9. Covariance source 与停止边界

production 代码已确认 covariance 来源：

```text
translation acceleration covariance
= DeckMotionEstimate.translation_covariance[6:9, 6:9]
```

translation quadratic fit valid 后，`make_estimate()` 会把 `fitted_kinematic_covariance_` 写入 velocity/acceleration block。

rotation angular-acceleration covariance 为：

```text
DeckMotionEstimate.rotation_covariance[6:9, 6:9]
```

正式 replay-observable Marine 4×3 已冻结，但本轮仍 **没有提取、评分或解释这些 covariance**，也没有生成：

```text
uncertainty vs acceleration-error Pearson/Spearman
uncertainty quintile bins
tail capture
static/dynamic confidence comparison
```

因此 translation confidence hypothesis 与 rotation confidence hypothesis 当前都只能标记：

```text
NOT TESTED — formal 4×3 frozen, confidence validation not yet executed
```

不能归类为 Confidence-Supported，也不能归类为 Confidence-Rejected。

## 10. 下一最小实验

当前唯一下一任务是：

> **Estimator covariance / confidence validation on frozen Marine 4×3 dataset**

只从 frozen `_07` strict replay 提取 production estimator covariance。Translation 单独分析 acceleration covariance/uncertainty、acceleration GT error、future position/velocity error，并做 Pearson/Spearman、uncertainty quintiles 与 top-tail capture；Rotation 单独分析 angular-acceleration covariance/uncertainty、angular-acceleration GT error、future normal/yaw/angular-velocity error，并做同样统计。translation 与 rotation 不默认共用 confidence law。

依据固定数据只允许得出 `Confidence-Supported`、`Confidence-Rejected`，或“需要更小的 estimator confidence diagnostic extension”三类结论；随后才冻结 trusted horizon、invalid/stale/low-confidence semantics，以及 production 必用/diagnostic-only future quantities。只有该验证完成后，下一任务才允许是 Predictive Landing Window。本轮不提前执行这些分析，也不进入 prediction-informed reference、动态 touchdown、NMPC 或 RL。

## 11. 安全边界

本阶段保持：

```text
production DeckMotionEstimator math 未修改
Px4RosTimeMapper filtering math 未修改
px4_aruco_landing_node 只增加 shadow-only replay provenance
px4_aruco_landing.yaml 未修改
Planar Board / RefineLM / SUBPIX 未修改
shadow hard gates 未修改
controller / descent / contact / NMPC 未修改
```

Replay-observable Marine 正式 4×3 已生成并冻结；12 轮 descent/contact/penetration/`NAV_LAND`/Disarm/terminal stabilization 均为 0，Safety/Planar Board gate 均 PASS。Ground Truth 没有进入 estimator、replay candidate 或 controller。formal manifest、episode-level replay summary 与 SHA256 evidence 已固定；本轮没有执行 covariance/error scoring、confidence quintile、tail capture、confidence-law tuning 或 Predictive Landing Window。

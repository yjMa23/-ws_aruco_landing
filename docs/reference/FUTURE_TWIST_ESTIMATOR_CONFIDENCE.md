# Future Twist estimator-confidence replay

## 1. 问题定义

本阶段原计划只回答一个可证伪问题：

> `DeckMotionEstimator` 自身的 acceleration / angular-acceleration uncertainty，是否能够识别会在 `0.5 s` Future Twist 中造成大尾部误差的 acceleration estimate？

但在读取 estimator covariance 和进行任何 Ground Truth correlation 之前，必须先证明固定 Bag 可以离线等价重放 production estimator。2026-08-15 旧固定 Bag 的首次执行因缺失 timing/event-order provenance 未通过；2026-08-30 新增 mapper checkpoint 与统一 estimator event sequence 后，Marine replay-observable 正式 4×3 已在 `results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07` 冻结，并达到 12/12 strict equivalence PASS。随后 covariance correlation/quintile/tail capture 与唯一允许的 source/age/channel extension 都已在同一 frozen 数据上完成。最终 Translation=`DIAGNOSTIC_ONLY`，Rotation=`ANGULAR_MOTION_TAIL_ALARM_ONLY`，shared confidence law=`NOT_SUPPORTED`；两个 trusted horizon 仍保持 `NOT_FROZEN`。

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

Ground Truth correlation 已仅作为 offline scoring 执行，未进入 estimator/replay input/controller。confidence regime/channel semantics 已在 frozen `_07` 上闭合，不再继续 estimator confidence 调参或 diagnostic extension；下一授权任务为 Predictive Landing Window，但本阶段尚未实现。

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

正式 replay-observable Marine 4×3 freeze 后，本轮通过 replay-only `COVARIANCE <trajectory_index>` 提取上述两个 block；query 只调用 const `estimate()`，没有修改 production estimator 或 time mapper。正式分析目录为 `results/deck_motion_estimator_confidence_marine_4x3_20260830_07_02`，`7464/7464` production origins 继续 strict-equivalent，12/12 timing provenance 与 event ordering 均 PASS。固定 `0.5 s` future 可评分 `7384` 个 origin，仅 `80` 个因 future Ground Truth 超出 Bag 末端排除；covariance invalid、strict pairing missing 与 GT interpolation failure 均为 0。

正式结论为：

```text
Translation = Diagnostic-Extension-Required
Rotation    = Diagnostic-Extension-Required
```

Translation 的 direct acceleration-error pooled Pearson/Spearman=`0.449/-0.047`、dynamic-only=`0.459/-0.033`；四 scenario Spearman 均接近 0。Q1→Q5 uncertainty median 明显上升，但 direct error median 不升反降，direct P90/P95 Q5 lift=`0.941/1.081`，多数 horizontal future tail 不优于随机 20%。Rotation 的 direct angular-acceleration pooled Pearson/Spearman=`0.252/-0.051`、dynamic-only=`0.424/0.078`；Q5 对 angular-acceleration P90/P95 tail lift=`1.752/2.392`，future angular-velocity=`1.624/2.135`，但 overall rank/Q1→Q5 不单调且 yaw P90/P95 lift=`0.582/0.622`。因此两类 covariance 都不能冻结成统一 landing confidence；rotation 目前更像部分 angular-motion tail alarm，而不是全姿态 confidence。

## 10. Frozen confidence validation 预注册协议

本轮只允许在 frozen `_07` 的 strict replay production event sequence 上增加只读 covariance query。query 读取 `DeckMotionEstimator::estimate()`，不调用 `update()`、不修改 `Px4RosTimeMapper`、不推进 estimator history；同一 estimator state 在 query 前后的 `PREDICT` 必须逐字段保持 strict-equivalent。

Primary uncertainty 在读取结果前固定为：

```text
P_a = translation_covariance[6:9, 6:9]
translation_uncertainty = sqrt(trace(P_a))        [m/s^2]

P_alpha = rotation_covariance[6:9, 6:9]
rotation_uncertainty = sqrt(trace(P_alpha))       [rad/s^2]
```

`sqrt(trace(P))` 表示三轴总体标准差尺度，对正交坐标旋转不依赖某一单轴，避免事后挑选 x/y/z。每个 3×3 block 必须 finite、在数值容差内 symmetric、diagonal 非负且 trace finite/nonnegative；明显非法 covariance 不 clamp，而是记录 episode/index/time 并按 fail-closed diagnostic issue 排除。Ground Truth 只用于 offline scoring，不进入 estimator input、covariance generation、controller 或 confidence candidate。

评分时间语义固定为 production publish time 起 `0.5 s` future。Translation 评分：`||a_est-a_gt||`、future horizontal/vertical position error、future linear-velocity vector/horizontal/vertical error。Rotation 评分：`||alpha_est-alpha_gt||`、future normal error、future yaw error、future angular-velocity vector error。GT interpolation、derivative、quaternion/normal/yaw 与 trajectory origin pairing 必须复用现有 evaluator / causal diagnosis 的正式实现。

统计协议固定为 pooled 12 episodes、dynamic-only pooled、per-scenario、per-episode 四层 Pearson + Spearman（ties 使用 average rank）。uncertainty 方差近零时 correlation 输出 `null/NOT_DEFINED`，禁止加 jitter。按 primary uncertainty 稳定排序后 equal-count 切成 Q1～Q5，并保存实际 threshold；Q5 固定为 top 20% uncertainty。error tail 固定为 P90/P95，capture 与 lift 定义为：

```text
capture = count(error-tail AND uncertainty-Q5) / count(error-tail)
lift = capture / 0.20
```

只允许因 future GT 越界、GT interpolation 不可用、covariance invalid、strict pairing 不存在而排除样本；禁止 warm-up cherry picking、tail trimming、outlier 删除、scenario/seed 替换。

最终 Translation 与 Rotation 独立分类为 `Confidence-Supported`、`Confidence-Rejected` 或 `Diagnostic-Extension-Required`。为避免看完结果后再改变“实质排序”含义，本轮在运行 frozen 数据前固定 `frozen_marine_4x3_v1` 解释门：Supported 要求 direct Spearman pooled `>=0.20`、dynamic-only `>=0.15`、至少 2/3 dynamic scenario `>=0.10`，Q5 direct median 相比 Q1 至少上升 10%（Q1 近零时要求严格上升），direct P90/P95 tail lift 均 `>=1.20`，且至少一半 future targets 同时满足 pooled Spearman `>=0.15`、dynamic-only `>=0.10`、P90 tail lift `>=1.10`。Rejected 要求 direct pooled/dynamic `|Spearman|<0.10`、没有 dynamic scenario 达到 `0.10`、Q1→Q5 不满足 10% 上升、direct P90/P95 lift 均 `<=1.10`，且所有 future targets 同时缺少 `|Spearman|>=0.10` 与 P90 lift `>1.10`。其余混合证据一律归为 Diagnostic-Extension-Required，不为得到 positive result 调门。该门只用于把预注册定性条件落实为 deterministic evidence review，不是 controller threshold。

本数据只严格评分 `0.5 s`，因此除非额外 fixed-data horizon analysis 足以闭合 horizon law，否则 translation/rotation trusted horizon 均保持 `NOT FROZEN`。

### 10.1 实现与验证落点

最小实现为：

```text
deck_motion_estimator_replay: 增加只读 COVARIANCE <trajectory_index>
scripts/analyze_estimator_confidence.py: 复用 replay/evaluator/causal diagnosis 做固定协议统计
confidence_validation.json + confidence_samples.csv + confidence_evidence.sha256
```

验证覆盖 covariance query 不改变 prediction、trace uncertainty、invalid covariance、Pearson、ties-aware Spearman、quintile、P90/P95 tail capture、time/pairing 与 GT future boundary。正式结果完整摘要与 evidence SHA256 见 [`../results/ESTIMATOR_CONFIDENCE_MARINE_4X3_20260830.md`](../results/ESTIMATOR_CONFIDENCE_MARINE_4X3_20260830.md)。

### 10.2 当前唯一下一诊断

### 10.2 Regime/channel extension 正式结论

只读 `REGIME <trajectory_index>` query 暴露 `translation_fit_valid` 与 covariance source；query 前后 production `PREDICT` 继续 strict-equivalent，未调用 `update()`、未推进 estimator/time mapper。正式结果目录为 `results/deck_motion_estimator_confidence_regime_marine_4x3_20260830_07`，最终仍为 `7384` 个合法 future-scored origin，只有 `80` 个 future GT boundary exclusion，covariance invalid、strict pairing missing、regime pairing missing 与 GT interpolation failure 均为 0。

Translation source 分布为 `KALMAN=37`、`QUADRATIC_FIT=7347`，Q5 的 `1476/1476` 样本全部来自 `QUADRATIC_FIT`。因此 pooled Pearson 高并不是 source switching 造成：`QUADRATIC_FIT` 内 direct acceleration Pearson/Spearman=`0.482/-0.045`，P90/P95 lift=`0.946/1.114`；observation-age 与 uncertainty Pearson/Spearman=`-0.0135/-0.00475`，A1～A5 uncertainty median 均约 `13.240 m/s²`，也不支持 staleness proxy。x/y/z secondary axis 均未形成 scenario-stable confidence；z 轴虽有 pooled P90/P95 lift=`1.326/1.568`，但 Spearman 仅 `0.047`。因此 Translation 最终语义冻结为 `DIAGNOSTIC_ONLY`，不再继续最小 extension。

Rotation 继续使用 `sqrt(trace(P_alpha))`。direct angular-acceleration Q5 P90/P95 lift=`1.752/2.392`，future angular-velocity vector=`1.624/2.135`；两个 channel 在三个 dynamic scenario 均通过固定 tail gate，episode 级分别有 `10/12`、`9/12` 同时达到 P90/P95 lift `>=1.1`。normal pooled P90/P95 lift=`1.171/1.378`，只在 2/3 dynamic scenario 通过；yaw pooled P90/P95 lift=`0.582/0.622`，只在 1/3 dynamic scenario 通过，且 pooled Spearman=`-0.111`。三个 rotation per-axis secondary 均未形成稳定 confidence。故 Rotation 冻结为 `ANGULAR_MOTION_TAIL_ALARM_ONLY`：可用于 angular-motion large-error tail alarm 的后续资格分析，但不能称为 calibrated normal/yaw/full-rotation confidence。

最终 shared confidence law=`NOT_SUPPORTED`；translation/rotation trusted horizon 均继续 `NOT_FROZEN`。当前只有 future angular-velocity vector tail alarm 有资格进入后续 horizon analysis；Translation covariance、normal/yaw confidence 与所有 per-axis scalar 均保持 diagnostic-only。confidence 阶段到此关闭，下一授权任务为 Predictive Landing Window。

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

Replay-observable Marine 正式 4×3 已生成并冻结；12 轮 descent/contact/penetration/`NAV_LAND`/Disarm/terminal stabilization 均为 0，Safety/Planar Board gate 均 PASS。Ground Truth 没有进入 estimator、replay candidate 或 controller。formal manifest、episode-level replay summary 与 SHA256 evidence 保持固定；confidence 两轮只增加 offline read-only covariance/regime query 与统计，没有修改 production estimator math、threshold/noise、controller、landing window 或 dynamic touchdown。最终 Translation=`DIAGNOSTIC_ONLY`、Rotation=`ANGULAR_MOTION_TAIL_ALARM_ONLY`、shared confidence law=`NOT_SUPPORTED`，translation/rotation trusted horizon 都保持 `NOT_FROZEN`。confidence semantics 已闭合，Predictive Landing Window 现在成为下一授权任务，但本阶段未执行。

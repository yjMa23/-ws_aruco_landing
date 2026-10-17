# 移动船舶无人机自主降落系统总览

本文档是当前实现与验证边界的唯一事实源。未来工作见[下一步计划](../plans/NEXT_DEVELOPMENT_PLAN.md)，控制与几何推导见[控制理论](LANDING_CONTROL_THEORY.md)。

## 1. 系统目标

系统在 PX4 SITL、Gazebo Harmonic 和 ROS 2 Humble 中完成：

```text
船舶 GNSS 粗引导
→ 移动甲板上方会合
→ ArUco 捕获与视觉接管
→ 甲板状态估计和预测
→ 水平相对跟踪
→ 着陆窗口判断
→ 相对高度下降
→ 终端接触与触地确认
→ 接触后保持或安全恢复
```

默认配置只保持安全高度，不下降、不发送 `NAV_LAND`、不自动 Disarm。

## 2. 软件组成

| 包 | 当前职责 |
| --- | --- |
| `aruco_detector` | 读取图像与相机内参；legacy 保留 frozen 非共面远距 PnP，Marine 使用独立共面 Board IPPE 双解消歧 + 全可见角点 `solvePnPRefineLM`、多/单 Marker deck-center fallback、ID0/1/2/3 MarkerSelector 和逐帧位姿来源诊断。 |
| `aruco_precision_landing_cpp` | PX4 Offboard、GNSS 会合、视觉接管、估计、预测、跟踪、下降、触地检测和接触保持。 |
| `moving_deck_sim` | 生成 legacy 甲板或 marine vessel 刚体运动、deck-center Ground Truth，并提供船舶 GNSS 传感器模型。 |

仓库根目录脚本负责 SITL 编排、单轮/批量实验、离线评测、聚合和论文统计。

## 3. 仿真与传感器

### 3.1 甲板运动

`moving_deck_sim` 支持：

- 静止。
- 水平匀速和 XY 正弦运动。
- 升沉。
- 固定正负 `2°` roll 或 pitch。
- 低频动态 `rollpitch`。
- 同时包含水平运动、升沉和姿态运动的 `combined`。
- 在 `combined` 基础上增加小幅周期 yaw 的 `rigid_body_motion`。

运动控制器支持确定性 reset、固定更新频率和固定随机种子。Ground Truth 发布完整位置、姿态、线速度和角速度，只能供传感器仿真与离线评测使用。

Marine 的独立 `aruco_marine_vessel.sdf` 已切换到 `vrx_wamv_landing`。world 仍名为 `aruco`，保持 ENU、球面坐标和 250 Hz 物理更新；场景包含官方 VRX WAM-V base mesh/PBR visual、VRX `waterlow.dae + WaveVisual + Gerstner shader` 动态 visual-only ocean、独立静态 UAV launch platform，以及 WAM-V 上新增的 `2.4×2.4 m` UAV landing platform。动态海面顶点和 bump-map UV 随 Gazebo simulation time 更新，但没有 collision 或波浪力。legacy `aruco_moving_deck.sdf` 和 `models/moving_deck` 保持独立且仍是默认环境。

marine 中同一 `MotionProfile` 驱动与官方 `wamv/base_link` 对齐的 canonical `vessel_body`，neutral reference 为 world z≈0.2 m；固定 `T_vessel_deck` 使用 `r_VD=[0,0,1.8] m`、`R_V_D=I`，把 raw vessel state 转为 landing deck center，neutral deck center 仍为 z≈2.0 m。`rigid_body_kinematics` 显式加入 `R(ω×r)` lever-arm 线速度，因此 roll/pitch 同时改变 deck orientation 与 deck-center position/velocity。`/simulation/deck/ground_truth_raw` 在 marine 表示 vessel raw state，最终 `/simulation/deck/ground_truth` 仍表示 deck center。

WAM-V / ocean 单模型通过 `gz sdf -k`，完整 marine world 在 `gz sdf -k` 中会触发 sdformat CLI 缺少 `model://` find callback 的已知限制；实际 `gz sim` server smoke 已成功解析 include，加载 `vrx::WaveVisual`、`vrx_wamv_landing` 的 VelocityControl / OdometryPublisher，并正确读取 CWR `amplitude=0.06 m`、`period=4.0 s` 等参数，未出现 missing plugin/mesh/shader/texture。当前全仓构建与测试为 `400 tests, 0 errors, 0 failures, 0 skipped`。

Marine Planar Board 初版 IPPE-only 改造后的 2026-08-11 headless smoke 与 2026-08-13 正式矩阵保留为修复前证据；它们确认 static current-normal 跨 seed 持续失败，并用于后续离线根因诊断。2026-08-15 在保持同一 Board geometry、SUBPIX、候选连续性权重、shadow 参数与 hard gate 不变的前提下，detector 在合法最佳 IPPE 候选之后加入全可见 Board corners 的 `solvePnPRefineLM`，并在 refined pose 非有限、点落到相机后方、deck normal 翻面、超过既有 reprojection gate 或 RMSE 变差时安全回退原 IPPE pose。修复后的 `static seed1` 与 `rollpitch seed1` headless smoke 均完成 GNSS rendezvous、Planar Board 捕获并达到 `WAIT_LANDING_WINDOW`；两轮 Safety/Planar Board gate 均通过，static current-normal 为 `0.176°/0.361° RMSE/P95`，rollpitch 为 `0.149°/0.249°`，且 descent/contact/penetration/`NAV_LAND`/Disarm/nonfinite 均为 0、`touchdown_confirmed=false`、terminal stabilization 未应用。Future Twist/0.5 s 完整 shadow hard gate 仍失败，不属于本次修复验收。当前 shell 的 `DISPLAY` 与 `WAYLAND_DISPLAY` 都为空，所以 ID4/5/6/7 实际 GUI 视觉布置仍标记为 `GUI visual verification pending`。

### 3.2 船舶 GNSS

传感器节点发布：

```text
/deck/gps/fix       sensor_msgs/msg/NavSatFix
/deck/gps/velocity  geometry_msgs/msg/Vector3Stamped
```

支持理想/含噪配置、采样频率、固定延迟、丢包、固定种子和 reset 后确定性复现。速度语义为 world ENU；控制器统一转换到 local NED。

### 3.3 ArUco

检测器发布：

```text
/aruco/pose
/aruco/visible
/aruco/pose_source
/aruco/board_marker_count
/aruco/board_reprojection_rmse_px
/aruco/debug_image
```

四尺度 ID0/1/2/3 Marker 继续使用原有有状态选择，entry threshold、hold hysteresis、border margin、stable challenger 和 missing grace 均未重写。PnP 位姿统一补偿到 `deck_landing_up` 后再进入控制坐标链；失效帧发布 `visible=false / pose_source=NONE`，不复用陈旧 pose。

legacy/default 保留 frozen ID0/4/5/6 非共面板：ID0 为 `0.50 m`，ID4/5/6 为 `0.75 m` 且采用历史 ±45° 倾斜标定，继续走 legacy `noncoplanar` estimator 与 primary-Marker 触发语义。

Marine 不再复制该几何。远距目标为 ID4/5/6/7 四个 `0.50 m` 共面 Marker，中心分别为 `(0.78,0.78,0.002)`、`(0.78,-0.78,0.002)`、`(-0.78,0.78,0.002)`、`(-0.78,-0.78,0.002) m`，全部 `rpy=(0,0,0)`、平贴 `landing_deck`。`>=2` 个有效 Board Marker 时先使用 `solvePnPGeneric(..., SOLVEPNP_IPPE)` 按正深度、deck normal 物理方向、reprojection RMSE 和上一帧视觉连续性消歧，再以已选 IPPE pose 为初值对同一帧全部可见 Board corners 执行 `solvePnPRefineLM`；refined pose 只有重新通过全部物理约束、既有 reprojection hard gate 且 RMSE 不变差时才采用，否则回退原 IPPE。1 个远距 Marker 时用已知 `T_marker_deck` 转回统一 deck center (`FAR_SINGLE`)；0 个远距 Marker 时才回到 ID0/1/2/3 `MarkerSelector` (`NEAR_SINGLE`)。OpenCV IPPE 只在内部把真实 `z=0.002 m` 平面临时平移到 `z=0`，输出再严格恢复到 deck origin。完整理论与根因证据见 [`PLANAR_ARUCO_BOARD.md`](PLANAR_ARUCO_BOARD.md) 和 [`PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md`](PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md)。

## 4. 坐标和时间

统一坐标：

- `camera_optical`：右、下、前。
- `base_link_frd`：前、右、下。
- `local_ned`：北、东、下。
- `deck_landing_up`：x 甲板前、y 甲板左、z 甲板上。
- `vessel_body`：marine WAM-V canonical 船体运动参考系，与官方 `wamv/base_link` 轴语义对齐，neutral world z≈0.2 m。
- `landing_deck`：marine 固定 UAV 着陆平面中心 frame，相对 `vessel_body` z=+1.8 m。
- Gazebo world：ENU。

视觉位姿使用完整刚体链：

```text
T_local_ned_deck_landing_up
= T_local_ned_body_frd
* T_body_frd_camera_optical
* T_camera_optical_marker
* T_marker_deck_landing_up
```

控制器检查 PX4 odometry `pose_frame`，使用 `VehicleLocalPosition.ref_lat/ref_lon/ref_alt` 建立 WGS84/local NED 参考。图像时间与 PX4 时间先映射到统一 ROS 时间域，再从 `VehiclePoseHistory` 插值图像采样时刻的机体位姿，避免把当前姿态错误用于历史图像。

## 5. 引导和视觉接管

GNSS 会合路径会：

- 校验 WGS84 输入、年龄、跳变和速度。
- 将船舶位置转换为 PX4 local NED。
- 限制位置目标变化率和搜索半径。
- 以实时船舶位置为 ArUco 搜索中心。

视觉接管会：

- 校验完整外参、消息 frame、观测顺序和测量跳变。
- 比较 GNSS 与视觉甲板位置一致性。
- 对 GNSS 目标和视觉目标做有限时间线性混合。
- 短时丢帧保持并衰减前馈，长时丢失恢复到 GNSS。

## 6. 状态估计和预测

三维常速度 Kalman Filter 使用视觉采样时间更新甲板位置、速度和协方差，处理：

- 重复或倒退时间。
- 异常时间间隔。
- Mahalanobis 离群点。
- 短时预测和长时重初始化。

主要输出：

```text
/landing/estimated_deck_odometry
/landing/predicted_deck_pose
/landing/vertical_state
/landing/raw_relative_height
/landing/relative_vertical_velocity
```

受限预测器限制预测时域和最大位置偏移。垂直估计独立处理低高度甲板 z、相对高度和相对垂直速度；下视相机 FRD 外参为 `[0, 0, 0.14] m`。

节点还实现独立的甲板 6-DoF shadow 误差状态估计器。当前平移是
`uav_centered_ned` 中的 `deck-uav` 相对位移，线速度/加速度是甲板自身
NED 导数；姿态状态为 `R/ω/α`。输入只使用完成图像时间对齐和 Marker
坐标统一后的 ArUco 甲板中心相对位姿，以及同时刻 PX4 NED 速度用于补偿
无人机观测原点移动；不使用 PX4 绝对位置、甲板 GNSS 或 Ground Truth。

名义平移使用白噪声 jerk 常加速度模型，接受观测的最近 `0.30 s` 滤波
位置另做局部常加速度拟合以发布线导数；姿态创新使用 SO(3) 旋转对数，
预测使用中点角速度积分。误差状态和拟合导数都发布有限、半正定协方差。

Shadow 输出为：

```text
/landing/deck_motion_shadow/state              nav_msgs/msg/Odometry
/landing/deck_motion_shadow/trajectory         trajectory_msgs/msg/MultiDOFJointTrajectory
/landing/deck_motion_shadow/status             std_msgs/msg/String
/landing/deck_motion_shadow/trusted_horizon_s  std_msgs/msg/Float64
```

轨迹在每条消息发布时把无人机原点冻结为 `uav_origin_ned`，以 `0.05 s`
采样到最后视觉样本后的 `1.0 s`；累计外推不超过 `0.5 s` 的区间由独立
可信时域话题标记。非法输入、时间倒退、离群、翻转姿态和长期丢失不会刷新可信
时域。该 shadow 在 `TrajectorySetpoint` 发布后运行，未接入 MPC、生产位置估计、
着陆窗口、下降参考、触地或状态机。

2026-08-30 已完成 replay provenance closure。只读 shadow diagnostic 记录：

```text
odometry_timing:
  production callback sequence
  callback receipt / PX4 sample+sync timestamp
  mapped sample time / filtered offset / history reset+insert
  Px4RosTimeMapper update 前 checkpoint state

update_input:
  unified estimator event sequence
  callback receipt / image sample time
  relative pose / image-time UAV velocity / marker id

trajectory_origin:
  unified estimator event sequence
  trajectory publish time / production estimator sample time
```

`update_input` 与 `trajectory_origin` 使用同一单线程 production event sequence；离线 strict replay 不再用 rosbag 跨 topic write timestamp 决定 `INPUT/PREDICT` 先后。新的 Marine safe-altitude `static_s1 + combined_s1` provenance-complete smoke 已达到 `621/621 + 622/622 = 1243/1243` trajectory origin 配对，timing provenance 分别 `4654/4654`、`4709/4709`，mapped sample time、filtered offset、mapper pre-state/history-reset mismatch、event sequence gap/duplicate 与全部 estimator origin state error 均为 0。两轮 Safety Gate 与 Planar Board Gate 均 PASS；下降、接触、穿透、`NAV_LAND`、自动 Disarm 和 terminal stabilization 均未发生。

## 7. 水平跟踪

### 7.1 默认规则式控制

默认模式使用预测甲板位置、甲板速度前馈、位置反馈和相对速度阻尼。相对速度增益根据估计甲板加速度连续调度，以兼顾匀速与换向场景。

控制器对位置目标、速度前馈、加速度前馈和目标变化率分别限幅。观测变旧时前馈平滑衰减，严重失效时进入恢复路径。

### 7.2 可选相对 MPC

显式选择 `tracking.mode=RELATIVE_MPC` 后启用四状态二维相对 MPC：

- 状态为水平位置误差和相对速度。
- 输出为 `TrajectorySetpoint.acceleration[x,y]` 前馈。
- 固定稀疏 QP 使用 OSQP `v1.0.0` 与 OsqpEigen `v0.11.2`。
- 支持输入、速度和控制增量约束、warm start、求解耗时与状态诊断。

任一输入非法、求解失败、超时或输出非有限时，本周期使用并行维护的完整规则式输出。进入接触敏感终端阶段后主动切换为 `TERMINAL_RULE_BASED_TRACKING`，该切换不是 solver failure。

### 7.3 Prediction-informed reference / MPC

当前还实现两个显式 safe-altitude tracking mode：

```text
PREDICTION_INFORMED_REFERENCE_FF
PREDICTION_INFORMED_REFERENCE_MPC
```

两者都只使用已经冻结的 future horizontal-position prediction。固定 `tau_ref=0.45 s` 的 6-DoF future deck-center candidate 只替换水平 position reference；future horizontal velocity/acceleration 仍未获授权进入 production。prediction missing/stale/invalid 时自动回退已验证的当前-state reference path，既有 position/velocity/acceleration 限幅继续生效。

`PREDICTION_INFORMED_REFERENCE_MPC` 在上述 position reference 上叠加 Relative MPC acceleration layer。当前 formal Marine safe-altitude 最优配置冻结为：

```text
prediction lookahead = 0.45 s
velocity_feedforward_gain = 0.25
relative_mpc.velocity_state_weight_scale = 1.0
relative_mpc.maximum_acceleration_mps2 = 1.5
relative_mpc.maximum_acceleration_increment_mps2 = 0.25
relative_mpc.acceleration_feedforward_scale = 1.0
relative_mpc.use_deck_acceleration_disturbance = true
```

2026-08-31 `static/rollpitch/combined/rigid_body_motion × seed1/2/3` safe-altitude 正式矩阵保持 Safety=`12/12 PASS`；动态 `combined/rigid_body_motion` 的 Planar Gate=`6/6 PASS`、GT false-open gate=`6/6 PASS`。动态六轮 Relative MPC `fallback/non-solved/deadline miss=0`，solve-time P95=`0.216–0.259 ms`。相比先前同模式 `velocity_feedforward_gain=1.0`，combined mean horizontal RMSE `0.273→0.179 m`、relative-speed RMSE `0.399→0.290 m/s`；rigid-body 分别 `0.267→0.170 m`、`0.395→0.292 m/s`。

该改善仍不足以授权动态下降：6 个 dynamic episode 的 online Landing Window 均未打开；按统一冻结脚本仅用 Ground Truth 替换 horizontal error / relative-speed 两个 reject bit、同时保留其余 online 安全 gate 后，各 episode 最长连续满足时间为 `0.30–0.65 s`，仍全部低于冻结的 `1.00 s` dwell。readiness-local 因果链已经排除 memoryless direction governor、current-cycle half-space 和单周期 current-input oracle；sequential oracle replay 则证明正确 current relative velocity 若连续作用 `0.40 s` 可达到 `91.3%` improving。两级完全因果 estimator-history 候选随后给出上下界：C1 单次 accepted KF velocity correction 将 worst-episode relative-velocity P95 `0.3056→0.2835 m/s`，但 command-level mean reduction 仅 `0.002646 m/s`，冻结为 `INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED`；固定 `0.40 s` unit-weight accepted-innovation sum 把 mean reduction 提高到 `0.01087 m/s`、5/5 qualifying episode 为正，却只有 `67.4%` improving、`15.22%` worsening，并使 worst-episode relative-velocity P95 恶化到 `0.3504 m/s` (`1.1467×`)。因此又冻结 `INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED`。随后按预注册 split 仅用 `combined_s1 + rigid_body_motion_s1` 识别 two-bin causal fixed-lag reconstruction，得到 `w_recent=1.08410`、`w_old=-0.24124`、`rank(X)=2`、`κ2=3.153`；四个 held-out seed2-3 episode 上 candidate availability=`100%`、worst relative-velocity P95 `0.2988→0.2211 m/s` (`0.7398×`)，8/8 qualifying events 全部可用，last-0.20 s command replay 为 `76.47%` improving、`0%` worsening、mean one-step true-speed reduction=`0.01027 m/s`，且 4/4 episode mean effect 为正。因此冻结 `FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN`。default-off、MPC-only production shadow 的理论与构建说明随后已冻结：online history 使用 estimator callback `receipt_time_s` 作为 causal event time，固定 `0.40 s` two-bin history 与上述两个系数，仅允许独立 shadow Relative-MPC solve，唯一新运行参数为 `fixed_lag_innovation_mpc_shadow.enabled=false`。implementation-only 阶段已先在同一六个冻结 Bag 上完成 receipt-time compatibility gate：receipt 语义下 diagnostic refit 为 `w_recent=1.05965`、`w_old=-0.23684`、`rank=2`、`κ2=3.157`，但 online/appplied coefficients 继续严格使用原冻结 `1.0841008128249028/-0.24123558180605872`；held-out worst relative-velocity P95 ratio=`0.7424`，`76.47%` improving、`0%` worsening、mean one-step reduction=`0.01027 m/s`、4/4 episode mean effect 为正，solve/command-contract failure=`0/0`，因此 compatibility gate 通过。随后已实现 ROS-free fixed-lag history/reconstruction、与 estimator replay 共 sequence 的 receipt-time history update、独立 shadow Relative-MPC solver/previous-control、固定 31-field numeric replay telemetry、human status topic 与严格 replay evaluator；默认关闭时不创建第二 solver，shadow 输出从不写 production estimator/MPC/setpoint/Landing Window/state machine/safety path。implementation 回归为 `482 tests, 0 errors, 0 failures, 0 skipped`。clean commit `f2fd5f8` 上随后执行了预注册 safe-altitude smoke：`static/rollpitch seed1 × baseline/shadow` 四轮 Safety/Planar 均 PASS、无下降/接触；两份 shadow Bag 的 31-field strict replay 均为 `600/600` candidate exact、shadow first-control max error=`0`、solve/nonfinite/contract failure=`0`，runtime Ground Truth/future-horizontal-twist usage=`0`。但预注册的跨独立闭环 A/B command-value exact-isolation gate 未建立：static/rollpitch 两组 formal window 的 baseline/shadow PX4 setpoint 起始 sim timestamp 分别错开 `1.060 s / 0.332 s`，400-cycle 窗内共同 timestamp 均为 0，按索引比较则 setpoint `400/400` mismatch，且 ±5 cycle 诊断平移仍无法形成 exact same-input pairing。因此按计划冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_CROSS_RUN_COMMAND_ISOLATION_NOT_ESTABLISHED` 并停止 dynamic seed 扩展；这不是 runtime shadow 数值写入 production path 的证据，而是独立 SITL 闭环无法提供无歧义同输入数值对照。随后单独冻结并执行 deterministic same-input isolation：复用两份 shadow Bag 的 `600+600` production input cycle，独立维护 production-only、production+shadow 两条 production solver/previous-control 链，所有 success/status/active-constraint/reset mismatch=`0`，production first-control 与 propagated previous-control max error 均为 `0.0`；在 static index=`200` 注入 shadow-only NaN 后仅 shadow reset 1 次、下一周期恢复，production normal-vs-injected mismatch 仍为 `0`。因此冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS`；fresh 回归为 `483 tests, 0 errors, 0 failures, 0 skipped`。随后从 clean commit `9539a7b` 恢复 dynamic safe-altitude baseline prerequisite 时，`combined_s1_baseline` 通过 Safety/Planar/GT-false-open，但未启用 shadow 的 `rigid_body_motion_s1_baseline` 出现 1 次 Ground-Truth false-open：1.00 s dwell 内最大水平误差=`0.14925 m`、最大水平相对速度=`0.20873 m/s > 0.15 m/s`。按预注册计划立即停止，未运行任何 dynamic shadow 或 seed2-3。冻结 `DYNAMIC_SAFE_ALTITUDE_SHADOW_VALIDATION_BLOCKED_BY_BASELINE_FALSE_OPEN_REPRODUCIBILITY`。baseline false-open reproducibility diagnosis 随后仅用新旧 rigid seed1 frozen Bag 完成：NEW first false-open 前 1.00 s 的 online/GT horizontal-error max=`0.12598/0.14851 m` 均在 `0.15 m` 内，而 online relative-speed max=`0.13525 m/s`、GT max=`0.20873 m/s`；critical dwell 的 relative-velocity direction cosine mean=`0.133`、median=`-0.021`，TargetStateEstimator deck-velocity vector error mean=`0.205 m/s`，PX4 UAV-velocity error mean=`0.0676 m/s`。两轮 estimator 均连续 update、无 reject/reset，NEW observation age 还更低（约 `12 ms` vs OLD `24 ms`）。因此冻结 `ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE`。first WAIT sim phase 另有 `1.12 s` 差异且 NEW 同相位物理轨迹更接近 readiness，这解释触发条件但不改变直接 false-safe 机制。随后完成 frozen fixed-lag Landing Window relative-speed veto offline qualification：NEW first false-open dwell candidate `20/20` available、7 个周期可打断原 speed false-safe，但 augmented replay 随后又出现 1 次 GT horizontal-error false-open；四个 held-out dynamic episode availability 均为 `100%`、speed P95 error worst ratio=`0.8037`，physically-safe cohort direct-veto false-reject 却为 `134/281=47.69%`，因此冻结 `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`。fixed-lag reconstruction 继续只保留在 default-off MPC shadow，不能直接用于 Landing Window safety threshold。随后 multi-channel causal diagnosis 冻结为 `TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR`：NEW rigid velocity false-safe 中 deck/UAV velocity-error median=`0.18695/0.04473 m/s` 且 `100%` 样本 deck error 更大，四个 held-out dynamic episode 的 velocity false-safe 也全部为 `DECK`；position false-safe 则在 NEW rigid 与四个 held-out dynamic episode 中均为 `MIXED`，NEW rigid 最长连续 position false-safe=`3.20 s`，held-out dynamic=`1.20–1.45 s`。position covariance 在 false-safe cohort 的 1/2/3σ coverage=`3.6%/18.8%/45.2%` 且 Spearman(error,sigma)=`0.0525`，不支持直接 uncertainty margin；velocity covariance同样缺少 error-discriminative ordering。随后 split-channel causal safety qualification 得到部分正结果：velocity persistent guard 在 design-only 选择中冻结 `T_v=0.20 s`，六个 held-out episode availability=`100%`、augmented false-open=`0`、true-safe false-veto=`2/1050=0.1905%`、rollpitch GT-valid open retention=`100%`，因此冻结 `LANDING_WINDOW_VELOCITY_PERSISTENT_CAUSAL_GUARD_SUPPORTED_FOR_LATER_SHADOW_DESIGN`。position direct-raw control-cycle guard 失败后，又按独立计划完成 accepted-marker causal max-envelope qualification：固定 `W_env=0.10 s` 后 design 五个 `T_p` 全部命中 frozen horizontal false-open 且 design true-safe false-veto=`0`，按最大 passing rule 选出 diagnostic `T_p=0.30 s`；六个 held-out position candidate availability=`100%`、position true-safe false-veto=`0/1050`，但 position-only hard gate 因 static 仍有 1 次 GT speed false-open而失败。与 frozen velocity `T_v=0.20 s` 组合后，六个 held-out augmented false-open=`0`、GT-valid open retention=`100%`、combined true-safe false-veto=`2/1050=0.1905%`，然而 PRIMARY NEW rigid 后续仍出现 2 次 false-open，分别为 GT horizontal-error `0.18557 m` 与 GT relative-speed `0.19437 m/s` 超限。因此冻结 `LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED`；`T_p=0.30 s` 仅保留为 design diagnostic evidence，不具运行授权。combined residual false-open causal diagnosis 随后冻结 `COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR`：position residual 中 deck/UAV position-error median=`0.10396/0.05018 m`、20/20 样本 deck error 更大，velocity residual 中 deck/UAV velocity-error median=`0.20406/0.03457 m/s`、20/20 deck error 更大；两次 residual 的 candidate availability 均=`100%`、estimator status/timing 均正常，但 unsafe evidence 只有 `30%/10%`，不支持 persistence-dropout 解释。relative-state reconstruction error median仅 `0.00510 m / 0.00309 m/s`，因此 bottleneck 进一步收敛到 upstream TargetStateEstimator state accuracy。当前下一任务改为 TargetStateEstimator state-error causal correction qualification；dynamic shadow 扩展、command authority、dynamic descent/contact 仍未授权。完整结果见 [`READINESS_SEQUENTIAL_ORACLE_COMMAND_HISTORY.md`](../results/READINESS_SEQUENTIAL_ORACLE_COMMAND_HISTORY.md)、[`CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md`](../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_LEAD_REPLAY.md)、[`CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md`](../results/CAUSAL_RELATIVE_VELOCITY_INNOVATION_HISTORY_REPLAY.md)、[`CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md`](../results/CAUSAL_FIXED_LAG_INNOVATION_RECONSTRUCTION_REPLAY.md)、[`FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_VALIDATION.md`](../results/FIXED_LAG_INNOVATION_MPC_SHADOW_SAFE_ALTITUDE_VALIDATION.md)、[`FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md`](../results/FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION.md)、[`FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_QUALIFICATION.md`](../results/FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_QUALIFICATION.md) 与 [`LANDING_WINDOW_MULTI_CHANNEL_FALSE_SAFE_CAUSAL_DIAGNOSIS.md`](../results/LANDING_WINDOW_MULTI_CHANNEL_FALSE_SAFE_CAUSAL_DIAGNOSIS.md) 与 [`LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_QUALIFICATION.md`](../results/LANDING_WINDOW_SPLIT_CHANNEL_CAUSAL_SAFETY_QUALIFICATION.md)。

TargetStateEstimator joint fixed-lag innovation state reconstruction qualification 随后仅使用 frozen Bag 完成。9 个 Bag 的 production CV-KF replay 均达到 status mismatch=`0`、posterior position/velocity max replay error `<=7.78e-15`；position coefficients 只在 `combined_s1 + rigid_body_motion_s1` 上识别，得到 `w_p_recent=0.2412413368420786`、`w_p_old=-0.09532652847865214`、`rank=2`、`condition=3.1613`。四个 held-out seed2-3 episode candidate availability=`100%`，position P95 ratio=`0.808–0.847`、aggregate position RMSE ratio=`0.8111`、mean 4/4 改善，继承 velocity P95 ratio=`0.820–0.886`；PRIMARY/static/rollpitch joint-state replay 也均 GT false-open=`0`，rollpitch GT-valid open retention=`100%`。但 historical held-out true-safe false-reject=`138/285=48.42%`，四轮均 `>25%`；其中 velocity channel 参与 `135` 个、position channel仅 `10` 个。因此冻结 `TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED`。该负结论否定的是 reconstructed joint state 直接进入 Landing Window hard threshold；position innovation reconstruction 的 state-accuracy 正证据保留，但尚未获得 runtime shadow 授权。完整结果见 [`TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION.md`](../results/TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION.md)。

后续 fixed-lag velocity safety-confidence discrimination diagnosis 初始阶段严格只读取 `combined_s1 + rigid_body_motion_s1 + PRIMARY`，并冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT`：`HAZARD_FALSE_SAFE=101`，但 `TRUE_SAFE_RECON_FALSE_REJECT=12 < 20`，因此没有执行 feature scoring。随后按已提交的 cohort-expansion 计划仅新增 `combined_s2 + rigid_body_motion_s2`，继续未读取 `combined_s3 + rigid_s3 + static_s1_shadow + rollpitch_s1_shadow`。expanded cohort 达到 sufficiency gate：hazard=`159`、覆盖 `5/5` episode；true-safe reconstruction false-reject=`24`、覆盖 `4/5` episode。九个预注册 online-only scalar feature 均为 `100%` coverage、5/5 LOEO evaluable，但没有任何 feature 达到 pooled `AUC_sep>=0.80` 与 worst-LOEO `>=0.75`；最佳 `direction_disagreement` 也只有 pooled=`0.7212`、worst-LOEO=`0.6934`。因此正式冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED`：禁止用这九个单特征在同一 diagnosis 数据上继续选 runtime threshold/dwell，也继续禁止 reconstructed velocity 直接进入 Landing Window hard threshold。fixed-lag reconstruction 的 state-accuracy、receipt-time compatibility、same-input shadow isolation 和 sequential command-leverage 正证据仍保留，所以后续只允许在约 `5 m` safe altitude 研究其 Relative-MPC control-state 价值，Landing Window/state machine 保持 production estimator path，dynamic descent/contact 继续锁止。完整结果见 [`FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DISCRIMINATION_DIAGNOSIS.md`](../results/FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DISCRIMINATION_DIAGNOSIS.md) 与 [`FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_COHORT_EXPANSION_DIAGNOSIS.md`](../results/FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_COHORT_EXPANSION_DIAGNOSIS.md)。

fixed-lag Innovation MPC safe-altitude control-authority 已完成 default-off implementation，但尚未获得 active closed-loop 结论。新增唯一运行参数 `fixed_lag_innovation_mpc_control_authority.enabled=false`；启动互锁限定 `marine + PREDICTION_INFORMED_REFERENCE_MPC + rendezvous_altitude_m>=7.0`，并禁止 relative/final descent、terminal contact、`NAV_LAND`。候选继续复用冻结 two-bin reconstruction 和独立 Relative-MPC solver，只替换 candidate MPC 的 current horizontal relative velocity；每周期 production MPC 仍先求解，candidate slew 约束严格相对上一周期实际选中的 acceleration command。reconstruction invalid/stale、candidate solve failure/nonfinite 或 `1.5 m/s²` acceleration / `0.25 m/s²/cycle` increment contract 不满足时，同周期保持 production MPC command。Landing Window 的 horizontal error / relative speed 仍只来自 production `TargetStateEstimator` 与 PX4 UAV state。新增 27-field active-control provenance 和 Ground-Truth-free contract evaluator；static/runtime-free contract `19/19 PASS`，全工作区回归 `491 tests, 0 errors, 0 failures, 0 skipped`。当前状态已继续推进到 clean-commit design A/B。`deb7818` 上 `combined_s1/rigid_body_motion_s1 × baseline/control` 四轮均保持 no descent/contact/NAV_LAND/Disarm；两个 control Bag 的 27-field contract 均为 `600/600` candidate active、contract/selection mismatch=`0`、runtime Ground Truth/future-horizontal-twist usage=`0`，candidate solve P95=`0.257/0.255 ms`。velocity-only candidate 将 combined/rigid horizontal-position RMSE `0.12890→0.11188 m / 0.13252→0.11453 m`，relative-velocity RMSE `0.18154→0.17787 m/s / 0.19077→0.18172 m/s`；formal GT readiness 分别 `0.69989→0.70031 s` 与 `0.50018→0.80029 s`。但 `rigid_body_motion_s1_control` 的 Planar gate 因 `diagnostic_frames_paired=false` FAIL（`1425` 个 diagnostic frame 中 `1` 个 pose-source frame 未配对；其余 planar sub-gates PASS），因此预注册 Design Gate B overall FAIL，冻结 `FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_DESIGN_GATE_REJECTED`，held-out seed2/3 未授权且不得 rerun/tuning rescue。后续只读 diagnosis 已依次冻结 `FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED` 与 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`，因此 fixed-lag current-input control-authority 分支已关闭。完整证据见 [`FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_IMPLEMENTATION.md`](../results/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_IMPLEMENTATION.md) 与 [`FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_DESIGN_AB.md`](../results/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_DESIGN_AB.md)。

## 8. 着陆窗口与相对下降

着陆窗口联合检查：

- Marker 可见性和观测年龄。
- 水平误差和水平相对速度。
- 甲板倾角。
- 状态估计与预测有效性。
- 相对高度。

窗口包含进入/退出迟滞和连续满足时间，并发布拒绝原因。相对下降使用甲板相对高度而不是固定世界高度；高、中、低三段下降速率独立限幅，甲板垂直速度默认作为前馈。

当前还实现了独立的 `PredictiveLandingWindow` shadow-only future veto。它不能比 Reactive Window 更早授权：只有现有 Reactive Window 已完成全部 current-state 阈值和 `1.00 s` 连续满足后，才扫描 production `DeckMotionEstimator` 预测轨迹。frozen replay-observable Marine 4×3 horizon 分析把第一版 production future-normal/tilt trusted horizon 冻结为 `0.70 s`；future vertical velocity=`0.25 s`、future angular velocity=`0.20 s` 继续保留为诊断，不进入第一版窗口。为避免把 P95 prediction accuracy 误当作零误差安全保证，future tilt 使用由 frozen 12-episode normal-error 最大 episode P95 上包络预先定义的线性 guard margin：`0.5°` at `τ=0` 线性增长到 `2.0°` at `τ=0.70 s`，并要求 `predicted_tilt + margin(τ) <= 5°`。prediction missing/stale、trajectory coverage 不足、非法四元数、时间顺序错误或 angular-motion tail alarm 均 fail closed。该结果只发布 shadow decision/provenance，不进入状态机、下降参考或 setpoint。

2026-08-31 的新 Marine `static/rollpitch/combined/rigid_body_motion × seed 1/2/3` production-shadow 复验中 Safety Gate 为 `12/12 PASS`。static 3/3 的 Predictive safe-window retention 均为 `100%`，false-safe=`0`；rollpitch 3/3 false-safe=`0`、unsafe-window rejection=`100%`，safe-window retention 分别约 `11.9% / 18.3% / 14.5%`，true-veto 合计 `528`，unsafe phase 的 Ground Truth lead P95=`0.65 s`。combined 与 rigid_body_motion 共 6 轮 Reactive Window 自身没有形成可评分开窗，拒绝原因集中在 current horizontal error 与 relative horizontal speed，因此该结果不归因为 Predictive Window failure。完整证据见 [`PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md`](../results/PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md)。

窗口短时关闭时暂停下降；严重失效时恢复到更高相对高度。恢复后锁止再次下降，必须重新完成视觉接管或重启任务才能解除。

## 9. 最终下降与触地

最终下降必须显式启用，并要求相对下降已启用且测试高度严格为 `0.50 m`。下降参考分为接近、近接触和安全终端段，最低命令相对高度为 `0.05 m`。

`TouchdownDetector` 联合：

- PX4 land detector。
- 视觉相对高度。
- 垂直相对速度。
- 动态平台水平相对速度。
- 在线视觉甲板平面给出的滑橇间隙证据。

视觉高度不能单独确认触地。候选必须连续满足并带迟滞；候选期间冻结下降参考，确认后进入 `TOUCHDOWN_HOLD` 并锁存。

升沉甲板接触后保持甲板相对高度和相对垂直速度。固定正 `+2° roll/pitch` 还可显式启用终端接触稳定化：

- 甲板法向到有限水平加速度偏置的平滑映射。
- 接触锚点和中心顺应。
- 切向速度阻尼。
- 候选/保持阶段的受限参考预压与向下加速度预压。
- 姿态与角速度安全监视器。

该功能继续使用 PX4 Offboard position setpoint，不发送 attitude setpoint。

## 10. 状态机与恢复

主路径：

```text
INIT
→ WAIT_FOR_PX4
→ OFFBOARD_PRE_STREAM
→ ARM_AND_TAKEOFF
→ WAIT_DECK_GNSS
→ RENDEZVOUS_GNSS
→ ACQUIRE_ARUCO
→ VISUAL_HANDOVER
→ TRACK_TARGET
→ WAIT_LANDING_WINDOW
→ DESCEND
→ FINAL_DESCENT
→ TOUCHDOWN_CANDIDATE_HOLD
→ TOUCHDOWN_HOLD
→ DONE
```

恢复路径包括 `RECOVER_TO_GNSS`、`RECOVER_CLIMB` 和 `ABORT`。终端触地开始后发生恢复视为本轮失败，不能用再次下降覆盖首次失败。

## 11. 实验与结果

实验工具支持单轮、顺序批量、seed 展开、resume、失败分类、轻量/诊断 Bag、参数快照、离线重评测和聚合。

6-DoF shadow 另有专用 evaluator 与冻结的
`static/rollpitch/combined/rigid_body_motion × seed 1/2/3` 顺序运行脚本。
相对方案约 `5 m` 正式矩阵见
[`results/deck_motion_shadow_relative_5m_20260809`](../../results/deck_motion_shadow_relative_5m_20260809/manifest.json)，
实际相对高度 RMSE 为 `5.175–5.346 m`：

- `12/12` 均保持 `DESCEND/contact/penetration/NAV_LAND/Disarm = 0`；时间同步错误、
  Ground Truth 无效样本和非有限输出也均为 `0`。
- 有效覆盖率全部为 `100%`。当前法向 RMSE/P95 范围为
  `0.122°–0.249° / 0.200°–0.403°`，对应门为 `12/12`。
- `0.5 s` 预测水平/垂直位置 P95 为 `0.029–0.142 m / 0.037–0.045 m`，
  法向 P95 为 `0.457°–1.145°`，三项门均为 `12/12`；wrapped yaw 为 `11/12`。
- `0.5 s` 水平速度、垂直速度和角速度 P95 范围为
  `0.081–0.364 m/s`、`0.088–0.124 m/s`、`0.856°/s–2.930°/s`，门通过数分别为
  `6/12`、`2/12`、`3/12`。
- 全部硬门总结果为 `2/12`（static seed1/3）。失败集中在未来 twist，而不是
  约 `5 m` 的当前位姿或未来位置，因此本轮未触发约 `3 m` 像素分辨率对照。
  结果不授权 NMPC、动态姿态下降或真实接触。

Marine Planar Board 的 IPPE-only 修复前正式矩阵保留在
[`results/deck_motion_shadow_planar_marine_local7m_20260813`](../../results/deck_motion_shadow_planar_marine_local7m_20260813/manifest.json)。
固定 `static/rollpitch/combined/rigid_body_motion × seed 1/2/3` 下，安全门为 `12/12`、
Planar Board 门为 `9/12`、完整 shadow 硬门为 `0/12`。失败只集中在 static current normal：
`RMSE=1.186–1.421°`、`P95=2.010–2.455°`。离线 A/B/C 分解、tilt bins 与 PX4 timing
见 [`PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md`](PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md)。

加入 IPPE 后 `solvePnPRefineLM` 的正式复验位于
[`results/deck_motion_shadow_planar_marine_refinelm_local7m_20260815`](../../results/deck_motion_shadow_planar_marine_refinelm_local7m_20260815/manifest.json)。
该目录是新结果，不覆盖 20260813 历史数据；仍使用完全相同的 4 场景 × 3 seed、
`rendezvous_altitude=7.0 m`、safe-altitude runner 和既有 hard gates：

- 安全门 `12/12`；Planar Board 门 `12/12`；完整 shadow 硬门仍为 `0/12`。
- 12 轮都没有进入下降/接触路径，也没有 `NAV_LAND`、Disarm、touchdown confirmation、
  terminal stabilization、时间同步错误或非有限输出。
- static seed1/2/3 current-normal `RMSE/P95` 分别由修复前
  `1.186°/2.010°`、`1.421°/2.455°`、`1.284°/2.303°` 降到
  `0.151°/0.291°`、`0.134°/0.252°`、`0.145°/0.288°`。
- 其余 9 个动态轮次 current-normal RMSE 为 `0.148–0.249°`，P95 为
  `0.247–0.449°`；没有为了 static 改善牺牲动态 Board gate。
- 全矩阵观察到 2/3/4 Marker；14 个单 Marker 帧全部路由到 `FAR_SINGLE`。
- Future Twist/0.5 s 完整 shadow hard gate 仍未通过；本轮没有修改或调参这些通道。

随后基于同一固定 12 Bag 新增 `scripts/analyze_future_twist_causality.py` 做严格 publish-time
`0.5 s` causal diagnosis。重新计算确认 future horizontal/vertical position、normal、yaw
均为 `12/12`，真正阻塞项为 horizontal velocity `0/12`、vertical velocity `5/12`、angular
velocity `3/12`。7333 个可评分 origin 的 observation age median/P95/max 约为
`0.032/0.052/0.128 s`，与三类 future twist error 的相关性均接近 0；误差分解 closure
在数值精度内闭合。全局 horizontal/vertical 的 `h * acceleration estimation error` P95
约为 `0.170/0.070 m/s`，angular-vector 为 `1.340 deg/s`，且与最终误差高度相关；CA model
residual 分别约为 `0.077/0.019 m/s` 与 `0.489 deg/s`。static 中 CV 明显优于 CA，而
combined/rigid-body horizontal 又明显依赖 acceleration，因此全局永久切换 CV 已被固定 Bag
证伪。当前结论是 acceleration estimate 缺少 causal confidence 时会把误差满幅外推到
`0.5 s`；translation 与 rotation 共享 failure mechanism，但 acceleration 分别来自 quadratic
fit 与 SO(3) error-state，不应先假设共享同一参数修复。完整证据见
[`FUTURE_TWIST_CAUSAL_DIAGNOSIS.md`](FUTURE_TWIST_CAUSAL_DIAGNOSIS.md)。本轮未修改 production
estimator，也未运行新的 SITL。

随后对同一固定 12 Bag 实现 production-math offline replay：C++ harness 直接复用
`DeckMotionEstimator`、`VehiclePoseHistory` 与 `transform_marker_to_uav_centered_ned()`，Python 只做
Bag 读取、causal event 编排和 origin equivalence 评分。全部 `7464/7464` trajectory origin
均可配对，sample time 全矩阵精确一致；但 linear velocity/acceleration 的 worst-episode P95
仍为约 `0.0193 m/s / 0.0715 m/s²`，angular velocity/angular acceleration 为约
`0.00217 / 0.00310 rad/s`，未达到预注册 `1e-6` P95 equivalence gate。固定 Bag 还证明
20 Hz shadow state header 不能完整编码 30 Hz estimator update history；补回 visual-state 中间
ArUco 后，剩余分叉主要来自 Bag 未记录 `vehicle_odometry_callback()` 内部 ROS receipt time，
该量进入 PX4→ROS filtered clock offset 和 `VehiclePoseHistory` 插值。统一毫秒级 timing shift
能显著降低四类 replay error，但不能达到冻结门，因此没有合法放宽 tolerance，也没有读取/
解释 covariance 或进行 GT confidence correlation。详见
[`FUTURE_TWIST_ESTIMATOR_CONFIDENCE.md`](FUTURE_TWIST_ESTIMATOR_CONFIDENCE.md)。

为闭合这条数据链，当前实现已增加 shadow-only replay provenance：production 与 replay
共用纯 C++ `Px4RosTimeMapper`，并发布
`/landing/deck_motion_shadow/replay_provenance/odometry_timing`、
`/landing/deck_motion_shadow/replay_provenance/update_input` 与
`/landing/deck_motion_shadow/replay_provenance/trajectory_origin`。这些诊断记录 mapper checkpoint、
实际 estimator update input 与统一 production event sequence，只用于 Bag/offline replay，不进入
controller、landing window 或 estimator 数学。

Replay-observable Marine 正式 4×3 已冻结在
`results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07`，generation commit 为
`a0399b965addcdab7d1e709c20f5cca95ac8a2a9`，generation dirty state=false。12/12 Safety、
Planar Board、timing provenance、estimator event ordering 和 strict equivalence 全部 PASS；
`7464/7464` trajectory origins 配对，matrix worst mapped sample time、filtered offset 和 sample-time
error 均为 0，六项 estimator field 的 matrix worst P95 均为 0。最大非零 strict replay 差值仅为
relative position `1.1831170202396055e-14 m`、linear velocity `1.647749061773549e-14 m/s`、
angular velocity `5.416401477237875e-16 rad/s`，均出现在 `rigid_body_motion_s1`。rosbag write rank
与 production sequence 的 disagreement 仅 `static_s2=2`、`combined_s3=2`，total=4；production
sequence 无 gap/duplicate。Planar diagnostic 四 topic 12/12 严格配对。

因此 Planar Board static 法向与 replay provenance/equivalence 都已完成正式验收。随后只在 frozen `_07` strict replay 上加入 read-only `COVARIANCE <trajectory_index>` 与 `REGIME <trajectory_index>` query，并由 `scripts/analyze_estimator_confidence.py`、`scripts/analyze_estimator_confidence_regimes.py` 复用既有 GT interpolation、derivative、quaternion/normal/yaw 和 production event ordering 完成 confidence validation 与唯一允许的 source/age/channel extension。两轮均保持 `7464/7464` origin strict-equivalent；最终 `7384` 个 origin 可做固定 `0.5 s` future scoring，仅 `80` 个因 future GT 超出 Bag 边界排除，covariance invalid、strict/regime pairing missing、GT interpolation failure 均为 0。

Translation primary uncertainty 继续固定为 `sqrt(trace(translation_covariance[6:9,6:9]))`。source extension 发现 `7347/7384=99.50%` 样本已经使用 `QUADRATIC_FIT`，仅 `37` 个为 `KALMAN`；translation Q5 的 `1476/1476` 样本全部为 `QUADRATIC_FIT`。因此 pooled Pearson=`0.449` 不能归因于 source switching：在 `QUADRATIC_FIT` 内 direct acceleration Pearson/Spearman 仍为 `0.482/-0.045`，P90/P95 tail lift=`0.946/1.114`；`KALMAN` 样本过少且同样没有稳定排序。observation-age 与 uncertainty 的 Pearson/Spearman 仅 `-0.0135/-0.00475`，A1～A5 uncertainty median 均约 `13.240 m/s²`，也不是 staleness proxy。x/y/z secondary axis 均未通过 scenario-stable gate；z 虽有 pooled P90/P95 lift=`1.326/1.568`，但 Spearman 仅 `0.047`。因此 Translation 最终冻结为 `DIAGNOSTIC_ONLY`，不再继续 confidence diagnostic extension。

Rotation primary uncertainty 继续固定为 `sqrt(trace(rotation_covariance[6:9,6:9]))`。Q5 对 direct angular-acceleration P90/P95 tail lift=`1.752/2.392`，对 future angular-velocity vector 为 `1.624/2.135`；两个 channel 在 `rollpitch/combined/rigid_body_motion` 三个 dynamic scenario 均通过预先固定的 tail gate，episode 级分别有 `10/12`、`9/12` 同时达到 P90/P95 lift `>=1.1`。但 rank correlation 仍弱，normal pooled P90 lift 仅 `1.171` 且只在 2/3 dynamic scenario 通过，yaw pooled P90/P95 lift 仅 `0.582/0.622`，只有 1/3 dynamic scenario 通过；三个 rotation per-axis secondary 也都未形成稳定 confidence。因此 Rotation 最终冻结为 `ANGULAR_MOTION_TAIL_ALARM_ONLY`，明确不是 normal/yaw/full-rotation calibrated confidence。translation/rotation shared confidence law=`NOT_SUPPORTED`。confidence semantics 随后用于 quantity-specific horizon freeze：future horizontal position=`0.55 s`、future vertical position=`0.90 s`、future normal/tilt=`0.70 s`；future vertical/angular velocity 仍只作为诊断量。Predictive Landing Window shadow 与 prediction-informed reference/MPC safe-altitude 阶段均已于 2026-08-31 完成正式验证；当前下一授权任务为 dynamic landing readiness closure，dynamic descent/contact 仍未授权。confidence 原始证据见 [`ESTIMATOR_CONFIDENCE_REGIME_MARINE_4X3_20260830.md`](../results/ESTIMATOR_CONFIDENCE_REGIME_MARINE_4X3_20260830.md)。

冻结数据的主要结论：

- smoke：`20/27`，7 个失败均为 `SAFETY_GATE_FAILURE`。
- static/constant02 正式基线：`40/40`。
- 正式消融：`60/60`。
- 关闭组合：`30 NOT_APPLICABLE`，不进入失败分母。
- 正式总体观测成功率：`100/100`，Wilson 95% CI `[0.963, 1.000]`。

完整论文统计和哈希见[论文结果](../results/PAPER_RESULTS.md)与[数据来源](../results/DATA_PROVENANCE.md)。

## 12. 已验证范围

- 静止、`0.2 m/s`、`0.4 m/s` 和 XY 正弦安全高度跟踪。
- 静止、水平匀速和升沉相对下降及真实接触。
- 四状态相对 MPC 的安全高度、下降、接触与规则式回退。
- 固定正 `+2° roll/pitch` 的终端接触稳定化和 10 秒保持。
- 全工作区冻结前基线记录为 `400 tests, 0 errors, 0 failures, 0 skipped`；Predictive Landing Window guard 接入后为 `426 tests`；causal accepted-innovation-history evaluator 接入后为 `471 tests`；two-bin causal fixed-lag evaluator/test 接入后的 fresh 回归为 `472 tests, 0 errors, 0 failures, 0 skipped`。旧非共面 Board 相对 shadow 正式 12 轮的安全隔离为 `12/12`、全性能硬门为 `2/12`。Marine Planar Board RefineLM 正式 4×3 为安全门 `12/12`、Board 门 `12/12`、完整 shadow 硬门 `0/12`。Replay-observable Marine 正式 4×3 `_07` 已完成 12/12 Safety/Planar/timing/event-ordering/strict-equivalence freeze；confidence semantics 已闭合为 Translation=`DIAGNOSTIC_ONLY`、Rotation=`ANGULAR_MOTION_TAIL_ALARM_ONLY`。Predictive Landing Window 新 Marine 4×3 production-shadow Safety=`12/12`，static 3/3 retention=`100%`，rollpitch 3/3 false-safe=`0`、unsafe-window rejection=`100%`。Prediction-informed Relative MPC 最新正式 safe-altitude 4×3 Safety=`12/12`，dynamic GT false-open=`0`，formal GT-counterfactual readiness 最大仅 `0.650 s < 1.00 s`。sequential S1 oracle 在固定 `0.40 s` history 中证明 current relative velocity 具有多周期 causal leverage；C1 single correction 太弱，而 unit-weight `0.40 s` innovation history 又以 `67.4%` improving / `15.22%` worsening 和 `1.1467×` worst-P95 ratio 失败，分别冻结 `INNOVATION_LEAD_RELATIVE_VELOCITY_NOT_SUPPORTED` 与 `INNOVATION_HISTORY_RELATIVE_VELOCITY_NOT_SUPPORTED`。two-bin causal fixed-lag reconstruction 已通过预注册 held-out gate并冻结为 `FIXED_LAG_INNOVATION_RECONSTRUCTION_SUPPORTED_FOR_PRODUCTION_SHADOW_DESIGN`；default-off MPC-only production shadow 理论/构建与 implementation 已完成。receipt-time frozen-bag compatibility、static/rollpitch runtime strict replay 和 deterministic same-input isolation 均已通过；same-input 1200 cycle production A/B first-control/previous-control max error=`0.0`，shadow-only failure 注入不改变 production。same-input 阶段 fresh 回归为 `483 tests, 0 errors, 0 failures, 0 skipped`；baseline false-open diagnosis evaluator 接入后为 `484 tests`，fixed-lag Landing Window veto qualification evaluator 接入后为 `485 tests`，multi-channel false-safe causal diagnosis evaluator 接入后为 `486 tests`，split-channel causal safety qualification evaluator 接入后为 `487 tests`；accepted-marker position-envelope evaluator 接入后为 `488 tests`；combined residual false-open diagnosis evaluator 接入后为 `489 tests`；joint fixed-lag estimator-state reconstruction evaluator 接入后为 `490 tests`；velocity safety-confidence discrimination evaluator 接入后的最新 fresh 回归为 `491 tests, 0 errors, 0 failures, 0 skipped`。dynamic baseline false-open 已收敛为 `ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE`；direct fixed-lag speed-veto 冻结 `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`；multi-channel diagnosis 冻结 `TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR`；split-channel velocity guard 仅获 later-shadow-design evidence，而 position envelope 又因 PRIMARY residual horizontal/speed false-open 冻结 `LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED`。combined residual diagnosis 已冻结 `COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR`；joint estimator-state reconstruction 因 velocity-threshold true-safe false-reject 过高冻结 `NOT_SUPPORTED`；velocity safety-confidence diagnosis 初始因 false-reject design cohort 仅 `12<20` 冻结 `INSUFFICIENT_COHORT`；随后 expanded 5-Bag cohort 达到 `159` hazard / `24` true-safe false-reject，但九个预注册单特征没有任何一个通过 pooled/LOEO separation gate，因此进一步冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED`。cohort-expansion evaluator/test 接入后 fresh 全工作区回归仍为 `491 tests, 0 errors, 0 failures, 0 skipped`；safe-altitude control-authority implementation 与 19 项静态/runtime-free contract 接入后，全工作区仍为 `491 tests, 0 errors, 0 failures, 0 skipped`。clean-commit `combined_s1 + rigid_body_motion_s1` baseline/control design A/B 已完成并因 rigid control Planar diagnostic pairing hard gate 冻结为 REJECTED；随后只读 residual-readiness diagnosis 使用同一 4 个 design Bag，在两个 control Bag 上得到 `122/122` frozen position reconstruction availability、helper provenance/solve/command-contract 全 PASS，但 position increment aggregate mean one-step horizontal-error reduction 仅 `2.4412e-05 m`、material improving fraction=`0%`，因此冻结 `FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED`。residual event 仍以 speed-only 为主（combined `10/13`、rigid `11/13`）；bag-time/query-time regression test 接入后的 fresh 全工作区回归为 `492 tests, 0 errors, 0 failures, 0 skipped`。后续 residual speed-headroom oracle decomposition 在两个 control Bag 共 `122` samples 上进一步冻结 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`：O1/O2/O3 aggregate mean one-step true-speed reduction=`0.0024265/0.0014776/0.0024521 m/s`，material improving=`20.49%/15.57%/25.41%`，O3 binding=`63.93%`；分类 regression test 接入后的 fresh 全工作区回归为 `493 tests, 0 errors, 0 failures, 0 skipped`。因此 fixed-lag current-input control-authority 分支关闭。随后 1 s constrained oracle feasibility 在冻结 `1.5/0.25` acceleration/slew limits 下证明两个 design episode 都存在真实圆约束的充分可达 headroom：combined OUTER/INNER feasible=`306/581 (52.67%)/127/581 (21.86%)`，rigid=`299/581 (51.46%)/114/581 (19.62%)`，冻结 `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS`；LP correctness regression 接入后的 fresh 全工作区回归为 `494 tests, 0 errors, 0 failures, 0 skipped`。minimum-preview diagnosis 随后精确复现 full-future INNER cohort（combined `127`、rigid `114`），`H=1.00 s` recovery 两场景均=`100%`；`H=0` current-GT-acceleration ZOH 已恢复 combined `126/127=99.21%`、rigid `114/114=100%`，因此 `H50=H80=0.00 s`，冻结 `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`；preview semantics/classification regression 接入后的 fresh 全工作区回归为 `495 tests, 0 errors, 0 failures, 0 skipped`。causal-ZOH shared-sequence feasibility 随后精确复现 full-future INNER cohort `127/114` 与 H=0 ZOH-only feasible `126/114`；要求 actual-future 与 current-ZOH 两套 trajectory 共享同一 legal `u[0..19]` 后，combined shared=`83/127=65.35%`、rigid=`75/114=65.79%`，冻结 `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`；shared-LP correctness/classification regression 接入后的 fresh 全工作区回归为 `496 tests, 0 errors, 0 failures, 0 skipped`。shared-sequence preview robustness 随后精确复现 H=0 `83/75` 与 H=1.00 `127/114` provenance；H=0.10 s shared/full-future=`77.17%/78.07%`，H=0.20 s 已达到 combined `126/127=99.21%`、rigid `114/114=100%`，冻结 `SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT`，`SH50=0.00 s`、`SH80=SH90=0.20 s`；preview-robustness regression 接入后的 fresh 全工作区回归为 `497 tests, 0 errors, 0 failures, 0 skipped`。随后 causal runtime `/landing/deck_motion_shadow/trajectory` 的 0.20 s horizontal-acceleration qualification 精确复现 full-future cohort `127/114`，forecast availability=`100%`、future-published usage=`0`、nonfinite=`0`，但 qualifying trajectory 的 0–150 ms acceleration 始终常值；combined/rigid pooled acceleration-vector RMSE=`0.9861/1.0272 m/s²`、P95=`1.3358/1.4089 m/s²`，actual-vs-online shared/full-future 仅 `3/127=2.36% / 1/114=0.88%`，冻结 `ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED`；causal-selection/forecast regression 接入后的 fresh 全工作区回归为 `498 tests, 0 errors, 0 failures, 0 skipped`。固定 0.20 s backward-jerk causal evolution 随后精确复现 full-future cohort `127/114` 与 E0 shared `3/1`，E1 availability=`99.21%/100%`，但 combined/rigid pooled acceleration RMSE 从 E0 `0.9861/1.0272` 恶化到 `1.2141/1.3185 m/s²`，shared/full-future 仅 `5/127=3.94% / 1/114=0.88%`，冻结 `CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED`；causal-history/jerk regression 接入后的 fresh 全工作区回归为 `499 tests, 0 errors, 0 failures, 0 skipped`。随后 DeckMotionEstimator acceleration-source architecture diagnosis 在同一两个 control Bag 上通过 exact production replay：两场景均 `622/622` trajectory origins strict-equivalent、full-future cohort 精确 `127/114`、F0 shared 精确复现 `3/1`，read-only K0 availability 与 fit-valid 均为 `100%`。underlying CA-KF K0 horizontal acceleration RMSE 为 combined `0.39717 m/s²`、rigid `0.37237 m/s²`，仅为 production quadratic-fit F0 `0.96665/1.01012 m/s²` 的 `0.41087×/0.36864×`；current-ZOH shared count 同时从 `3→10`、`1→15`，因此冻结 `QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR`。read-only source accessor/replay query、diagnostic scorer 与 regression 接入后的 fresh 全工作区回归为 `501 tests, 0 errors, 0 failures, 0 skipped`。随后预注册 K0 causal 0.20 s forecast diagnosis 精确复现 `127/114` cohort、current K0 RMSE=`0.39717/0.37237 m/s²` 与 KZ0 shared=`10/15`；KJ1 anchored-jerk availability=`100%`、future usage/nonfinite/anchor mismatch=`0`，但 combined/rigid pooled forecast RMSE 从 KZ0 `0.42540/0.39863` 恶化到 `0.46753/0.43718 m/s²`，ratio=`1.09904/1.09669`，shared/full-future 仅 `17/127=13.39% / 11/114=9.65%`。因此冻结 `KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED`：不允许继续调 K0 history/window/gain/filter/clipping，也不进入 sequence-controller shadow。K0 forecast scorer/regression 接入后的 fresh 全工作区回归为 `502 tests, 0 errors, 0 failures, 0 skipped`。随后 fixed lag-grid temporal diagnosis 在两个场景都冻结 `KF_ACCELERATION_TEMPORAL_LAG_DOMINANT`：K0 zero-lag RMSE=`0.39717/0.37237 m/s²`，到预注册 grid 上界 `0.30 s` 降为 `0.28414/0.26923 m/s²`，ratio=`0.71543/0.72303`，direction cosine median=`0.92434/0.94207`；RMSE 在 grid 内单调下降，因此只能说明存在至少约 `0.30 s` 量级的稳定 lag-dominant 成分，不能把 0.30 s 当精确 delay。temporal-structure scorer/regression 接入后的 fresh 全工作区回归为 `503 tests, 0 errors, 0 failures, 0 skipped`。VA0 velocity-assisted `[v,a]` acceleration observer design 随后在同一两个 control Bag 上冻结 `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED`：availability=`100%/100%`、future/sample/fit mismatch=`0`，但 current acceleration RMSE=`0.41481/0.38789 m/s²`，相对 K0=`1.04442×/1.04167×`，best lag 仍为 `0.30 s`；current-ZOH shared=`11/127=8.66% / 8/114=7.02%`。fitted velocity variance median 约 `0.972 (m/s)^2` 且 observer mean NIS 仅 N=`0.038/0.042`、E=`0.0066/0.0078`；VA0 read-only provenance/scorer/regression 接入后的 fresh 全工作区回归为 `504 tests, 0 errors, 0 failures, 0 skipped`。随后 fitted-velocity measurement semantics diagnosis 冻结 `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`：source availability=`100%/100%`、future usage/invalid variance=`0`，current velocity RMSE=`0.24780/0.24053 m/s`、best lag=`0.15/0.10 s`，均未达到 `0.10 m/s` source-quality 门；同时 reported covariance 确实明显 over-conservative，两场景两轴 2σ coverage=`100%`，MSE/reported-variance ratio N=`0.0556/0.0482`、E=`0.00465/0.00830`。fitted-velocity measurement-semantics scorer/regression 接入后的 fresh 全工作区回归为 `505 tests, 0 errors, 0 failures, 0 skipped`。velocity-source architecture scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `506 tests, 0 errors, 0 failures, 0 skipped`。随后 velocity source architecture diagnosis 在同一两个 control Bag 上通过 exact production replay：两场景 strict replay=`622/622`、full-future INNER cohort=`127/114`、Kv/Fv source availability=`100%`、future usage/invalid variance=`0`，Fv baseline 精确复现。underlying CA-KF velocity Kv current RMSE=`0.19697/0.19519 m/s`、P95=`0.30368/0.30824 m/s`、Kv/Fv=`0.79489/0.81148`、best lag=`0.15/0.15 s`，两场景均未达到预注册 `<=0.75×Fv` 与 `<=0.15 m/s` dominance gate，因此冻结 `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`。manual R-scale、Fv/Kv runtime source switch 与基于现有 DeckMotionEstimator velocity source 的 observer route 全部关闭。position-innovation acceleration information diagnosis 随后继续只读取相同两个 design Bag，并通过 replay-only `FILTER_STATE` query 在 production timing 下重建 accepted position innovation；strict replay=`622/622` exact、full-future INNER=`127/114` exact、innovation availability=`100%`、future usage=`0`、median query age约 `0.028 s`。但 directional-improving=`39.37%/47.37%`，即使每样本使用 GT nonnegative projection oracle，current RMSE/K0 也仅=`0.89088/0.85507`，两场景均未通过预注册 `>=70%` 与 `<=0.70` information gate，因此冻结 `POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED`。current-position-innovation direct correction 路线关闭；position-information scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `507 tests, 0 errors, 0 failures, 0 skipped`。随后 Singer / first-order Gauss-Markov acceleration model diagnosis 仅在相同两个 design Bag 上完成固定共享 `tau=0.25/0.50/1.00/2.00/4.00 s` 的离线 model-class 对照，保持 production accepted measurement sequence、同一 white-jerk driving intensity、measurement/initial covariance 与 UAV-origin compensation。所有 10 个 episode×tau 的 best lag 均仍为 `0.30 s`；combined 最小 current RMSE=`0.35150 m/s²=0.885×K0`，rigid 最小=`0.33857 m/s²=0.909×K0`，current-ZOH shared 最多=`18/127`、`18/114`，未通过预注册 RMSE/lag/shared gate，因此冻结 `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`。历史 harmonic/spectral oracle-frequency upper bound 也已是不支持结论，Singer/harmonic 路线均关闭；Singer scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `508 tests, 0 errors, 0 failures, 0 skipped`。随后 ideal relative-position information upper-bound diagnosis 继续只读同一两个 design Bag，Python recorded-input CA replay 对 C++ K0 的 622 个 source 达到 sample-time max error=`0`、acceleration-vector max error=`1.55e-14/7.23e-15 m/s²`，GT ideal horizontal input coverage=`100%`。O1（ideal value + production R）将 combined/rigid current acceleration RMSE 降到 `0.24767/0.22928 m/s²`、shared 提到 `26/127`、`30/114`，但 best lag 仍 `0.30 s`；O2（ideal value + offline `1e-6 m` horizontal std）best lag=`0.00 s`、shared=`46/127`、`45/114`，却产生 acceleration spikes，RMSE 恶化到 `1.15360/0.48343 m/s²`。因此冻结 `POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT`：当前 measurement value、UAV-origin input consistency 与 CA bandwidth 存在耦合 trade-off，禁止直接缩小 production R。ideal-position scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `509 tests, 0 errors, 0 failures, 0 skipped`。随后 UAV-origin input-consistency upper bound 在同一两个 design Bag 上继续保持 strict replay、Python CA↔C++ K0 与 O1/O2 cross-stage provenance 全 PASS。recorded UAV horizontal velocity 相对 physical oracle RMSE=`0.08271/0.07920 m/s`，accepted-interval origin-displacement RMSE=`2.760/2.629 mm`；ideal UAV velocity 将 displacement mismatch 降到 `0.215/0.103 mm`。但 U0 current acceleration RMSE=`0.37232/0.35111 m/s²`、best lag=`0.30/0.30 s`、shared=`14/16`；U1 ideal-position+ideal-UAV RMSE=`0.21603/0.20034 m/s²`、RMSE/K0=`0.54392/0.53801`、shared=`30/34`，best lag仍 `0.30/0.30 s`；U2 near-exact position trust lag=`0.00/0.05 s`、shared=`58/61`，但 spike使 RMSE=`1.12990/0.41098 m/s²`。因此冻结 `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT`，关闭 origin-only、near-zero-R 和 position-only CA local rescue；UAV-origin scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `510 tests, 0 errors, 0 failures, 0 skipped`。随后 ideal deck-velocity observation information upper bound 在相同两个 design Bag 上保持 cross-stage U1/U2 provenance、GT deck-velocity coverage=`100%`，仅对 production accepted sample 追加同 sample-time 2D deck-velocity Joseph update。V0 使用 recorded position/UAV-origin input 与固定 `σ_v=0.10 m/s`，combined/rigid current acceleration RMSE=`0.08253/0.08587 m/s²`、RMSE/K0=`0.20779/0.23060`、best lag=`0.15/0.15 s`、current-ZOH shared=`63/127`、`54/114`，两场景均通过预注册 material-recovery gate，因此冻结 `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`。该结论证明及时 deck first-derivative information 足以解除主要 acceleration lag，但 Ground Truth 只用于 offline oracle；Fv/Kv 与既有 GNSS velocity 负结论继续有效，production source 仍未切换。velocity-observation scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `511 tests, 0 errors, 0 failures, 0 skipped`。随后 raw deck-GNSS velocity qualification 使用同一两个 clean design Bag，manifest 均为 `gnss_profile=ideal`，raw horizontal velocity value相对 physical GT误差为 `0`、causal availability=`100%`、future receipt usage=`0`；但5 Hz source在 visual INPUT上的 sample-age P95=`0.176 s`。单一 GNSS measurement只允许 update一次时，combined/rigid G0 acceleration RMSE=`0.15737/0.16745 m/s²`、RMSE/K0=`0.39623/0.44970`、shared=`51/127`、`46/114`，best lag仍=`0.25/0.30 s`，因此冻结 `RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT`。这排除了 value quality，瓶颈收敛到5 Hz arrival-time update的 timing/rate；raw-GNSS scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `512 tests, 0 errors, 0 failures, 0 skipped`。随后 causal fixed-lag/OOS DeckMotion CA replay 将截至最近 production-accepted visual event 已 release 的5 Hz GNSS按 header/sample time插回历史，保持完整 visual-to-visual UAV-origin compensation；future release/sample usage、duplicate identity、replay/nonfinite failure均为0。OOS0 combined/rigid current acceleration RMSE=`0.17180/0.16845 m/s²`、RMSE/K0=`0.43256/0.45237`、current-ZOH shared=`48/127`、`46/114`，但 best lag均=`0.30 s`，两场景 material gate均失败，因此冻结 `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED`并关闭当前5 Hz GNSS route。OOS scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `513 tests, 0 errors, 0 failures, 0 skipped`。随后 visual first-derivative evidence coverage audit 冻结 `VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED`；随后固定历史 `0.20 s` trailing-quadratic derivative与 `sigma_v=0.10 m/s` 完成真正的 9-state CA `H_v` qualification。combined/rigid visual deck-velocity coverage=`99.46%/99.47%`、best lag=`0.00/0.00 s`，但 RMSE=`0.15631/0.16588 m/s`、P95=`0.25401/0.27725 m/s`，source-quality均失败；D0 acceleration RMSE=`0.75707/0.80470 m/s²`（`1.906×/2.161×K0`）、best lag=`0.30/0.30 s`、current-ZOH shared=`4/1`，冻结 `VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT`并关闭 simple polynomial visual-derivative route。formal control Bag topic audit确认无 raw image/marker-corner coordinates。项目现有 `--record-camera-debug` 已能录制 raw image/camera_info/debug image；新增 `validate_raw_visual_evidence_capture.py` 固定验证 header 单调性、raw image >=20 Hz、image↔camera_info coverage>=99%、image↔debug coverage>=95%，纯时间/配对 regression=`12/12 PASS`，旧 formal Bag被正确判为 `RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL`。visual first-derivative scorer/regression 与 CTest 接入后的 fresh 全工作区回归为 `514 tests, 0 errors, 0 failures, 0 skipped`；raw-visual contract 最终 full-workspace regression=`515 tests, 0 errors, 0 failures, 0 skipped`，`git diff --check=PASS`。matrix runner 已新增仅用于采集的 `--record-camera-debug` 透传并写入 manifest；`test_deck_motion_shadow.py=51/51 PASS`。随后 combined seed1 从 clean commit `4904237` 正式采集，episode Safety/Planar/GT false-open PASS、raw image=`1426 @30.3037 Hz`、image↔camera_info=`100%`，但 debug image=`694 @14.7887 Hz`、image↔debug=`86.4656%<95%`，因此冻结 `RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED` 并停止，rigid未运行。随后 raw visual evidence semantics audit 只读代码、配置和该 failed combined capture，确认 raw image + camera_info 为 image-space reconstruction 的底层 sensor evidence，detector/Planar Board geometry 与 camera-to-body extrinsic 为 static config，PX4 vehicle odometry 为 sample-time/local-NED runtime state，而 `/aruco/debug_image`、`/aruco/pose`、marker count/reprojection 等均为可从底层输入重算的 derived diagnostics；combined capture 同时保存 `1426` raw images、`1426` camera_info、`4679` vehicle-odometry records，episode detector/controller config 与 repo 一致，因此冻结 `RAW_VISUAL_SENSOR_INPUT_SUFFICIENT_WITHOUT_DEBUG_OUTPUT`。该新结论不改变旧 capture contract 的 FAIL。独立 raw-sensor-input contract 随后已按新脚本/结论命名实现：旧 validator 保持不变，新 validator 只门控 raw image/camera_info、vehicle odometry、config snapshot、clean manifest、Safety/Planar/GT false-open 和 no descent/contact/NAV_LAND/disarm；纯 regression=`13/13 PASS`，全工作区=`516 tests, 0 errors, 0 failures, 0 skipped`。同一 combined Bag 在旧 contract 下继续 `FAIL`（debug pairing=`86.4656%`），在新 contract 下为 `RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`。held-out 随后严格从 clean commit `0c3cad49b38b318d3f434a2c8c1a839f96198a81` 只运行 `rigid_body_motion seed1`：episode success/evaluation/Safety/Planar/GT false-open 全 PASS，raw image=`982 @26.9505 Hz`、camera_info=`979 @26.8947 Hz`、image↔camera_info=`100%`、vehicle_odometry=`3207`，新 contract=`RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`；旧 contract 仍因 debug pairing=`88.0855%<95%` FAIL。runner 顶层因单 episode 未覆盖跨矩阵 marker-count `{2,3,4}` aggregate gate 而 exit 1，该结果保留且未 rerun，不改变 episode/new-contract PASS。design combined + held-out rigid 的 raw sensor/runtime/config prerequisite 因而闭合。下一授权工作是先冻结 image-space multi-frame ArUco corner/pose-twist estimator 的 plan/reference/build，再仅做 offline implementation/qualification；不运行 seed2/3，Landing Window hard threshold、future horizontal twist production use、sequence-controller shadow、dynamic descent/contact仍禁止。

- Raw-image multi-frame Planar Board velocity offline qualification 已冻结 `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED`。design `combined_s1` 重新处理 `1426` raw images，得到 `984` 个合法 multi-board pose；四个预注册 trailing window 的 velocity coverage 均为 `99.80%`、best lag 均为 `0.00 s`，但最优 `W=0.20 s` 的 horizontal velocity RMSE/P95=`0.15154/0.24537 m/s`，未通过 `0.10/0.20 m/s` 冻结 gate。design 失败后 held-out `rigid_body_motion_s1` 未被读取；production detector/estimator/controller 均未修改。
- Joint image-space Planar Board pose/twist offline qualification 随后冻结 `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED`。预注册 `W=0.10/0.15/0.20 s` 在 design `combined_s1` 上 coverage 均=`99.80%`，solver/nonfinite failure=`0`，best lag均=`0.00 s`，reprojection P95=`0.622/0.640/0.712 px`；但 horizontal velocity RMSE/P95 最优仍只有 `0.15157/0.24528 m/s`，与 framewise route 基本相同，因此 velocity accuracy gate 失败。design 失败后 held-out 未访问；production code/config 未修改。
- Joint visual-twist GT-offline error-source decomposition 随后冻结 `JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT`。B0 精确复现 joint `W=0.20 s` 的 `0.15157/0.24528 m/s`；O1 real corners + GT camera motion 为 `0.03959/0.06006 m/s`，O2 ideal corners + recorded PX4 camera motion 为 `0.22198/0.25446 m/s`，O3 ideal corners + GT camera motion 为 `0.03904/0.05723 m/s`。O1/O3 的 best lag 均=`0.10 s=W/2`；O3 因未通过预注册 `RMSE<=0.02/P95<=0.04/best-lag<=0.05` numerical sanity gate，正式四分类未生效，尽管 O1/O2 对 camera-motion contribution 提供强 directional evidence。rigid held-out 未访问，GT 仅用于 offline oracle。
- Constant-twist endpoint-time semantics diagnosis 已冻结 `CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED`。固定 O3 ideal corners + GT camera、`W=0.20 s` 时，joint constant-twist 输出对 current GT velocity 的 RMSE/P95=`0.03904/0.05723 m/s`，对 midpoint `t-0.10 s` 为 `0.01401/0.02218 m/s`，对 exact trailing-window average velocity 仅 `0.001832/0.001541 m/s`；同 cohort 的 causal GT quadratic endpoint fit coverage=`99.80%`、current-velocity RMSE/P95=`0.01322/0.02114 m/s`。因此 O3 `W/2` 偏差已定位为 constant-twist 的 trailing-window average/midpoint 时间语义，且 constant-acceleration endpoint 模型具有充分 model-class headroom。production source 未改变，rigid held-out 未访问。
- Constant-acceleration joint image-space endpoint-velocity offline qualification 随后冻结 `CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED`。design `combined_s1` 的 `W=0.15/0.20 s` 都得到 `980/984=99.59%` coverage、solver/nonfinite failure=`0`、best lag=`0.00 s`，说明 endpoint-time lag 已消失；reprojection P95 仅=`0.61081/0.61964 px`，但 horizontal endpoint-velocity RMSE/P95=`0.17588/0.28717` 与 `0.18045/0.29543 m/s`，均未通过冻结 `0.10/0.20 m/s` gate。按预注册规则 design 未选出 window，`held_out_accessed_for_promotion=false`，rigid held-out 未访问；production code/config 未改变。evaluator/test 接入并同步文档后的 fresh 全工作区回归=`521 tests, 0 errors, 0 failures, 0 skipped`。该结果关闭继续调 CA window/loss/regularization 的路线。
- Runtime camera-motion compensation consistency diagnosis 随后只读取 `combined_s1` 并冻结 `TIMING_NOT_DOMINANT`。固定 `H=0.20 s` 与九点 offset grid `[-0.10,+0.10] s` 后，zero-offset camera horizontal motion-equivalent RMSE=`0.115961 m/s`，最佳 `-0.025 s` 仅降到 `0.112199 m/s`，ratio=`0.967554`，远未通过预注册 `<=0.70` material gate；held-out 未访问。zero-offset body/camera motion-equivalent RMSE=`0.115880/0.115961 m/s`，relative-rotation RMSE均=`0.004385 rad`，说明 short-window horizontal error 已存在于 PX4 body translational-motion path，camera lever-arm/extrinsic propagation几乎未增加该误差，固定 timing offset也不是主因。绝对 position error约 `12 m` 属 local-origin/frame offset，未用于 motion classification。evaluator/test 接入并同步文档后的 fresh 全工作区回归=`522 tests, 0 errors, 0 failures, 0 skipped`。
- VehicleOdometry translational-motion source consistency diagnosis 随后只读取 `combined_s1` 并冻结 `VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION`。P0 position interval-average 在 `984/984` cohort 精确复现 previous body motion RMSE/P95=`0.1158798/0.1983115 m/s`；V0 直接对 mapped `VELOCITY_FRAME_NED` 做固定 `H=0.20 s` piecewise-linear trapezoidal integration，coverage=`100%`、RMSE/P95=`0.0804354/0.1282892 m/s`、V0/P0 RMSE ratio=`0.694128`，全部通过预注册 material gate。`4679/4679` raw odometry 的 pose/velocity frame均为 NED、nonfinite=`0`，`4659` 条 velocity record具有有效 mapped timing；GT 仅在 P0/V0 source 完整生成后评分，rigid held-out 未访问。evaluator/test 接入并同步文档后的 fresh 全工作区回归=`523 tests, 0 errors, 0 failures, 0 skipped`。该结果只授权另行预注册 velocity-assisted camera-motion held-out qualification，不授权 production source switch。
- Velocity-assisted camera-motion qualification 随后仍只读取 `combined_s1` design 并冻结 `VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED`。固定 `H=0.20 s` motion layer 的 production baseline精确复现 RMSE=`0.1159612 m/s`，assisted historical translation在 `984/984` origins上达到 RMSE/P95=`0.0814194/0.1304948 m/s`、ratio=`0.702126`、coverage=`100%`，motion gate全 PASS；但 frozen CA `W=0.15/0.20 s` 的 endpoint velocity RMSE/P95仍为 `0.167836/0.283222` 与 `0.172543/0.291003 m/s`，两窗 accuracy gate均 FAIL，尽管 coverage=`99.59%`、best lag=`0`、reprojection P95约 `0.611/0.619 px`。因此 `selected_window_s=null`、rigid held-out未访问，production source未切换。evaluator/test 接入并同步文档后的 fresh 全工作区回归=`524 tests, 0 errors, 0 failures, 0 skipped`。
- Velocity-assisted CA endpoint residual oracle decomposition 随后按 plan/reference/build checkpoint `b14dc3e` 只读取相同 `combined_s1`，并冻结 `VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT`。B0 `980/984` candidates 精确复现 endpoint RMSE/P95=`0.167836/0.283222 m/s`；common cohort=`980/980`、GT support missing=`0`。A1 只替换 physical GT camera attitude/history 后 RMSE/P95=`0.086700/0.147286 m/s`、best lag=`0`、reprojection P95=`0.613 px`，全部 source-quality gate PASS；I1 ideal corners 仍=`0.166608/0.281383 m/s`、FAIL；P1 GT pose initialization 仅 `512/980` solve且 RMSE=`2.694 m/s`、FAIL；S0 full physical sanity=`0.013176/0.021097 m/s`、PASS，排除了 CA solver/model residual 为主因。rigid held-out未访问，GT仍仅作 offline oracle，production camera attitude/source、estimator、Landing Window 与控制器均未改变；fresh 全工作区回归=`525 tests, 0 errors, 0 failures, 0 skipped`。
- VehicleOdometry angular-rate-assisted camera-attitude-history qualification 随后按 plan/reference/build checkpoint `45dfdda` 仍只读取 `combined_s1`，并冻结 `VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED`。R0 以 production current body/camera attitude 为精确 endpoint anchor，仅用 causal mapped `VehicleOdometry.angular_velocity`（body-FRD）按固定 `W=0.15 s` 右乘 SO(3) midpoint rule 反向重建历史姿态；`980/980` origins 可用、support failure=`0`、nonfinite=`0`、current-anchor mismatch=`0 rad`。但 production P0 pooled/oldest relative-rotation RMSE=`0.0020593/0.0029826 rad`，R0 反而为 `0.0025310/0.0036602 rad`，R0/P0 ratio=`1.2291/1.2272`，P95 也从 `0.0039100/0.0047981 rad` 恶化到 `0.0049655/0.0059560 rad`；因此三个 material source-quality gate 全 FAIL。P0 CA 仍精确复现 endpoint RMSE/P95=`0.167836/0.283222 m/s`，按预注册规则 source gate 失败后 R0 CA 未运行、rigid held-out 未访问。该结果排除“直接积分现有 PX4 body angular rate即可恢复 A1”的路线，不授权 gain/bias/timing/horizon 调参或 production source switch；下一因果问题收敛到 current absolute attitude anchor、历史 relative attitude 与二者 interaction 的 oracle 分解。实现与文档同步后的 fresh 全工作区回归=`526 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`VEHICLE_ODOMETRY_ANGULAR_RATE_ASSISTED_CAMERA_ATTITUDE_HISTORY_QUALIFICATION.md`](../results/VEHICLE_ODOMETRY_ANGULAR_RATE_ASSISTED_CAMERA_ATTITUDE_HISTORY_QUALIFICATION.md)。
- Velocity-assisted CA attitude anchor/history oracle decomposition 随后按 plan/reference/build checkpoint `3a2ff98` 仍只读取 `combined_s1`，冻结 `VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT`。共同 cohort=`980/980`，所有 branch construction invariant 与 GT support gate PASS。`H1` 保持 production current camera-attitude anchor，只替换 GT historical relative rotation，endpoint RMSE/P95 从 B0 `0.167836/0.283222 m/s` 降到 `0.087603/0.146596 m/s`，best lag=`0`、reprojection P95=`0.61313 px`，全部 frozen source-quality gate PASS；互补的 `C1` 只纠正 current absolute attitude、完整保留 production relative history，仍为 `0.167769/0.285369 m/s`、FAIL。A1 full GT positive control 精确复现 `0.086700/0.147286 m/s`、PASS。因此 material camera-attitude mechanism 已定位为 trailing-window **historical relative attitude**，而不是 current absolute anchor。结合前一 angular-rate candidate 的负结果，下一步只允许先审计/预注册其他 already-recorded causal rotational source/timing；不得回头调 angular-rate gain/bias/timing/horizon。rigid held-out未访问、production未改。targeted regression=`15/15 PASS`；同步文档后的 fresh 全工作区回归=`527 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_DECOMPOSITION.md`](../results/VELOCITY_ASSISTED_CA_ATTITUDE_ANCHOR_HISTORY_ORACLE_DECOMPOSITION.md)。
- Runtime historical-relative-attitude source inventory audit 随后按 plan/reference/build checkpoint `95d33bf` 只读取相同 `combined_s1`，冻结 `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED`。当前 `start_sitl.sh` recorder rotational contract 只包含 `/fmu/out/vehicle_odometry`；frozen Bag 共 `115` topics，实际 rotational discovery 同样只发现该 topic，`VehicleAttitude`、`VehicleAngularVelocity`、`SensorCombined` 均未录制。VehicleOdometry 自身 `4679` records 的 sample timestamp coverage=`100%`、monotonic violation=`0`、P50/P95 period=`8/16 ms`、约 `125 Hz`、nonfinite quaternion/rate=`0/0`，但它属于已评估 source family，不计 alternate candidate。因此现有 Bag 上没有可继续 qualification 的独立 historical-relative-attitude source；下一步必须先扩展**只读录制合同**并重新生成 safe-altitude design capture，而不能继续在同一数据上挖掘或调已失败 angular-rate route。GT/held-out均未访问，production未改。targeted regression=`20/20 PASS`；同步文档后的 fresh 全工作区回归=`528 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_INVENTORY_AUDIT.md`](../results/RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_INVENTORY_AUDIT.md)。
- Runtime attitude-source recording contract 已完成 recorder-only implementation：`scripts/start_sitl.sh` static rosbag topic list 新增 `/fmu/out/vehicle_attitude` 与 `/fmu/out/sensor_combined`，原 `/fmu/out/vehicle_odometry` 和 camera-debug/raw-sensor topics保持不变；未新增任何 production `VehicleAttitude`/`SensorCombined` subscription、参数或 control data flow。`VehicleAngularVelocity` 因当前本机 PX4 DDS export config 为 commented，不进入本 capture mandatory contract。targeted contract regression=`8/8 PASS`，预注册 `combined seed1` dry-run只生成 marine safe-altitude PIRMPC + camera-debug 命令且无 fixed-lag authority/descent/contact flag；fresh 全工作区回归=`529 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。正式 clean-commit capture 已随后从 commit `b4925f15bad82f5a3b5e2c5e2316deaeff08339c` 生成 `results/runtime_attitude_source_capture_20260902/combined_s1`，manifest `git_dirty=false`。episode success/evaluation/Safety/Planar/GT-false-open 全 PASS，raw sensor-input contract PASS；raw image=`1430 @30.3037 Hz`、camera_info pairing=`100%`、no descent/contact/NAV_LAND/Disarm。新 `VehicleAttitude`=`2346 @50 Hz`，timestamp/quaternion coverage=`100%`、monotonic violation=`0`、reset counter=`{1:2346}`；`SensorCombined`=`11731 @250 Hz`、gyro clipping=`0/11731`。inventory evaluator 已返回 `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION`，因此 recorder/capture blocker 已闭合。runner 顶层仅因单 episode marker-count diversity `{2,4}` 未覆盖矩阵级 `{2,3,4}` 返回 1，episode hard gates 不受影响且未重跑。结果/文档同步后的 fresh 全工作区回归=`529 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。见 [`RUNTIME_ATTITUDE_SOURCE_DESIGN_CAPTURE.md`](../results/RUNTIME_ATTITUDE_SOURCE_DESIGN_CAPTURE.md)。
- VehicleAttitude historical-relative-attitude design qualification 随后按 plan/reference/build checkpoint `da306c3` 只读取该新 `combined_s1`，冻结 `VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。`VehicleAttitude.timestamp_sample` 仅用 latest-prior odometry timing anchor + PX4 microsecond delta 做 causal time mapping，`2346` raw records 中 `2310` 条落在 timing support内；P0/V1 runtime windows=`981/981`、coverage=`100%`、reset crossing/support failure=`0/0`、current-anchor mismatch=`0`，non-attitude/PnP-init mutation=`0`。但 physical historical-relative-rotation pooled RMSE仅 `0.00208260 -> 0.00208095 rad`（V1/P0=`0.999207`），oldest-frame `0.00301347 -> 0.00301176 rad`（`0.999433`），虽 P95微弱非劣但两个 `<=0.75×` material gate均 FAIL。因此 V1 CA 按规则未运行，rigid held-out未访问，`SensorCombined`未作为同阶段 rescue branch；直接 VehicleAttitude message route关闭。下一方向只允许另行预注册已录制 `SensorCombined.gyro_rad` high-rate relative-attitude source qualification。targeted regression=`21/21 PASS`；结果/文档同步后的 fresh 全工作区回归=`530 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_CA_DESIGN_QUALIFICATION.md`](../results/VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_CA_DESIGN_QUALIFICATION.md)。
- SensorCombined gyro historical-relative-attitude source qualification 随后按 plan/reference/build checkpoint `31ef83f` 仍只读取同一新 `combined_s1`，冻结 `SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH`。raw `SensorCombined`=`11731`，timestamp/finite gyro coverage=`100%`、gyro clipping=`0`、calibration count恒为 `1`、`gyro_integral_dt=4 ms`；映射后的 gyro endpoint period P50/P95=`4.000/4.110 ms`、max=`8 ms`。但 frozen latest-prior odometry-timing mapping 后，P0 `W=0.15 s` windows=`981` 中 G1 accepted=`0`、support-gap rejected=`981`、coverage=`0%`。因此 provenance gate 在任何 physical GT score 与 CA solve 前早停；这不是 gyro value accuracy 负结论，而是当前 PX4-native gyro interval 与 ROS/image-time interval construction 尚未闭合。首次 evaluator 调用暴露同样 `981/981` gap，但旧实现错误落入空 source score；已按预注册分类修正为 provenance early-stop，未改变 Bag、mapping、integration、gap tolerance 或任何 source threshold。下一步只允许先诊断 PX4-native gyro clock 与 image query clock 的 causal consistency，禁止直接放宽 gap tolerance、做 timing-offset search或进入 CA。targeted regression=`20/20 PASS`；结果/文档同步后的 fresh 全工作区回归=`531 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_QUALIFICATION.md`](../results/SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_QUALIFICATION.md)。
- SensorCombined gyro PX4-native-time / image-time consistency diagnosis 随后按 plan/reference/build checkpoint `00d5fc7` 仍只读取同一新 `combined_s1`，冻结 `SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED`。4600 个 timing anchor 的 PX4/mapped time 均严格单调，但 local clock-offset delta RMSE=`0.10697 ms`、P95=`+0.11481 ms`、max abs=`0.30514 ms`。native SensorCombined `11730` 个相邻 interval 中 `11729` 个在 2 us 容差内连续，仅 1 个真实 `4 ms` gap；而逐 endpoint 映射到 ROS/image time 后出现 `2245` 个正 gap 与 `2355` 个 overlap，其中 `2244/2245=99.9555%` 正 gap 由 timing-anchor jump 产生。将 P0 frame query 因果映射回 PX4 native time 后，`4904/4904` query 可映射，native continuous windows=`977/981=99.5923%`，超过冻结 `99%` gate；仅 4 个 window 跨过那一个真实 native gap。该阶段不读 GT、不积分姿态、不运行 CA。下一步只允许另行预注册 native-time SensorCombined gyro physical relative-attitude qualification；禁止自由 timing offset、gap tolerance 扩张或 source blend。targeted regression=`23/23 PASS`；结果/文档同步后的 fresh 全工作区回归=`532 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`SENSOR_COMBINED_GYRO_IMAGE_TIME_CONSISTENCY_DIAGNOSIS.md`](../results/SENSOR_COMBINED_GYRO_IMAGE_TIME_CONSISTENCY_DIAGNOSIS.md)。
- SensorCombined native-time gyro historical-relative-attitude qualification 随后按 plan/reference/build checkpoint `6f8ad03` 仍只读取同一新 `combined_s1`，冻结 `SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。G2 按 frozen query->PX4-native mapping 与 raw native gyro interval right-multiplicative backward integration 构造；P0/G2 common windows=`977/981=99.5923%`、frame-query mapping=`4904/4904=100%`、4 个 window 因唯一真实 native 4 ms gap fail closed，其余 mapping/calibration/nonfinite failure=`0`，current anchor/non-attitude/PnP-init invariant全 PASS。physical pooled relative-rotation RMSE从 P0 `0.00208063` 降到 G2 `0.00178387 rad`（ratio=`0.85737`），oldest从 `0.00301092` 降到 `0.00257522 rad`（`0.85529`），P95也改善，但两个冻结 `<=0.75×` material gate均 FAIL。因此 source gate失败，CA未运行、rigid held-out未访问；SensorCombined route在当前 capture 上关闭。完整证据见 [`SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_QUALIFICATION.md`](../results/SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_QUALIFICATION.md)。
- `VehicleAngularVelocity` upstream provenance / information-independence audit 随后按 plan/reference/build checkpoint `4a90cea` 对 `/home/j/PX4-Autopilot` commit `6f5be87b4cb764d7d2d7956ac4d052e4e4e94fa2` 做只读源码审计，冻结 `VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN`。源码确认该 topic 直接订阅 `sensor_gyro/sensor_gyro_fifo`，有独立 notch/low-pass filter state，执行 `_calibration.Correct(...) - estimator_sensor_bias`，并保留 direct gyro `timestamp_sample`；`SensorCombined.gyro_rad` 则来自 calibrated `vehicle_imu.delta_angle/dt`，`VehicleOdometry.angular_velocity` 来自 EKF bias-corrected delta-angle accumulator，因此三者并非简单重发关系。审计未修改 PX4，pre-existing 四个 dirty submodule 状态和 HEAD 前后不变，GT/rigid held-out/SITL/new Bag均未访问或运行。完整证据见 [`VEHICLE_ANGULAR_VELOCITY_UPSTREAM_PROVENANCE_INFORMATION_INDEPENDENCE_AUDIT.md`](../results/VEHICLE_ANGULAR_VELOCITY_UPSTREAM_PROVENANCE_INFORMATION_INDEPENDENCE_AUDIT.md)。
- `VehicleAngularVelocity` minimal DDS export + recorder acquisition checkpoint 已按 plan/reference/build `76d1d7a` 实现。PX4 仅将既有 uXRCE-DDS `/fmu/out/vehicle_angular_velocity` entry 从 commented 改为 active，并在 commit `2ba5840a19ab00f92ce66ee5c09060745d3c6725` 单独提交；`modules__uxrce_dds_client` 与 `px4` target 均构建 PASS，generated `dds_topics.h` 已含 serializer/publication entry。baseline `start_sitl.sh` static recorder 同步新增 `/fmu/out/vehicle_angular_velocity`，保留 VehicleOdometry/VehicleAttitude/SensorCombined；recorder targeted regression=`8/8 PASS`，`combined seed1` dry-run仍为 marine 7 m safe-altitude PIRMPC、fixed-lag authority/relative/final descent/contact全部关闭，production node没有新增该 topic subscription。见 [`VEHICLE_ANGULAR_VELOCITY_EXPORT_RECORDER_IMPLEMENTATION.md`](../results/VEHICLE_ANGULAR_VELOCITY_EXPORT_RECORDER_IMPLEMENTATION.md)。
- `VehicleAngularVelocity` clean capture/source qualification 随后按 frozen plan 执行。首次 clean attempt 因 `/home` ENOSPC 在 rosbag SQLite 写入阶段失败，未形成 design sample；该基础设施失败先按独立 storage-recovery plan `41c36bb`/`63e43a8` 冻结，失败 partial Bag 不评分。随后保持全部实验参数/门槛不变，在 `/tmp` 进行唯一授权的 infrastructure retry：episode success/evaluation/Safety/Planar/GT-false-open/raw-input 全 PASS，git clean，raw image=`1387 @30.217 Hz`、camera_info pairing=`100%`、no descent/contact/NAV_LAND/Disarm。`VehicleAngularVelocity`=`11426 @250 Hz`、timestamp/xyz/xyz_derivative coverage=`100%`、monotonic violation=`0`、P50/P95 period=`4/4 ms`，但 max period=`1.016 s`，且 `>20 ms` gaps=`3`，违反预注册 capture source contract `max period<=20 ms`。runtime-only candidate 仍有 `938/939=99.8935%` coverage、query mapping=`4694/4694=100%`，仅 1 个 origin因 gap fail closed；但 source-contract gate 优先级更高，因此 physical GT relative-attitude score、CA、rigid held-out均未运行/访问，正式冻结 `VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED`。按预注册 stop rule，现有 PX4 rotational-topic 枚举到此关闭；下一研究方向必须转向 higher-level historical attitude / visual-inertial relative-rotation architecture。见 [`VEHICLE_ANGULAR_VELOCITY_SOURCE_CAPTURE_QUALIFICATION.md`](../results/VEHICLE_ANGULAR_VELOCITY_SOURCE_CAPTURE_QUALIFICATION.md)。
- Visual-inertial historical camera relative-rotation design qualification 随后按 plan/reference/build checkpoint `74fb514` 仍只读取 clean `results/runtime_attitude_source_capture_20260902/combined_s1`，冻结 `VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_SOURCE_NOT_SUPPORTED`。`VI0` 将 raw Planar-Board PnP 的 `R_CD` 与已冻结的 SensorCombined PX4-native G2 relative camera propagation 组合，在固定 `W=0.15 s` 内仅拟合一个 constant deck angular-rate nuisance state，并保持 production current camera-attitude anchor、camera positions、raw pixels 与 camera-relative PnP initialization 不变。runtime coverage=`977/981=99.5923%`、query mapping=`100%`、construction/optimizer/nonfinite/anchor failure=`0`，但 physical pooled relative-rotation RMSE 从 P0 `0.00208063 rad` 恶化到 VI0 `0.00423212 rad`（ratio=`2.03406`），oldest-frame RMSE 从 `0.00301092` 恶化到 `0.00406114 rad`（ratio=`1.34880`），P95 同样退化，故全部 source-quality material gate FAIL。按预注册 stop rule CA endpoint solver 未运行、rigid held-out 未访问、production 未切换。该结果排除当前“raw Board orientation + G2 inertial factor + single constant deck-rate fit”的精确结构，且不能通过 window/weight/loss/gyro gain-bias/timing/threshold 调参救援；下一步只允许先做离线 one-factor-at-a-time oracle decomposition，区分 G2 残余误差、raw visual orientation noise 与 constant-rate deck model mismatch。targeted regression=`16/16 PASS`。完整证据见 [`VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_QUALIFICATION.md`](../results/VISUAL_INERTIAL_HISTORICAL_CAMERA_RELATIVE_ROTATION_QUALIFICATION.md)。
- Visual-inertial relative-rotation error-source oracle decomposition 随后按 plan-only checkpoint `f49de2a` 仍只读取同一 `combined_s1`，冻结 `VISUAL_INERTIAL_RAW_BOARD_ORIENTATION_ERROR_DOMINANT`。B0 精确复现 failed VI0 pooled/oldest RMSE=`0.00423212/0.00406114 rad`；S0 exact physical deck-trajectory sanity 为 `0 rad`、PASS，M0 ideal camera-motion + ideal Board orientation + unchanged constant-rate deck model 的 pooled/oldest RMSE 仅=`6.8449e-05/8.0229e-05 rad`，M0/P0=`0.03290/0.02665`，证明坐标重建与 constant-rate model 都有充分 headroom。G0 只替换 G2 为 physical GT camera relative motion 后 pooled/oldest RMSE=`0.00384310/0.00311681 rad`，相对 B0 ratio=`0.90808/0.76747`，未通过继承的 `0.75×B0` material gate；V0 只把 raw per-frame Board orientation 替换为 ideal physical orientation 后降到 `0.00177374/0.00258874 rad`，ratio=`0.41911/0.63744`、material gate PASS。全部 `977` origins GT support / construction PASS，anchor/non-attitude mutation=`0`，CA与held-out均未访问。该结果把 VI0 失败进一步收敛到 raw Board-orientation channel。targeted regression=`16/16 PASS`。完整证据见 [`VISUAL_INERTIAL_RELATIVE_ROTATION_ERROR_SOURCE_ORACLE_DECOMPOSITION.md`](../results/VISUAL_INERTIAL_RELATIVE_ROTATION_ERROR_SOURCE_ORACLE_DECOMPOSITION.md)。
- Raw Board orientation current-vs-history oracle decomposition 随后按 plan-only checkpoint `c4cf014` 仍只读取同一 `combined_s1`，冻结 `RAW_BOARD_ORIENTATION_HISTORICAL_SAMPLE_ERROR_DOMINANT`。B0 继续精确复现 pooled/oldest RMSE=`0.00423212/0.00406114 rad`，A0 all-ideal-Board positive control 精确复现上一阶段 V0=`0.00177374/0.00258874 rad`。C0 只纠正 current-frame Board orientation 后 pooled/oldest RMSE=`0.00399000/0.00386477 rad`，ratio=`0.94279/0.95165`、material FAIL；H0 只纠正 historical Board samples 后降到 `0.00253706/0.00297723 rad`，ratio=`0.59948/0.73310`，pooled P95=`0.00452190 rad`，全部 material gate PASS。977 个 origins 的 GT support/construction/invariant 全 PASS，CA/held-out均未访问。该结果排除 current visual endpoint 为主因。targeted regression=`15/15 PASS`；同步文档后的 fresh 全工作区回归=`538 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`RAW_BOARD_ORIENTATION_CURRENT_HISTORY_ORACLE_DECOMPOSITION.md`](../results/RAW_BOARD_ORIENTATION_CURRENT_HISTORY_ORACLE_DECOMPOSITION.md)。
- Historical raw Board orientation temporal/error-structure diagnosis 随后按 plan-only checkpoint `1a4d275` 仍只读取同一 `combined_s1`，冻结 `HISTORICAL_RAW_BOARD_ORIENTATION_FRAMEWISE_DIFFERENTIAL_ERROR_DOMINANT`。3907 个历史样本的 residual magnitude RMSE/P95=`0.00446975/0.00728029 rad`，与 frame age 的 Pearson 仅=`0.00145`；oldest 与 most-recent historical RMSE 几乎相同（`0.00448145/0.00446345 rad`）。window common-energy fraction median=`0.2160`，相邻 residual component lag-1 correlation x/y/z=`0.0486/0.3305/-0.0439`，vector cosine median=`0.1242`。零超参数 OCB common-bias oracle 仅得到 pooled/oldest ratio=`0.99553/0.99311`，OLD linear-drift oracle=`0.89251/0.92170`，二者 material gate均 FAIL；H0 精确复现并保持 `0.59948/0.73310`、PASS。因此 static bias/slow drift 不是主要结构，剩余主导误差属于 framewise/higher-frequency differential component。CA与held-out均未访问，production未改。targeted regression=`18/18 PASS`；同步文档后的 fresh 全工作区回归=`539 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`HISTORICAL_RAW_BOARD_ORIENTATION_TEMPORAL_ERROR_STRUCTURE_DIAGNOSIS.md`](../results/HISTORICAL_RAW_BOARD_ORIENTATION_TEMPORAL_ERROR_STRUCTURE_DIAGNOSIS.md)。
- Framewise Board-orientation runtime-quality discrimination diagnosis 随后按 plan-only `27cbe2e` 执行；duplicate-frame bitwise check 首次因 camera-relative PnP position 的 `1.776e-15 m` 浮点重构舍入 fail closed，随后先按独立 correction plan `b769a98` 复用既有 `1e-12 m / 1e-7 rad` PnP-init invariant contract，再正式评分，未从当前结果挑新阈值。3907 historical occurrences 去重为 `982` unique frames，2925 duplicates 的 corrected invariant mismatch=`0`，expanded frozen physical error P95 精确复现 `0.007280286890194448 rad`。F0 reprojection / F1 fronto-parallel / F2 IPPE ambiguity / F3 inverse corner spread / F4 marker scarcity 均为 `100%` coverage；pooled AUC分别=`0.2823/0.7084/0.3987/0.8036/0.7100`，但 worst 5-block AUC仅=`0.1044/0.3862/0.2548/0.6202/0.5000`。最强 F3 虽 pooled AUC 过 `0.80`，仍未通过 frozen worst-block `>=0.75` 稳定性门，因此冻结 `FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_NOT_SUPPORTED`，禁止基于这些 scalar feature 在同一 design episode 上继续挑 reject/downweight threshold 或组合特征 rescue；下一方向转向真正 causal multi-frame raw-image Board-orientation estimator design。held-out/CA/production均未访问或修改。targeted regression=`26/26 PASS`；同步文档后的 fresh 全工作区回归=`540 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_DISCRIMINATION_DIAGNOSIS.md`](../results/FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_DISCRIMINATION_DIAGNOSIS.md)。
- Causal multi-frame raw-image Board-orientation estimator 随后按 theory/build/design plan checkpoint `902bef5` 实现固定 `W=0.15 s`、仅 3 维 `omega_NED`、raw current Board endpoint anchor、same-frame raw translation、production/P0 camera history 与 linear pixel reprojection LSQ，G2 不进入 optimizer。`combined_s1` design 中 raw-image candidate coverage=`982/984=99.7967%`、solver failure=`0`；historical Board RMSE/P95 从 `0.00446975/0.00728029 rad` 降到 `0.00322967/0.00512933 rad`，RMSE ratio=`0.72256`，source gate PASS。将该 sequence 输入 unchanged frozen G2/VI0 后 pooled/oldest RMSE=`0.00178452/0.00255825 rad`，相对 B0 ratio=`0.42166/0.62993`，pooled P95=`0.00347235 rad`；5 个 chronological block ratio=`0.3476/0.4067/0.4108/0.4627/0.4494`，worst=`0.4627`，design 三门全 PASS，冻结 design=`SUPPORTED_FOR_HELDOUT`。首次且唯一预注册旧 held-out `raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1` 只完成 runtime source check：candidate coverage=`540/546=98.9011%<99%`，且 Bag 缺 `/fmu/out/sensor_combined`，无法构造冻结 G2/VI0 baseline，因此 GT/downstream score未运行，promotion 冻结为 `CAUSAL_MULTIFRAME_BOARD_ORIENTATION_HELDOUT_NOT_SUPPORTED`；该结论是 source-contract/coverage 不足，不等价于 held-out accuracy FAIL。production/CA/Landing Window/下降权限均未改。targeted regression=`17/17 PASS`；同步文档后的 fresh 全工作区回归=`541 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`CAUSAL_MULTIFRAME_BOARD_ORIENTATION_ESTIMATOR_DESIGN_HELDOUT_QUALIFICATION.md`](../results/CAUSAL_MULTIFRAME_BOARD_ORIENTATION_ESTIMATOR_DESIGN_HELDOUT_QUALIFICATION.md)。
- Source-complete rigid held-out acquisition 随后按 commit `529733f` 的 frozen qualification plan 执行；因 `/home` 仅余 4.9 GB，正式采集前按 storage-only correction `54f360c` 将输出移到 `/var/tmp`，实验参数不变。首个 formal invocation 在 Bag 创建前被 pre-existing PX4 process safety gate 拒绝，output root 仍不存在；按独立 recovery plan `839face` 清理 stale process group 后只重试一次并形成唯一 usable Bag。该 episode manifest clean，success/Safety/Planar/GT-false-open/new raw-sensor-input contract 全 PASS，raw image=`959 @29.8071 Hz`、camera_info pairing=`100%`、VehicleOdometry=`3148`、descent/contact/NAV_LAND/Disarm=`0/0/0/0`。SensorCombined source-complete blocker 已闭合：`7867 @250 Hz`、timestamp/finite gyro coverage=`100%`、clipping=`0`，G2 runtime coverage=`501/504=99.4048%`、query mapping=`100%`。但 frozen causal multi-frame Board source 仅 `508/514=98.8327%` candidate coverage，低于预注册 `99%`，solver failure=`0`；因此按 gate precedence 在 source gate 早停，held-out Board/VI0/5-block promotion 不用于 rescue，最终冻结 `CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_NOT_SUPPORTED`。没有重采、换 seed、调 estimator、切 production source、进入 CA/Landing Window 或解锁下降/contact。targeted regression=`17/17 PASS`；同步文档后的 fresh 全工作区回归=`541 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_QUALIFICATION.md`](../results/CAUSAL_MULTIFRAME_BOARD_ORIENTATION_SOURCE_COMPLETE_HELDOUT_QUALIFICATION.md)。
- Dynamic Landing Readiness remaining-route audit 随后按 plan `37c8259` 只读复核全部冻结证据，结论为 `NO_ADMISSIBLE_EXISTING_RUNTIME_ROUTE_FOUND`。fixed-lag hard-guard/control、position-only CA、Singer、quadratic/K0 causal forecast、raw 5 Hz GNSS/OOS、simple visual derivative、framewise/joint image-space twist、VehicleOdometry/VehicleAttitude/SensorCombined/VI0/causal multi-frame Board 等现有路线均已 CLOSED_NEGATIVE 或 BLOCKED_BY_CONTRACT；VehicleAngularVelocity 虽有独立 upstream/source-export 证据，但当前 capture source contract 失败且只针对 attitude history，不直接提供 deck first derivative。最强 remaining positive evidence 是 constrained-oracle control headroom + `0.20 s` short-preview shared-sequence recovery，以及 ideal same-sample deck-velocity observation 的 material recovery；因此瓶颈重新冻结为“缺少及时、runtime-observable 的 deck velocity measurement”，而不是控制 authority 不足。下一阶段只允许先做 temporally persistent raw-visual deck-velocity measurement architecture 的 theory/build，不得重新打开已冻结 estimator-local rescue、放宽 readiness threshold/dwell 或解锁下降/contact。完整证据见 [`DYNAMIC_LANDING_READINESS_REMAINING_ROUTE_AUDIT.md`](../results/DYNAMIC_LANDING_READINESS_REMAINING_ROUTE_AUDIT.md)。
- Temporally persistent visual deck-velocity architecture theory/build 随后按 plan `7661666` 完成并冻结 `TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 source 的唯一新 temporal primitive 是相邻 raw frame 同一物理 far-Board corner 的 forward/backward KLT correspondence；current Planar Board PnP 只提供 fixed metric plane/scale，不做 pose differentiation，历史 pose/twist 也不进入 multi-frame nonlinear trajectory solve。previous/current mapped VehicleOdometry camera pose 用于直接消除 ego motion，current tracked pixel 先经 `undistortPoints` 与 calibrated Board plane 相交得到 metric point，再按一阶 rigid motion 构造 `A_i=J_pi R_CpN[-dt I,dt[r]_x]`，仅执行一次 unregularized `numpy.linalg.lstsq` 6-state twist solve。自然 measurement sample time 冻结为 frame-pair midpoint、release time=current image；`dt=[0.020,0.050] s`、LK `(21x21, level3, FB<=1 px)`、>=8 tracks/2 markers、`rank=6`、column-scaled condition `<=1e3` 全在实现前冻结。source design/held-out gates同样提前固定为 coverage>=95%、RMSE/P95<=`0.10/0.20 m/s`、`|best lag|<=0.05 s`、pixel residual P95<=2 px、5/5 blocks 且 worst-block RMSE<=0.12 m/s。当前只授权 offline evaluator/test；production source、SITL、Landing Window与下降/contact继续不变。见 [`TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT.md`](TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_MEASUREMENT.md)、[`TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_BUILD.md`](TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_BUILD.md) 与 [`TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`](../results/TEMPORALLY_PERSISTENT_VISUAL_DECK_VELOCITY_ARCHITECTURE.md)。
- Tracked Board optical-flow deck-velocity design qualification 随后冻结 `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`：`combined_s1` runtime-only candidate=`983/984=99.8984%`、pixel residual P95=`0.22319 px`，但 horizontal velocity RMSE/P95=`0.172329/0.299951 m/s`、best lag=`+0.10 s`、worst-block RMSE=`0.185425 m/s`，accuracy/timing/stability gate FAIL，rigid held-out 未访问。error-source oracle decomposition 随后按 plan `69a4626` 精确重放 B0 (`983` origins, time/velocity max mismatch=`0/0`)；M0 physical positive control=`0.013319/0.021359 m/s`, best lag=`0`，T0/P0 分别=`0.265412/0.282341 m/s` RMSE 且均不恢复，只有 C0 physical camera-motion oracle 达到 RMSE/P95=`0.036964/0.052177 m/s`、B0 ratio=`0.21449`、best lag=`0`、worst-block=`0.052569 m/s` 并过全部 material gate，冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_ERROR_DOMINANT`。首次 P0 因混合 Gazebo/PX4 local-NED absolute origin 被拒绝并先补回归，正式 P0 仅使用 camera-relative physical geometry re-anchor。下一诊断只允许拆分 runtime camera translation vs attitude/relative-rotation subchannel；production/held-out/下降权限仍不变。targeted regression=`6/6 PASS`，tracked-velocity predecessor=`12/12 PASS`；fresh 全工作区回归=`543 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_ERROR_SOURCE_ORACLE_DECOMPOSITION.md`](../results/TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_ERROR_SOURCE_ORACLE_DECOMPOSITION.md)。
- Camera-motion subchannel oracle decomposition 随后按 plan `683a8c4` 仅用 relative frame-pair invariant 拆分 C0，冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_INTERACTION_DOMINANT`。CT0 physical translation displacement-only 得到 RMSE/P95=`0.121012/0.195992 m/s`、B0 ratio=`0.702217`、best lag=`0`、worst block=`0.132997 m/s`；CR0 physical relative-rotation-only 得到 `0.128911/0.223509 m/s`、ratio=`0.748050`、best lag=`+0.10 s`、worst block=`0.171126 m/s`，二者均未过 frozen material gate；full C0 继续 `0.036964/0.052177 m/s`、lag=`0` 强 PASS。983 origins coverage=`100%`、construction/support failure=`0`，rigid held-out 未访问。结论要求下一架构一致重建 camera SE(3) relative motion，不能只替换 translation 或 attitude 单支。完整证据见 [`TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_SUBCHANNEL_ORACLE_DECOMPOSITION.md`](../results/TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_SUBCHANNEL_ORACLE_DECOMPOSITION.md)。targeted regression=`5/5 PASS`，predecessor oracle=`6/6 PASS`，tracked-velocity=`12/12 PASS`；fresh 全工作区回归=`544 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。
- Coherent runtime camera relative-motion source theory/build 随后按 plan `0a7448e` 冻结 `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。候选使用同一 VehicleOdometry record 的 NED velocity + body-FRD angular rate、同一 timing/reset/release contract，以 B0 current pose 为唯一 anchor，联合积分 body SE(3) 后统一 compose frozen camera extrinsic；source gap `<=24 ms`、future receipt/sample-time usage禁止。design 预注册 camera-motion-equivalent RMSE/P95<=`0.08/0.14 m/s`、B0 ratio<=0.70，并保留原 tracked deck-velocity gates。完整文档见 [`COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE.md`](COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE.md)、[`COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_BUILD.md`](COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_BUILD.md)、[`COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE.md`](../results/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_ARCHITECTURE.md)。
- Coherent runtime camera relative-motion design qualification 随后按 implementation plan `0a097ab` 完成并冻结 `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_NOT_SUPPORTED`。`combined_s1` 中 B0 `983/983` origins exact replay，coherent runtime source coverage=`100%`、future image/odometry/receipt/sample-time usage=`0/0/0/0`、reset/support-gap/integration/anchor failure=`0`；但 camera-motion RMSE/P95=`0.218933/0.369085 m/s`，相对 B0 camera-motion RMSE=`0.171686 m/s` 的 ratio=`1.27519`，三项 accuracy gate全部失败。通过 unchanged tracked optical-flow deck-velocity solve 后 RMSE/P95=`0.217277/0.361743 m/s`、best lag=`0`、worst-block=`0.235633 m/s`，同样未通过 `0.10/0.20/0.12 m/s` gate。按 stop rule reserved rigid held-out 未访问；该 exact interval-integration architecture关闭，禁止同 design Bag 上继续调 24 ms support、integration/gain/bias/timing。targeted regression=`10/10 PASS`，tracked-velocity predecessor=`12/12 PASS`；同步后的 fresh 全工作区回归=`545 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。下一 admissible direction 必须避免 reconstruct historical camera pose。完整证据见 [`COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_QUALIFICATION.md`](../results/COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_QUALIFICATION.md)。
- Instantaneous camera-twist compensated visual deck-velocity architecture theory/build 随后按 plan `b4bf46e` 完成并冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 formulation 保留 adjacent same-corner KLT 与 current PnP metric Board geometry，但完全取消 previous camera pose reconstruction。latest-prior同一 VehicleOdometry sample提供 `R_NB/v_B^N/omega_B^B`；通过 frozen extrinsic 得到 `omega_C^C=R_CB omega_B^B` 和含 lever-arm 的 `v_C^N=v_B^N+R_NB(omega_B^B×t_BC^B)`。image-motion equation直接求 camera-frame relative deck translation/angular twist，再由 `v_D^N=v_C^N+R_NC u^C` 恢复 deck velocity。sample/release time=current image，motion sample age<=24 ms、future receipt/sample usage=0，rank/condition与 `0.10/0.20 m/s`、lag/block gates均已在实现前冻结。完整文档见 [`INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY.md`](INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY.md)、[`INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_BUILD.md`](INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_BUILD.md)、[`INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`](../results/INSTANTANEOUS_CAMERA_TWIST_COMPENSATED_VISUAL_DECK_VELOCITY_ARCHITECTURE.md)。
- Instantaneous camera-twist visual deck-velocity design qualification 随后按 implementation plan `1e91654` 完成并冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。`combined_s1` eligible/candidate=`983/983=100%`，future-use=`0`，motion age P95/max=`13.942/14.597 ms`、construction/solve/nonfinite failure=`0`；horizontal RMSE/P95=`0.105894/0.190690 m/s`、best lag=`0`、pixel residual P95=`0.223767 px`、5-block RMSE=`0.121140/0.113997/0.089162/0.105921/0.096011 m/s`。coverage/P95/lag/pixel/block-count 全 PASS，但 RMSE=`0.105894>0.10`、worst-block=`0.121140>0.12` 两项 FAIL，因此 reserved rigid held-out 未访问且 production 未切换。相较原 tracked source `0.172329 m/s` 和 coherent interval source `0.217277 m/s` 已显著改善并消除 `+0.10 s` lag，但冻结门不得放宽。targeted regression=`10/10 PASS`、tracked predecessor=`12/12 PASS`；fresh 全工作区回归=`546 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md`](../results/INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md)。
- Instantaneous camera-twist residual oracle decomposition 随后按 plan `9ab8264` 与 physical-oracle construction freeze `1de47a7` 只读 `combined_s1`，冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_MODEL_INCONSISTENT`。B0 `983/983` exact replay，time/velocity max mismatch=`0/0`。physical current-time camera twist 要求 query 两侧 GT camera pose bracket span<=25 ms，但仅 `782/983=79.5524%` origins可构造；L0 physical linear-only 在该子集 RMSE/P95=`0.070974/0.141744 m/s`、ratio=`0.67024`，但 coverage gate FAIL，不能宣称 linear dominant。A0 physical angular-only=`0.263134/0.472245 m/s`，F0 exact physical same-corner flow-only=`0.114158/0.213551 m/s`，I0 all-ideal current-time twist+flow=`0.275372/0.497369 m/s` 且 sanity FAIL。read-only angular consistency check 显示 runtime/physical magnitude近似、direction cosine median=`0.9986`，未发现简单 frame/sign flip；更符合 current-endpoint angular twist 与 frame-pair trailing optical flow 的时间语义不一致。reserved rigid held-out 未访问。targeted regression=`6/6 PASS`、instantaneous predecessor=`10/10 PASS`；fresh 全工作区回归=`547 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_RESIDUAL_ORACLE_DECOMPOSITION.md`](../results/INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_RESIDUAL_ORACLE_DECOMPOSITION.md)。
- Frame-pair interval camera-twist visual deck-velocity theory/build 随后按 plan `5be51f5` 冻结 `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 source 不重建 previous camera pose，而是在与 adjacent KLT 完全相同的 `[t_prev,t_cur]` 上，对已 release 的 VehicleOdometry same-record `R_NB/v_B^N/omega_B^B` 先通过 frozen lever arm得到 `v_C^N/omega_C^N`，再在 NED 中做 trapezoidal interval average。start boundary允许 current-image release 前已存在的 bracket interpolation；current boundary只能 latest-prior hold；support gap/current hold age均<=24 ms且 future receipt/sample use=0。平均 angular twist 由 current `R_NC` 转到 current camera frame直接进入 existing 6-state image-motion solve；measurement/release time冻结为 frame midpoint/current image。完整文档见 [`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY.md`](FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY.md)、[`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_BUILD.md`](FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_BUILD.md)、[`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`](../results/FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE.md)。
- Frame-pair interval camera-twist design qualification 随后按 implementation plan `d0103f9` 完成并冻结 `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。`combined_s1` candidate=`983/983=100%`、future receipt/sample use=`0/0`，current hold age max=`14.597 ms`、support gap max=`15.962 ms`，start/support/reset/average/solve failure均=`0`。但 horizontal RMSE/P95=`0.219169/0.364987 m/s`、worst-block=`0.237541 m/s`，相对 current-time instantaneous source `0.105894 m/s` 明显恶化；best lag=`0`、pixel P95=`0.223767 px`仍 PASS。因此整个 interval-average camera twist 与 current-geometry first-order image model不兼容，reserved rigid held-out未访问，禁止在同 design Bag 上调 support/integration/timestamp/gain/bias/KLT/PnP或 smoothing。targeted regression=`11/11 + 10/10 PASS`；fresh 全工作区回归=`548 tests, 0 errors, 0 failures, 0 skipped`。完整证据见 [`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md`](../results/FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_QUALIFICATION.md)。
- Current-vs-interval camera-twist subchannel ablation 随后按 plan `7c670e8`、rotation-anchor freeze `9ae329a` 与 single-I/O provenance amendment `36f1f90` 只读 `combined_s1`，冻结 `CURRENT_INTERVAL_CAMERA_TWIST_ANGULAR_AVERAGING_DOMINANT`。B0/T0/R1/L1/A1/I1 均 `983/983`、runtime/branch failure=`0`，B0/I1 committed RMSE/P95/lag 在 `1e-9` 内复现。六分支 RMSE=`0.105894/0.105563/0.105642/0.106951/0.206629/0.219169 m/s`；timestamp、rotation anchor、linear averaging 的预注册 material degradation 全 FAIL，只有 angular averaging A1/R1 ratio=`1.95593`、delta=`+0.100987 m/s` PASS，full interval I1/T0 ratio=`2.07618`。因此 interval angular averaging 是 frame-pair source崩溃的主要负贡献；current angular treatment保留，T0/R1/L1仍未过 `0.10 m/s` source gate，rigid held-out继续锁止。targeted regression=`8/8 + 11/11 + 10/10 PASS`；fresh 全工作区回归=`549 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`CURRENT_INTERVAL_CAMERA_TWIST_SUBCHANNEL_ABLATION.md`](../results/CURRENT_INTERVAL_CAMERA_TWIST_SUBCHANNEL_ABLATION.md)。
- Causal current-image camera linear-velocity source audit 随后按 plan `1c08655` 与 mapping freeze `40cab23` 只读 `combined_s1`，冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT`。UAV GT topic=`/simulation/uav/ground_truth_pose` 有 `2362` 条、约 `50 Hz` pose，visual-origin pose coverage=`983/983=100%`，但 recorded linear/angular twist均 `2362/2362` 全零；central pose finite-difference 对 body/world linear hypothesis RMSE均=`0.913642 m/s`，body angular RMSE=`0.402708 rad/s`，physical twist frame/validity gate强 FAIL。final evaluator 在该 gate 后提前停止，明确 `runtime_source_accuracy_scored=false`，VehicleOdometry/VLP score均为 `null`。VLP message contract确认 `vx/vy/vz` 为 local NED 且 validity/reset字段完整，但 causal mapper coverage=`2310/2347=98.4235%<99%`，仅作为次级 provenance 事实保留。targeted regression=`9/9 + 8/8 PASS`；fresh 全工作区回归=`550 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。rigid held-out未访问。完整证据见 [`CAUSAL_CURRENT_CAMERA_LINEAR_VELOCITY_SOURCE_AUDIT.md`](../results/CAUSAL_CURRENT_CAMERA_LINEAR_VELOCITY_SOURCE_AUDIT.md)。
- Pose-derived physical camera linear-velocity oracle theory/build 随后按 plan `640554a` 冻结 `POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。oracle 不使用全零 GT twist，而先由 physical UAV pose + frozen `T_BC` compose `p_NC(t)`，再在每个 visual current-image query 上固定选择 5 个 GT camera-position sample（>=2 before/2 after、full span<=100 ms、query distance<=60 ms）做 centered unregularized quadratic fit，线性系数作为 current-time `v_NC`。<=25 ms nearest bracketing position chord仅作 independent local derivative sanity。预注册 gate为 oracle coverage>=99%、fit residual P95/max<=`5/15 mm`、quad-vs-chord RMSE/P95<=`0.10/0.20 m/s`、chord common coverage>=95%、5/5 blocks、worst-block<=0.12 m/s。该架构只授权 offline oracle qualification，不评分 runtime source、不访问 held-out。完整文档见 [`POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE.md`](POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE.md)、[`POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_BUILD.md`](POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_BUILD.md) 与 [`POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_ARCHITECTURE.md`](../results/POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_ARCHITECTURE.md)。
- Pose-derived physical camera linear-velocity oracle formal qualification 随后按 implementation plan `693808d` 只读 `combined_s1`，冻结 `POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED`。固定 5-pose quadratic oracle candidate=`983/983=100%`、finite=`100%`、support P95/max=`80/84 ms`、fit residual P95/max=`0.0359/3.264 mm`；在可构造的 strict <=25 ms nearest-bracketing chord cohort 上 quad-vs-chord horizontal RMSE/P95=`0.028317/0.014561 m/s`、5/5 blocks、worst block=`0.057316 m/s`，全部 accuracy/stability gate PASS。但 chord common coverage 只有 `782/983=79.5524%<95%`，唯一 mandatory gate FAIL，因此不能事后放宽 sanity coverage，也不得据此评分 VehicleOdometry/VLP。targeted regression=`11/11 + 9/9 PASS`；fresh 全工作区回归=`551 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。rigid held-out未访问。完整证据见 [`POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_QUALIFICATION.md`](../results/POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_QUALIFICATION.md)。
- Explicit simulator GT velocity capture contract theory/build 随后按 plan `e3bed21` 冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_READY_FOR_IMPLEMENTATION`。审计确认 `/simulation/uav/ground_truth_pose` 的 zero twist 是因为 `moving_deck_controller.cpp::on_world_pose()` 仅从 Gazebo pose/info 填写 pose；本机 Gazebo Sim 8 已安装 native `OdometryPublisher`，Humble `ros_gz_bridge` 支持标准 `gz.msgs.Odometry -> nav_msgs/msg/Odometry`。冻结方向是不修改外部 PX4，而由 project-owned opt-in `x500_mono_cam_down` overlay 只增加 3D、100 Hz、noise=0 native odometry plugin；normal runs 不启用。首个 safe-altitude `combined seed1` capture 必须实证验证 header/frame/time 与 twist frame：latest/bracket visual-origin coverage>=99%，linear/angular derivative agreement RMSE/P95<=`0.05/0.10`，worst-block linear RMSE<=`0.08 m/s`；GT topic仍只允许 offline evaluator读取。完整文档见 [`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT.md`](EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT.md)、[`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_BUILD.md`](EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_BUILD.md) 与 [`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_ARCHITECTURE.md`](../results/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_ARCHITECTURE.md)。
- Explicit simulator GT velocity capture implementation 随后按 plan `f6662ae` 与 runner-provenance amendment `c79f11c` 完成并冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_IMPLEMENTATION_READY_FOR_DESIGN_CAPTURE`。`moving_deck_sim` 安装 project-owned opt-in `x500_mono_cam_down` overlay；`start_sitl.sh` 新增 default-off `--record-uav-gt-velocity`，仅在 opt-in 时 prepend overlay、启动 `/simulation/uav/ground_truth_odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry` one-way bridge并加入 rosbag。matrix runner只透传 flag + manifest boolean；production landing C++没有新 GT subscription。validator test-first 初始因 module missing失败，完成后新 contract/旧 recorder targeted=`8/8 + 8/8 PASS`；fresh workspace=`552 tests, 0 errors, 0 failures, 0 skipped`，安装树 overlay存在，marine combined safe-altitude dry-run保持 fixed-lag authority/relative descent/final descent/contact全部关闭。完整证据见 [`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_IMPLEMENTATION.md`](../results/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_IMPLEMENTATION.md)。
- Explicit simulator GT velocity formal capture 随后先因 `/home` ENOSPC 发生 rosbag SQLite infrastructure failure，partial Bag 不评分；storage recovery plan `f3f3c18` 提交后，在不改变 scenario/seed/controller/flags/gates 的前提下只允许一次 `/tmp/simulator_gt_velocity_capture_20260903_retry/combined_s1` retry。该 retry manifest 为 commit `f3f3c183f8bf815a1862b812d39ebca0417e99f0`、`git_dirty=false`，episode success、Safety、Planar、GT false-open 与 raw-sensor-input contract 全 PASS，raw image=`1399 @30.0438 Hz`、camera_info pairing=`100%`、VehicleOdometry=`4460`，descent/contact/NAV_LAND/Disarm=`0/0/0/0`。但 `/simulation/uav/ground_truth_odometry` 虽被 bridge 创建并由 rosbag 订阅，Bag 中 Count=`0`；frozen validator 因 `GT odometry topic contains no samples` 在任何 frame/time/derivative/accuracy gate 前停止。因此正式冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED`，其含义仅为 simulator-native source existence/capture contract 失败，不是 GT twist accuracy FAIL；runtime source scoring与 rigid held-out均未访问，production/下降权限未改。完整证据见 [`EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_QUALIFICATION.md`](../results/EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_QUALIFICATION.md)。
- Zero-sample publisher-chain diagnosis 随后按 plan `6ca4828` 只读 PX4 startup/model-resolution、project install tree与唯一 formal retry log，冻结 `SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_ROOT_CAUSE_IDENTIFIED`。`start_sitl.sh` source 的 PX4 `gz_env.sh` 固定 `PX4_GZ_MODELS=/home/j/PX4-Autopilot/Tools/simulation/gz/models`；opt-in 旧实现只把 project `models_gt_velocity` prepend 到 `GZ_SIM_RESOURCE_PATH`，但 PX4 `px4-rc.gzsim` standalone spawn 明确构造 `file://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf`，因此顶层 `x500_mono_cam_down` 始终从 PX4 upstream SDF加载。该 upstream top-level及其 x500/x500_base/project mono_cam runtime includes均没有 `/simulation/uav/ground_truth_odometry` OdometryPublisher；project source/install overlay虽一致且 plugin library存在，但从未被 top-level spawn实例化。该机制完整解释 bridge/recorder存在而 Count=`0`。working deck/vessel models使用相同 plugin filename/name，故 plugin基本格式/library不是本次第一根因；`robot_base_frame` fully-scoped 差异只保留为真正加载 overlay 后需验证的次级风险。本诊断未生成新 Bag、未访问 rigid held-out、未修改 PX4/production。完整证据见 [`SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_PUBLISHER_DIAGNOSIS.md`](../results/SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_PUBLISHER_DIAGNOSIS.md)。
- Minimal PX4 top-level model-resolution repair 随后按 plan `e60b3ed` 完成并冻结 `SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR_READY_FOR_CLEAN_CAPTURE_PLAN`。`start_sitl.sh` 在 source PX4 `gz_env.sh` 后保存 upstream model root；default path继续保持 upstream `PX4_GZ_MODELS`。仅在 `--record-uav-gt-velocity` opt-in 时导出 `PX4_GZ_MODELS=$gt_velocity_models_dir`，使 PX4 standalone 顶层 `file://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf` 指向 project installed overlay，同时 `GZ_SIM_RESOURCE_PATH` 继续保留 upstream `x500` 与 project close-range `mono_cam` nested resolution。test-first 新断言在实现前为 `9 tests / 1 failure`；修复后 simulator-GT contract=`9/9 PASS`、attitude recorder=`8/8 PASS`、experiment/runner=`55/55 PASS`、shell syntax PASS；marine combined safe-altitude dry-run仍为 fixed-lag control authority=false、relative/final descent=false、contact disabled。fresh full workspace=`552 tests, 0 errors, 0 failures, 0 skipped`。未生成新 Bag、未访问 rigid held-out、未修改外部 PX4或 production subscription。完整证据见 [`SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR.md`](../results/SIMULATOR_GT_VELOCITY_TOP_LEVEL_MODEL_RESOLUTION_REPAIR.md)。
- Clean simulator GT velocity re-qualification 随后按 plan `5bc2d89` 执行唯一新 `marine/combined/seed1` safe-altitude capture，正式冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING`。capture commit=`5bc2d893546bc0ad721d69422e3787dadc43885c`、`git_dirty=false`，episode success/Safety/Planar/GT false-open PASS；native `/simulation/uav/ground_truth_odometry` Count=`3959`、source rate=`83.33 Hz`、period P95=`12 ms`、visual-origin latest/bracket coverage均=`99.9306%`。frozen central-derivative validator确定 twist frame=`body`，linear RMSE/P95=`0.03234/0.05469 m/s`、angular RMSE/P95=`0.04151/0.07865 rad/s`、worst 5-block linear RMSE=`0.03765 m/s`，全部 mandatory gate PASS。单 episode runner 顶层 exit 1 只来自 matrix aggregate marker-count `{2,3,4}` 未被本轮 `{2,4}` 覆盖，episode evaluation本身 PASS；不属于 GT contract gate。rigid held-out与 runtime source score仍未访问，production/下降权限未改。完整证据见 [`SIMULATOR_GT_VELOCITY_CLEAN_CAPTURE_REQUALIFICATION.md`](../results/SIMULATOR_GT_VELOCITY_CLEAN_CAPTURE_REQUALIFICATION.md)。
- Runtime camera linear-velocity source scoring 随后按 plan `1328fbc` 只读上述 qualified `combined_s1`，冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED`。existing audit evaluator仅新增显式 `--gt-topic` 且 legacy GT default保持不变；test-first=`10 tests / 1 failure`，实现后=`10/10 PASS`。native GT physical validation在 982/982 visual origins 上独立 PASS：body/world horizontal RMSE=`0.02848/0.08851 m/s`、ratio=`0.3218`、angular RMSE=`0.04151 rad/s`。VehicleOdometry 与 VehicleLocalPosition 都有 `100%` causal coverage、best lag=`0`，但 camera-horizontal RMSE/P95分别=`0.13044/0.20163` 与 `0.13059/0.20305 m/s`，worst-block=`0.14057/0.14078 m/s`，均未通过预注册 `0.10/0.20/0.12 m/s` absolute gates；VLP mapper coverage=`100%`，但相对 Odom RMSE ratio约=`1.0012`、material rescue FAIL。reserved rigid held-out未访问，production source/下降权限未改。完整证据见 [`RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_SCORING_AGAINST_NATIVE_GT.md`](../results/RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_SCORING_AGAINST_NATIVE_GT.md)。
- Full-coverage native-GT current-image linear-motion oracle 随后按 plan `0728475` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT`。diagnostic 先对 existing instantaneous evaluator exact replay B0：982/982 origins、per-origin time/velocity mismatch=`0/0`、aggregate RMSE/P95/best-lag mismatch=`0/0/0`；B0 RMSE/P95=`0.10572/0.20998 m/s`、best lag=`-0.05 s`、worst-block=`0.12400 m/s`。GTL0 仅将 body-origin linear velocity替换为 current-image-time native GT，保留同一 runtime attitude/angular lever-arm、flow、Board geometry与 solve；GT support=`100%`、bracket max=`12 ms`，但 RMSE/P95=`0.13217/0.21416 m/s`、worst-block=`0.14980 m/s`、GTL0/B0=`1.2502`，material/absolute gates均 FAIL。该结果关闭 exact current-image GTL0 branch，但由于 GT linear 与 latest-prior runtime attitude/angular并非同一 sample time，下一步先做 sample-time-coherent oracle而不是直接开发 production body-linear source。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_ORACLE.md`](../results/INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_ORACLE.md)。
- Sample-time-coherent native-GT body-linear oracle 随后按 plan `3ed40f7` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENCE_NOT_MATERIAL`。ST0 对每个 B0 origin使用同一 latest-prior VehicleOdometry record 的 mapped `sample_time_s` 查询 native-GT body linear，并保留该 record 的 runtime attitude/angular lever-arm；GT support=`100%`、bracket max=`12 ms`，runtime motion age P50/P95/max=`6.0/13.9/14.4 ms`。B0 exact replay继续 982/982、per-origin mismatch=`0`；但 ST0 RMSE/P95=`0.13608/0.22552 m/s`、best lag=`-0.05 s`、worst-block=`0.15443 m/s`、ST0/B0=`1.2873`，相对 current-image GTL0 ratio=`1.0296`。absolute/material/mixed-time gates均 FAIL，因此 simple current-image-vs-motion-sample coherence不是 material blocker，body-linear-only route关闭；下一步转向 full current-camera-twist interaction decomposition。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENT_NATIVE_GT_LINEAR_ORACLE.md`](../results/INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENT_NATIVE_GT_LINEAR_ORACLE.md)。
- Native-GT current camera-twist interaction decomposition 随后按 plan `51f8063` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_NOT_SUFFICIENT_VISUAL_INTERACTION_REMAINS`。B0 exact replay=`982/982`、per-origin/aggregate mismatch=`0`，native-GT frame validation与四分支 support均 PASS/100%。L0/A0/LA0/C0 RMSE=`0.13217/0.10447/0.12795/0.12824 m/s`；只有 A0 P95改善到 `0.17433 m/s`，但 RMSE只下降 `0.00124 m/s`、worst-block仍=`0.12237 m/s`，未达到 material gate；L0/LA0/C0 均明显恶化，完整 physical C0 ratio=`1.2131`。因此 camera-motion source accuracy本身不足以解释剩余误差，runtime B0优于 physical C0更符合 camera-motion 与 measured visual-flow/current-geometry 间的误差抵消或 model interaction。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_INTERACTION_DECOMPOSITION.md`](../results/INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_INTERACTION_DECOMPOSITION.md)。
- Coherent physical camera twist 下的 visual-flow/current-geometry interaction decomposition 随后按 plan `6c1b11e` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT`。B0/C0 exact replay均 PASS；C0/F0/G0/FG0 coverage=`100%`、physical geometry/projection与 branch solve failure全为0。C0 measured-flow+runtime-geometry RMSE/P95/worst=`0.12824/0.20231/0.14544 m/s`；F0 只替换 physical same-corner flow、runtime geometry不变即恢复到 `0.07322/0.12083/0.08787 m/s`，F0/C0=`0.5710`、decrease=`0.05502 m/s`，absolute/material gates全 PASS；G0只替换 physical current geometry反而恶化到 RMSE=`0.14654 m/s`；FG0 full-physical positive control=`0.05943/0.10541/0.06817 m/s`，全部 absolute gate PASS。因此 first-order formulation本身有足够 headroom，主 blocker明确落在 measured/hybrid normalized visual-flow endpoint 构造而非 camera twist/current geometry。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_PHYSICAL_CAMERA_VISUAL_INTERACTION_DECOMPOSITION.md`](../results/INSTANTANEOUS_PHYSICAL_CAMERA_VISUAL_INTERACTION_DECOMPOSITION.md)。
- Visual-flow previous/current endpoint decomposition 随后按 plan `f4b9ae3` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED`。C0/F0 predecessor各 982 candidates exact replay，time/velocity mismatch=`0/0`、committed metric check均 PASS；C0/P0/Q0/F0 coverage=`100%`，physical geometry/projection及四分支 solve failure全0。P0仅替换 physical previous endpoint 后 RMSE/P95/worst=`1.00468/1.67159/1.09237 m/s`、P0/C0=`7.8343`；Q0仅替换 physical current endpoint 后=`0.91768/1.53180/1.05300 m/s`、Q0/C0=`7.1559`，两者 absolute/material gate均 FAIL；F0两端同时 physical 时保持 `0.07322/0.12083/0.08787 m/s`、F0/C0=`0.5710`、decrease=`0.05502 m/s` 并 PASS。后续 semantic audit 已确认 runtime current normalized endpoint 本身就是 current KLT measured ray，因此该阶段数值结论保留，但 P0/Q0 被重新解释为 measured/physical absolute-anchor mixing，而不是 previous/current 两个独立错误源。targeted regression=`2/2 + 4/4 + 4/4 PASS`；fresh workspace=`557 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_DECOMPOSITION.md`](../results/INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_DECOMPOSITION.md)。
- Endpoint semantics + differential-error diagnosis 随后按 plan `4ae3c8f` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED`。15536 对 runtime previous endpoint 与 previous KLT seed diff=`0`；runtime current endpoint 与 current KLT undistort max/RMS diff=`1.14e-16/1.40e-17`，证明 C0 已是 coherent measured KLT pair。C0/F0 982 candidates exact replay，Acur/Aprev 在保留 measured current/previous absolute anchor、只注入 physical `dq` 时与 F0 max velocity mismatch=`1.03e-14/5.04e-15 m/s`、aggregate RMSE/P95/lag mismatch均为 `<=1.35e-15`，anchor invariance PASS。absolute endpoint error RMS≈`7.52/7.50 px`，common-mode RMS=`7.51 px`、endpoint-error cosine mean=`0.99364`，而真正 `dq_measured-dq_physical` 仅 `0.49995 px RMS / 0.77310 px P95`、differential/common RMS ratio=`0.06658`。因此当前 blocker正式收敛为 two-frame differential-flow error。targeted regression=`4/4 + 2/2 + 4/4 + 12/12 PASS`；fresh workspace=`558 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_SEMANTICS_DIFFERENTIAL_ERROR_DIAGNOSIS.md`](../results/INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_SEMANTICS_DIFFERENTIAL_ERROR_DIAGNOSIS.md)。
- Detector-vs-KLT differential-flow diagnosis 随后按 plan `4da68cb` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL`。982/982 origins、15536/15536 accepted tracks完成 exact marker/corner identity match，missing/duplicate/undistort/solve failure全0；C0/F0 exact replay且 F0 positive control仍 PASS。C0 seed-to-KLT measured-vs-physical differential=`0.49995/0.77310 px RMS/P95`，D0 detector-to-detector反而恶化到 `0.56038/0.92302 px`、ratio=`1.12088`。D0 deck-velocity RMSE/P95/worst=`0.13250/0.20755/0.14864 m/s`，相对 C0 `0.12824/0.20231/0.14544 m/s`同样恶化，absolute/material gates均 FAIL。因此 KLT propagation不是主 blocker，current KLT endpoint保留。targeted regression=`5/5 + 6/6 + 4/4 + 2/2 PASS`；fresh workspace=`559 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_FLOW_DETECTOR_VS_KLT_DIFFERENTIAL_FLOW_DIAGNOSIS.md`](../results/INSTANTANEOUS_VISUAL_FLOW_DETECTOR_VS_KLT_DIFFERENTIAL_FLOW_DIAGNOSIS.md)。
- Current-anchor relative-motion re-anchoring diagnosis 随后按 plan `172daa1` 只读同一 qualified `combined_s1`，冻结 `INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL`。C0/F0 predecessor exact replay，15536 endpoint pairs、current KLT anchor max mismatch=`1.14e-16`，C0/F0/R0 coverage=`100%`且 transform/projection/solve failure全0。absolute F0 measured discrepancy=`0.49995/0.77310 px RMS/P95`；R0 以 current measured KLT + runtime PnP 3D点为严格 anchor，仅导入 native-GT frame-pair deck/camera relative motion后降到 `0.39291/0.61624 px`，R0/F0 ratio=`0.78591`、decrease=`0.10703 px`，frozen differential material gates均 PASS。R0 deck-velocity RMSE/P95/worst=`0.06361/0.10839/0.07239 m/s`，优于 F0 `0.07322/0.12083/0.08787 m/s` 且 absolute/material gates全部 PASS。因此 absolute physical endpoint oracle 的 alignment bias 对此前 differential diagnosis 有 material 污染；在定位 offline camera/deck/Board absolute projection alignment 前，不应据 absolute endpoint residual选择 production visual-flow architecture。targeted regression=`5/5 + 5/5 + 4/4 + 4/4 PASS`；fresh workspace=`560 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved rigid held-out未访问、production/下降权限未改。完整证据见 [`INSTANTANEOUS_VISUAL_FLOW_CURRENT_ANCHOR_RELATIVE_MOTION_REANCHOR_DIAGNOSIS.md`](../results/INSTANTANEOUS_VISUAL_FLOW_CURRENT_ANCHOR_RELATIVE_MOTION_REANCHOR_DIAGNOSIS.md)。
- Absolute projection deck-camera relative-pose decomposition 随后按 plan `d799f0e` 只读同一 qualified `combined_s1`，冻结 `ABSOLUTE_PROJECTION_RELATIVE_TRANSLATION_DOMINANT`。982 origins与15536 identities全覆盖，current endpoint semantic max mismatch=`1.14e-16`，native-GT frame gate与 G0 KLT predecessor `7.5012799095 px RMS`均 PASS。G0 detector RMS/P95=`7.50152/13.05737 px`；R0只换 runtime PnP relative rotation仍=`7.52137/13.09965 px`、material FAIL；T0只换 runtime PnP relative translation即降到 `0.40894/0.60768 px`、T0/G0=`0.05451`、decrease=`7.09259 px`、material PASS；P0 full runtime=`0.39350/0.59070 px`且 positive control PASS。GT-vs-PnP relative translation norm RMS=`0.245844 m`，其中 z=`0.245740 m`、x/y仅约`5 mm`，故 absolute alignment blocker明确收敛为 deck-camera relative-z origin contract而非 rotation。targeted regression=`5/5 + 5/5 + 5/5 + 4/4 PASS`；fresh workspace=`561 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved held-out未访问、production/下降权限未改。完整证据见 [`ABSOLUTE_PROJECTION_DECK_CAMERA_RELATIVE_POSE_DECOMPOSITION.md`](../results/ABSOLUTE_PROJECTION_DECK_CAMERA_RELATIVE_POSE_DECOMPOSITION.md)。
- Deck-camera relative-z origin contract audit 随后按 plan `a234c9e` 只读同一 qualified `combined_s1` 与已提交 source/config/model，冻结 `DECK_CAMERA_RELATIVE_Z_UAV_BODY_ORIGIN_MISMATCH_DOMINANT`。982/982 origins全覆盖，native relative-z predecessor=`0.2457403324 m RMS` exact replay，camera extrinsic `0.14 m`、legacy `uav_body_offset_model=0.24 m`、marine deck offset `1.8 m` 与 Board plane `0.002 m` 静态契约均 PASS。native-vs-legacy UAV body z difference RMS/P95/max=`0.238169/0.239928/0.239999 m`，orientation RMS仅=`0.000155 rad`；相同 camera extrinsic 后 camera-origin z difference仍=`0.238168 m RMS`。native pose relative-z 对 PnP误差=`0.245740 m RMS`，legacy project body pose后仅=`0.006296 m RMS`，UAV-origin material attribution PASS；Board-plane contribution仅=`0.001978 m RMS`、material FAIL。因此当前 absolute physical oracle 的 pose-origin语义错误已定位到 native GT odometry pose-origin 与项目 body/base_link contract不一致；native GT velocity/twist资格化本身不因此失效。targeted regression=`5/5 + 5/5 + 9/9 PASS`；fresh workspace=`562 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved held-out未访问、production/下降权限未改。完整证据见 [`DECK_CAMERA_RELATIVE_Z_ORIGIN_CONTRACT_AUDIT.md`](../results/DECK_CAMERA_RELATIVE_Z_ORIGIN_CONTRACT_AUDIT.md)。
- Offline GT pose-origin alignment + oracle re-qualification 随后按 plan `757876d` 只读同一 qualified `combined_s1`，冻结 `OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ABSOLUTE_ORACLE_SUPPORTED_DOWNSTREAM_REQUALIFICATION_LIMITED`。固定 model-derived `r_OB^B=[0,0,-0.24] m` 后，aligned-native vs legacy body pose norm RMS=`0.000186 m`、z RMS=`6.74e-6 m`、orientation RMS=`0.000155 rad`、coverage=`100%`，alignment contract PASS；aligned absolute detector projection=`0.78862/1.16248/0.79309 px RMS/P95/worst` 且 runtime-PnP positive control=`0.39350/0.59070/0.40223 px`，aligned-vs-PnP translation norm RMS=`0.00955 m`，故 corrected absolute physical pose oracle已重新资格化。与此同时 predecessor F0/R0 exact replay后，aligned frame-pair F0/R0 在 982/982 coverage、zero failure、lag=`0` 下分别退化到 `0.12921/0.20528/0.14736` 与 `0.12946/0.20528/0.14758 m/s RMSE/P95/worst`，均未通过冻结 `0.10/0.20/0.12 m/s` gate。因此 native pose-origin绝对语义问题已解决，但 corrected pose geometry 与 camera-twist/velocity reference-point consistency 仍未闭合；native GT velocity/twist资格化结论保持独立，不得把 unaligned pose继续当绝对物理真值。targeted regression=`5/5 + 5/5 + 5/5 + 5/5 PASS`；fresh workspace=`563 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved held-out未访问、production/下降权限未改。完整证据见 [`OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ORACLE_REQUALIFICATION.md`](../results/OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ORACLE_REQUALIFICATION.md)。
- Corrected pose-origin × camera-twist reference-point consistency diagnosis 随后按 plan `3a40acc` 只读同一 qualified `combined_s1`，冻结 `CORRECTED_POSE_TWIST_REFERENCE_POINT_MISMATCH_DOMINANT_AND_REPAIRED_OFFLINE_ORACLE`。native pose FD vs decoded native linear velocity RMSE/P95=`0.02848/0.05103 m/s`，确认 native linear twist对应 model origin `O`；aligned body FD错误沿用 `v_O` 时=`0.09942/0.17883 m/s`，补固定 `R(ω×r_OB)` 后降到 `0.02043/0.03762 m/s`，aligned camera corrected=`0.02497/0.04554 m/s`，Q0 physical/material gates全 PASS。body-origin cross-term RMS/P95=`0.09600/0.17233 m/s`；O->B->C 与 direct O->C camera velocity max mismatch=`4.45e-16 m/s`，solved B0/C0 candidate max mismatch=`4.48e-16 m/s`。982/982 coverage、zero branch failure、lag=`0` 下，aligned F0/R0 从 U0 `0.12921/0.20528/0.14736` 与 `0.12946/0.20528/0.14758` 恢复到 corrected `0.05945/0.10558/0.06822` 与 `0.05943/0.10518/0.06816 m/s RMSE/P95/worst`，全部 frozen quality/material gates PASS。因此 authoritative offline oracle必须同时使用 corrected pose O->B 与 corrected point velocity O->B->C；旧 unaligned F0/R0仅保留历史解释。targeted regression=`5/5 + 5/5 + 4/4 + 5/5 PASS`；fresh workspace=`564 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。reserved held-out未访问、production/下降权限未改。完整证据见 [`CORRECTED_POSE_CAMERA_TWIST_REFERENCE_POINT_CONSISTENCY.md`](../results/CORRECTED_POSE_CAMERA_TWIST_REFERENCE_POINT_CONSISTENCY.md)。
- Corrected physical-flow measured differential re-baseline 随后按 plan `6b59656` 冻结 `CORRECTED_PHYSICAL_FLOW_KLT_MEASUREMENT_NOT_DOMINANT`。corrected P0/R0、aligned detector与 runtime B0 provenance均 replay；KLT-minus-corrected-physical differential=`0.11009/0.23559 px RMS/P95`，detector=`0.28115/0.49267 px`。P0=`0.05945/0.10558/0.06822 m/s`，M0 measured KLT+corrected camera twist=`0.06111/0.10432/0.06839 m/s`，只增加`0.00166 m/s` RMSE，frozen visual material gate FAIL；D0 detector=`0.06732/0.11460/0.07243 m/s`也更差。runtime B0=`0.10572/0.20998/0.12400 m/s, lag=-0.05 s`，RD0=`0.10927/0.21327/0.12994 m/s`且不满足 absolute gate。因此旧 measured-KLT-dominant结论已被 corrected oracle推翻，当前主要差距转为 runtime camera twist/ego-motion 与 corrected physical camera twist之间的约`0.0446 m/s` RMSE gap；detector replacement关闭。reserved held-out未访问、production/下降权限未改。完整证据见 [`CORRECTED_PHYSICAL_FLOW_MEASURED_DIFFERENTIAL_REBASELINE.md`](../results/CORRECTED_PHYSICAL_FLOW_MEASURED_DIFFERENTIAL_REBASELINE.md)。
- Corrected-oracle runtime camera-twist decomposition 随后按 plan `398d87b` 冻结 `CORRECTED_CAMERA_TWIST_LINEAR_DOMINANT`。固定 measured KLT + runtime PnP geometry 后，B0=`0.10572/0.20998/0.12400 m/s`；L0 corrected linear-only=`0.06316/0.13490/0.07019 m/s` 且 absolute/material PASS，A0 angular-only=`0.10447/0.17433/0.12237`、R0 rotation-only=`0.10445/0.20786/0.12117 m/s`均不 material；LA0/LR0的通过来自已 dominant 的 linear 子通道，AR0 FAIL，C0 full corrected=`0.06111/0.10432/0.06839 m/s`。direct runtime-vs-corrected camera linear horizontal error RMS/P95=`0.08300/0.12899 m/s`，明显大于 angular `0.01158/0.02272 rad/s`与 rotation `0.01902/0.03360 rad`。因此剩余 blocker明确为 runtime current camera linear-velocity source。reserved held-out未访问、production/下降权限未改。完整证据见 [`CORRECTED_ORACLE_RUNTIME_CAMERA_TWIST_DECOMPOSITION.md`](../results/CORRECTED_ORACLE_RUNTIME_CAMERA_TWIST_DECOMPOSITION.md)。
- Corrected-oracle runtime camera linear-velocity source re-qualification 随后按 plan `130a349` 冻结 `CORRECTED_CAMERA_LINEAR_RECORDED_RUNTIME_SOURCES_LIMITED`。VO0/VLP0 corrected source RMSE/P95分别=`0.08300/0.12899` 与 `0.08319/0.12713 m/s`，coverage=`100%`、future-use=`0`，两者都仅因 source RMSE > `0.08 m/s` gate而 FAIL；measured-KLT deck branch VO0=`0.10572/0.20998/0.12400 m/s, lag=-0.05 s`、VLP0=`0.10598/0.20998/0.12365 m/s`，同样 FAIL，且 VLP无 material improvement。L0 corrected physical linear positive control继续强 PASS=`0.06316/0.13490/0.07019 m/s, lag=0`。因此不能通过简单 VO→VLP source switch解锁 held-out，下一步必须设计最小 runtime-only causal camera linear-velocity estimator。reserved held-out未访问、production/下降权限未改。完整证据见 [`CORRECTED_ORACLE_RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_REQUALIFICATION.md`](../results/CORRECTED_ORACLE_RUNTIME_CAMERA_LINEAR_VELOCITY_SOURCE_REQUALIFICATION.md)。
- Tracked Board optical-flow deck-velocity offline evaluator 随后按 plan `0cb75f4` 实现并在 frozen `combined_s1` design 上正式冻结 `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。runtime-only candidate=`983/984=99.8984%`，future image/odometry usage=`0/0`，KLT/plane/rank/condition/solve failure=`0/0/0/0/0`；FB error P95/max=`0.00803/0.02026 px`、scaled condition P95/max=`3.779/12.927`、source age P95=`18 ms`、exact previous-pixel residual P95=`0.22319 px`。但 GT 后置 scoring 的 horizontal velocity RMSE/P95=`0.172329/0.299951 m/s`、best lag=`+0.10 s`、worst 5-block RMSE=`0.185425 m/s`，因此 accuracy/timing/stability gate FAIL。首个 scoring invocation 仅暴露 percentile API probability-scale bug（`95.0` 应为 `0.95`），已用 regression 锁定并更正，未改变任何 candidate/gate。design FAIL 后 held-out 未访问；production source、DeckMotion、Landing Window、SITL 与下降/contact均未修改。targeted regression=`12/12 PASS`；同步后的 fresh 全工作区回归=`542 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_QUALIFICATION.md`](../results/TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_QUALIFICATION.md)。

固定正倾角的成功不能外推到负倾角、动态 `rollpitch` 或 `combined`。

因果 VehicleOdometry 线速度外推已按 plan `2b4b1f2` 完成并冻结 `CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_NOT_SUPPORTED`。固定 E3/E5/E9 均为 100% coverage、future-use=0，但 corrected camera source RMSE 为 `0.08360/0.08375/0.08423 m/s`，均高于 H0 `0.08300 m/s` 及 `0.08 m/s` 门。甲板速度 P95 虽降至约 `0.199 m/s`、best lag恢复为 0，RMSE和worst-block仍超过 `0.10/0.12 m/s`；selected candidate为空。仅使用已冻结 combined design Bag，未访问 rigid held-out、未修改 production。补齐非法角速度拒绝与独立 N 样本历史选择后，完整评分 JSON 与原评分逐字段一致；全新 build/install 隔离构建和全仓测试为 `568 tests, 0 errors, 0 failures, 0 skipped`。完整证据见 [外推资格化结果](../results/CAUSAL_VEHICLE_ODOMETRY_LINEAR_VELOCITY_EXTRAPOLATOR_QUALIFICATION.md)。

因果相机线速度平滑/融合资格化已按计划 `34cd261` 完成：M3/M5/M9/F0 coverage均100%，source RMSE分别为 `0.08317/0.08505/0.09359/0.08294 m/s`，均未通过 `0.08 m/s` 门；VO/VLP误差相关约 `0.991/0.993`。冻结 `CAUSAL_CAMERA_LINEAR_SMOOTHING_FUSION_NOT_SUPPORTED`，四个候选下游按规则未运行，未访问rigid held-out、未修改production。H0/L0与corrected reference-point replay通过；全新隔离构建及全仓测试 `569 tests, 0 errors, 0 failures, 0 skipped`。见 [资格化结果](../results/CAUSAL_CAMERA_LINEAR_VELOCITY_SMOOTHING_FUSION_QUALIFICATION.md)。

瞬时视觉相对速度R0已按plan `5a5f9f9` 通过固定combined design资格化：982/982 origins，relative RMSE/P95/worst-block=`0.06397/0.13773/0.07118 m/s`、best lag=0，candidate failure/future-use=0。R0直接使用measured-KLT瞬时相对twist及相机杆臂，不输入绝对VO/VLP线速度；R0与B0减同源body velocity的消去误差max=`4.48e-16 m/s`，B0/L0及corrected reference-point回放PASS。冻结 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_DESIGN_SUPPORTED`；尚未held-out或production，不能外推成readiness或下降能力。image-receipt端到端延迟因时钟未对齐明确NOT_MEASURED；同数据诊断修正复核后所有精度不变。隔离构建及全仓测试570项通过。见 [结果](../results/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_QUALIFICATION.md)。

瞬时视觉relative evaluator新增显式default-off `--held-out`入口，要求rigid_body_motion seed1、clean marine manifest及raw/native-GT采集门通过后才评分；上游retention>=99%、accepted origins>=500，保留原relative精度门。R0恢复函数与design提交逐字一致，既有design JSON分类回归通过，新增manifest/支持率/早停检查。该变化仅用于离线独立数据资格化，不新增production订阅或控制输出。

瞬时视觉relative source完成一次prospective rigid-body held-out：clean generation/evaluation commit `23325f5`，marine rigid_body_motion seed1、7 m安全高度、30 s追踪记录。原始传感器/native-GT及episode Safety/Planar/false-open均PASS，descent/contact/NAV_LAND/Disarm全0。994/994 origins及upstream retention=100%，R0 relative RMSE/P95/worst-block=`0.06894/0.14736/0.07980 m/s`、best lag=0、failure/future-use=0；corrected reference-point及逐origin消去通过。冻结 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_SUPPORTED`。该结果未接管控制，online window仍0 open；端到端延迟NOT_MEASURED。隔离构建与全仓570 tests通过。见 [独立资格化](../results/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_QUALIFICATION.md)。

瞬时视觉relative twist的ROS-free C++核心随后按plan `ffcbf12` 完成：复用OpenCV SVD，在detector求零gyro相机旋转系twist，再用原角速度/杆臂恢复R0。固定design982与prospective rigid994个origin全部有效；C++对Python水平差异max分别`8.53e-15/1.06e-14 m/s`，relative精度及best lag=0均保持，冻结 `VISUAL_RELATIVE_TWIST_CPP_STAGING_PARITY_PASS`。隔离三包构建与575 tests通过。没有改动PnP/KLT前端、ROS回调、MPC或安全门；端到端时序与在线source覆盖仍未验证。见 [C++等价性结果](../results/VISUAL_RELATIVE_TWIST_CPP_STAGING_PARITY.md)。

## 13. Runtime Control Ownership Contract

2026-09-18 已在主目录验证 ROS-free `RuntimeControlOwnershipStateMachine`，它是唯一 ownership 状态真源，仅产生离线状态、意图和资格结果，不携带可发布命令。结论为 **OFFLINE_RUNTIME_CONTRACT_PASS**，同时 **RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED**。该模块未接入 production 节点，不发送 PX4 rate/thrust command，不切换 PX4 mode，不实现 NMPC。

已冻结的状态契约：

```text
IDLE
APPROACH_CONTROL
TERMINAL_READY
HANDOVER_REQUESTED
HANDOVER_CONFIRMED
TERMINAL_CONTROL
ABORT
EXIT
```

接口约束：

- ownership/requested/observed/local request-result 类型独立；本地 ACCEPTED 不是 PX4 body-rate ACK。反馈解码依据本机固定 VehicleStatus v4 / VehicleControlMode v0，OFFBOARD 本身不能证明 body-rate 激活。
- handover 确认需要请求后严格新鲜的 status/control 双快照；确认后仍无 terminal eligibility，首命令必须通过完整守卫才能 active。
- 旧 normalized thrust/FRD rate 与独立同语义 attitude reference 成对冻结；数值、四元数 q/-q、跳变、时间间隔、epoch/事件顺序和各来源年龄分别验证。全部阈值来自显式 synthetic fixture，不是飞行资格化值。
- evaluate 在没有新命令时检查 deadline/source/command/state/feedback/owner；任何状态的过期 observed 缓存都退为 UNKNOWN。安全故障撤销资格、锁存 ABORT；普通非法事件按契约同态拒绝并留原因，不能概括为每次失败都切 ABORT。
- 独立恢复意图不依赖 terminal solver，POSITION feedback 只置 recovery_confirmed，随后显式确认才返回 APPROACH；EXIT 仅本地关闭，不证明飞行器已恢复。

新隔离目录 `build/runtime_contract_20260918_resume1454/`：继承的 66 case 重跑通过；新增 4 case 先复现失败，再修复；最终 70 case 在普通和 ASan/UBSan 构建通过。包级离线回归为 434 GTest case / 27 CTest target；colcon 原始汇总 461 tests，0 errors/failures/skipped，不能把 461 当作 GTest case 数。Python 实验测试和实时链路均未运行。

[契约与构建入口](RUNTIME_CONTROL_OWNERSHIP_CONTRACT.md)及[本轮验证报告](../results/RUNTIME_CONTROL_OWNERSHIP_VALIDATION.md)记录版本、来源与证据。真实唯一 owner、旧下游输出与 reference 来源、timestamp transport、请求后的真实模式反馈、切换空窗及独立 position recovery 均未验证；本轮不解锁 Q1、终端接管或动态下降/contact。当前 `TrajectorySetpoint` baseline 控制链保持不变。

## 14. Terminal NMPC Offline Implementation Readiness

2026-09-22，A 路线 nominal/offline 准入已冻结为 **`OFFLINE_NMPC_IMPLEMENTATION_READY`**。主 checkout 已登记并验证 ROS-free `ContactRelativeState` 与 `TerminalNominalModel`：状态固定为 10D COM `[p_G^N,v_G^N,q_NB]`，输入为物理 thrust + body-FRD rate，采用 Hamilton quaternion、NED gravity `+z`、FRD thrust `-z`、classical RK4 (`dt=0.05 s`, `N=20`)；G↔B 转换显式保留 `omega × r_BG`，contact/support-point 与单等效接触 impact/capture surrogate 均与冻结问题定义闭合。

同一冻结数学已由 CasADi 3.6.7 生成 C：`w∈R70 -> y∈R186` 及 dense `186×70` Jacobian，并由独立 C++ generated-model test 与 nominal reference 比较、以 central finite difference 验证导数。真实 acados v0.4.0 commit `43354449192aa51557abda37d1bc17d907077354` 已完成 `DISCRETE + SQP + GAUSS_NEWTON + PARTIAL_CONDENSING_HPIPM + MERIT_BACKTRACKING` codegen/build 和 C++ solver smoke；cold/warm/repeated/perturbed solve、nonfinite pre-solver rejection 与 deliberately contradictory terminal constraints 均已覆盖。smoke solve time 只证明工具链可运行，不构成 production realtime qualification。

当前参数证据仍为 **`SYNTHETIC_DEVELOPMENT`**，真实组合机继续保持 `COMPOSITE_VEHICLE_DYNAMICS_NOT_QUALIFIED`。A PASS 不推导 B/C PASS，以下状态保持不变：

```text
RUNTIME_PX4_OWNERSHIP_NOT_VERIFIED
TERMINAL_PX4_INTERFACE_NOT_QUALIFIED
DYNAMIC_DESCENT_CONTACT_NOT_AUTHORIZED
U_terminal^qual = EMPTY
```

以上是 2026-09-22 的数学/工具链实现准入，不等于完整 landing solver 已通过闭环验收。详细历史准入证据见 [TERMINAL_NMPC_IMPLEMENTATION_READINESS](../results/TERMINAL_NMPC_IMPLEMENTATION_READINESS.md)；当前未完成任务只在 [NEXT_DEVELOPMENT_PLAN](../plans/NEXT_DEVELOPMENT_PLAN.md#10-当前授权下一任务) 维护。

### 14.1 Terminal NMPC synthetic closed loop：2026-10-11 实测状态

该冻结N20轮单一配置为 **`TERMINAL_NMPC_CURVATURE_GUARD_NUMERIC_QUALIFIED`**：EXACT/cond_ric0/标准PROJECT backing/tol1e-8，加统一的每SQP可行方向曲率guard，已同时通过原ROLLPITCH、冻结HEAVE、六场景、消融和history门。guard ON全部16/16 CTest通过（14/14 landing门，另legacy/scalar）；默认GN配置和guard默认OFF保持，默认构建仍不能宣称完整闭环合格。

本轮42/42 GTest、48/48 Python；新安全包级487/487 GTest、29/29 CTest，独立ownership70/70。独立NumPy核验331条事件记录通过，包含两次24-case数学fixture、零solve样本和35个记录的实际solve中的282次callback，不能把callback当QP次数或把重复fixture当独立实验。

该轮结束时为 **`TERMINAL_NMPC_FULL_DURATION_CLOSED_LOOP_NOT_VERIFIED`**：五个可行reference只运行3周期/.15s，消融2周期/.10s；实际gap仍约.023–.024m，尚未实际触地。下一任务是固定绝对终端时刻的完整离线演练与独立连续plant评价。证据根为`build/terminal_nmpc_curvature_guard_qualification_20261011/`。真实PX4、校准预测、接触/反弹和完整baseline对照仍未验收，既有禁令和`U_terminal^qual=EMPTY`保持；未stage/commit/push。

每个capsule保留native PROJECT opts/memory并独立安装/恢复callback，无全局map/TLS。每次callback读取当次原H+LM/A/B，固定delta-z0构造80维TᵀHT；lambda_min>rho时不写QP，其余分支调用native PROJECT并核验修改后曲率。rho=64*eps*80*max(1,||TᵀHT||inf)是预注册数值不确定性预算，不能宣称严格总误差界。异常不穿越C栈，即使真实backend raw0也语义拒绝、清history、无candidate；外部诊断异常也按同合同退出。

同库guard OFF对照为30/32 GTest、48/48 Python、11/13 landing CTest；原ROLL prefix1 raw4/target未到达，完整CTest exit8。guard ON为42/42、48/48、14/14，完整16/16 exit0，不能使用对照失败替代或拼接ON结果。已验证的初始39路径绑定、生成数学、Hessian和cond0不重写；旧condensing三臂结果见[历史报告E节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)。

35个记录的实际solve完整请求mean=19.406ms、P95=27.193ms、P99=29.440ms、max=30.356ms，含guard和candidate validation；只满足原1s离线开发门，不构成50ms最坏执行时间或生产实时资格。缓存Hessian明确是post-regularization+LM，原H只在callback before/独立zero evaluation中核验。冲击代理由实际推进状态计算，仍不是实测碰撞/反弹。

完整命令、配置、exit、PID、SHA和保护索引见[报告F节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)、[指南§11](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)和[NEXT §10](../plans/NEXT_DEVELOPMENT_PLAN.md#10-当前授权下一任务)。A的数值资格不推导B/C准入；真实执行模型/ownership/interface、uncertainty校准及动态下降限制保持。

### 14.2 固定终端时刻完整名义precontact闭环：2026-10-11

当前离线状态为 **`TERMINAL_NMPC_FIXED_T_PRECONTACT_CLOSED_LOOP_QUALIFIED`**：固定绝对终端时刻、N20→1的五个原可行场景均完成20次控制和完整1秒，独立连续plant的实际path39、terminal42、raw gap与数值区间包络通过。沿用EXACT/cond_ric0/PROJECT backing/tol1e-8及统一曲率guard；默认GN、guard默认OFF和BL0/BL1/BL2冻结基线保持。

本轮原42/42与新增22/22 GTest、48/48原Python门通过；22个不同CTest包装在原回归/plant/完整场景三个阶段全部通过，其中新增22包含21例主阶段与3call模式/T失效补充门1例。安全包级487/487 GTest、29/29 CTest，独立ownership70/70、1/1通过。allN零solve数学162/162、故障1029/1029；177条实际backend记录的2100有效曲率事件通过独立NumPy复核，7个注入失败事件单列。

完整四消融实际3/4到达precontact包络；A-CP在0.25秒raw2/NOT_CONVERGED，无失败命令或plant推进。所有完整场景请求含失败的max=270.373ms，只满足1秒离线开发门。当前证据根为`build/terminal_nmpc_full_duration_20261011/`；真实触地/碰撞/反弹、预测校准与窗口任务链、真实PX4和完整冻结baseline对照仍未完成，下一任务为独立接触可行窗口与四态离线模块。`U_terminal^qual=EMPTY`及既有运行禁令保持，未stage/commit/push。

新request可选固定绝对T；原21输入节点全部验证，仅有效前N+1进入问题。每次N变化另建capsule/guard，cond_N=min(N,5)、每步仍.05；固定T的warm精确移位旧u[k+1]并从实际x0 reroll，dual不跨新capsule。模式/T变化无需显式reset即cold；N20原binary/JSON完整身份门保留，fixed模式拒绝旧binary编码以免丢字段。

独立C++连续plant采用.005反馈小步，.0025 replay及long-double解析ZOH作对照，完整场景共有1825实际samples/1650interval。独立Python不导入repo代码，重算deck/contact/path39/terminal42/区间界与两种积分参考；最大geometry/margin差3.5527e-15、interval差2.2204e-16。实际五场景末端最小support gap=2.718–4.163mm，最小数值区间界≥2.656mm；只有PRECONTACT_ENVELOPE_REACHED，仍未碰撞。区间包络明确未有形式化roundoff证明，不是校准安全概率。

完整场景167requests（含证书和失败）、166backend、165commands；whole-request mean/P95/P99/max=14.406/69.537/227.756/270.373ms，backend单列。A-CP只保留.25秒actual prefix，actual_terminal=null；不能以消融wrapper通过说四消融都成功。相关命令、源码/链接SHA、XML、失败和保护索引见[报告G节](../results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)与[指南§12](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

## 14.3 接触不确定集合点检查的已验证实现

2026-10-11，`CONTACT_UNCERTAINTY_POINTWISE_IMPLEMENTATION_VERIFIED`。新增ROS-free ContactUncertaintyTightening，通用NED位置/速度、SO(3)姿态、本体系角速度球与显式时间/运动界收紧原path39/terminal42，覆盖四足、杆臂/材料速度、控制历史slew、有效质量及冲击代理。物理参数仍SYNTHETIC_DEVELOPMENT，真实来源/联合覆盖/执行残差未获资格；函数不返回控制，不产生COMMIT。mean单位范数追加64epsilon门，原solver门未改；负或未数值分辨margin拒绝，下界不裁剪。

新12/12 GTest、独立200+20组mean/11,000扰动/1,440单调/200零集合通过，最大公式差1.4211e-13；新隔离3/3 CTest与包级499/499 GTest、30/30 CTest通过（package含相同12例，不叠加）。只读旧完整时段1,935候选节点/1,825actual点，共11,280集合行；三条原不可行envelope INVALID保留，其余逐项最大差7.55e-15。五个原可行场景actual点零/小集合通过，大集合全部拒绝。A-CP原.25s失败保留；A-PRED原物理成功仍保留，但零/小集合的新数值分辨门拒绝精确控制边界，不能冒称全消融robust成功。

该结果是点集合实现与只读集成，未证明连续robust路径、窗口、实际触地或安全概率。新solve/command/plant advance均0；原名义fixed-T全1秒与solver数值事实仍见§14.2。新RUN=`build/contact_uncertainty_tightening_20261011`，真实命令/失败/保护详见[报告](../results/CONTACT_UNCERTAINTY_TIGHTENING_VALIDATION.md)、[理论](CONTACT_UNCERTAINTY_TIGHTENING.md)和[指南§13](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。下一步为trusted-source/连续tube/可达性与validated witness/四态任务离线链；校准H=0、PX4/接触和既有禁令保持。

## 14.4 接触预测输入守门与区间时间传播的已验证实现

2026-10-11，`CONTACT_PREDICTION_INPUT_AND_TIME_TUBE_VERIFIED`。新增ROS-free ContactPredictionGuard复用DeckMotionPredictionPoint和已验point tightening；位置显式local NED或预测t0冻结body-origin B，后者仅加p_B及其位置半径，deck自身NED velocity不加UAV velocity。NED omega转各自deck坐标球时加入`2sin(theta/2)||omega_N||`；不使用旧heuristic trusted作为资格。完整packet校验四required渠道、全部suffix、mean/bounds/envelope、source traceability、age/时序/clock/epoch/sequence；深复制缓存，reset递增generation，source/witness必须同generation/sequence。失败无输入payload及NaN margins；clock异常latch到显式reset，不能沿用旧预测。

请求整个[a,b]连同clock/contact-time残差须位于每个H和实际points coverage内，拒绝stale和H=0，不用正容差扩大H。实际时间差连同匹配预算内的anchor差额完整传入旧core，deck placeholder被替换。Accepted只表示显式offline known-synthetic输入及数学合法，负/未分辨margin仍拒绝；所有runtime与empirical marginal资格均拒绝，runtime_qualified=false，真实joint/execution scope=EMPTY。没有production adapter/控制发布，真实时钟映射/PX4未验证。

25/25新GTest（含162组purpose/channel组合）、原tightening12/12；独立240mean/7,200联合扰动/720单调/18拒绝参考通过，mapping最大差0、point公式差6.8212e-13。隔离4/4 CTest、包级524/524 GTest与31/31 CTest通过（colcon555=524+31，重复用例不累加）。只读旧六场景/四消融含1,935候选与1,825actual点、2个null/证书记录，共11,280集合行：66个candidate endpoint严格超H、原25m/s deck超过5m/s envelope的1点均无payload，剩余11,079行逐项独立复核最大差7.5495e-15。超H余差2.2760e-14或4.5519e-14s保持拒绝，未扩大H或改旧输入。

五原可行场景及A-FULL/A-ATT actual零/小集合点门通过、大集合拒绝；candidate各8点超H，不能据此宣称完整窗口通过。A-CP保留原.25s/raw2失败，actual prefix不是terminal；A-PRED原名义成功保留，新余量门仍拒绝边界。单个envelope/actual采样点并非整段连续robust证明；packet历史时间资格由新显式synthetic构造，未验证production校准/延迟。新增solve/command/plant advance=0，未重跑旧acados，旧资格由七RUN/hash保护保持。新RUN=`build/contact_prediction_contract_20261011`，理论/构建/首次失败/真实日志见[报告](../results/CONTACT_PREDICTION_CONTRACT_VALIDATION.md)、[理论](CONTACT_PREDICTION_CONTRACT.md)与[指南§14](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。下一步是连续coverage、必要可达性与same-T validated witness、四态完整任务及冻结baseline公平对照；校准H=0/PX4/接触及既有禁令保持。

## 14.5 连续接触前路径覆盖的已验证数值实现

2026-10-11，`CONTACT_APPROACH_NUMERICAL_COVERAGE_VERIFIED`。新增ROS-free ContactApproachCoverage，消费已验guard的完整同source ZOH plan，严格≤256 cells/每cell≤0.05s，绑定entry/previous、hold序列/两侧控制、state/source连续性及最后hold内的terminal anchor/球/完整接触时域。RK4均值端点沿原1e-10对照门；每足geometry用端点集合减M*h²/(8scale)，SO3用最近端点Lipschitz，完整terminal由guard实际传播。新h/M正项outward及下界downward，固定数值分辨门不改。输出valid与path/terminal feasible分离；失败NaN/无partial，runtime/formal两资格均false，不返回控制或COMMIT。适用显式known-synthetic共同phase/ZOH schedule，不覆盖任意clock drift/真实PX4执行。

23/23新GTest、原guard25/25/point12/12；独立160计划/9,600内部joint样本/1,008单调/10拒绝，通过3,504新scalar Decimal严格h/M包络。最终隔离5/5 CTest；包级547/547 GTest、32/32 CTest（raw579=547+32，同例不累加）。开发/历史公式最大差3.5527e-14/5.4401e-15；90位Decimal检查仅新scalar算术，旧SO3/Eigen/libm/ODE无总roundoff证明，不能声明formal安全或校准概率。

只读原六场景/四消融495组candidate+27 actual计划，共522；51可合法评价、471因原absolute-double cell=0.05000000000006821s超严格0.05s拒绝，无payload，源时间未改。剩余24组N1候选path全部不可行，无联合正余量前瞻witness；原66个严格H拒绝保持。actual有1,650个原记录正时长cells×三集合，新显式whole-origin synthetic packet只扩大wire映射/数值输入球，不是live预测资格。五原可行场景及A-FULL/A-ATT完整1秒actual零/小集合path与terminal通过、大集合拒绝；A-CP原.25s/raw2失败前缀terminal不通过，A-PRED原名义成功保留但新path数值余量拒绝，INFEASIBLE仍零command证书。全部4,974个历史cell通过独立formula/Decimal核验；actual只读包络不是prospective witness或新闭环。

新solve/command/plant advance均0，没有重跑旧acados；八个旧RUN及默认配置/冻结基线/全部范围外dirty和index不变。新RUN=`build/contact_approach_coverage_20261011`，前置合同、首次PASS归档、精确日志/退出码/SHA、保护和资格见[报告](../results/CONTACT_APPROACH_COVERAGE_VALIDATION.md)、[理论](CONTACT_APPROACH_COVERAGE.md)与[指南§15](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。下一步为前瞻候选细分/一致时间、必要reachability与same-T/source正余量witness，再到四态完整离线链/冻结baseline评价；runtime joint/execution仍EMPTY、真实H=0，PX4/正式采集/接触禁令保持，最终GOAL未完成。

## 14.6 前瞻候选控制rollout与联合球传播的数值证据

2026-10-11，`CONTACT_CANDIDATE_ROLLOUT_NUMERICAL_WITNESSES_VERIFIED`。新增ROS-free ContactCandidateRollout从当前COM state连续RK4积分held controls，SO3/body-rate/推力误差产生区间加速度误差并累计p/v球，不在coarse节点reset/缩球。actual previous/其球及切换两侧完整绑定；显式dense forecast网格≤256points、cell≤0.01s、≤20holds，覆盖原guard/连续/terminal全部门才暴露plan。负余量保留、失败无partial；无solver/history/command/plant或COMMIT，runtime/formal资格均false。适用known-synthetic ideal held-control/共同phase模型，数值eta1e-10/步不是formal ODE证明。

18/18新GTest、原coverage23/guard25/point12回归、最终隔离6/6 CTest、包级565/565 GTest及33/33 CTest（raw598，同例不重复累加）。独立100开发请求含20完整1s、9,920 joint端点draw、300单调/8拒绝；Decimal严格半径/h/M与解析ZOH5,140开发steps/53,100历史steps通过。新历史解析p/v/theta最大差6.7630e-14/1.9080e-14/9.4403e-17，全部在已提供数值球内；旧point/libm/global ODE资格仍无formal证明，不声称概率。

只读345历史源文件：165原成功candidate controls×三球产生495个新前瞻rollout，全部合法计算；原两个null/证书无rollout，原471严格cell与66严格H拒绝保留。新source协议保持原wire切换时刻/u/x0/physical/previous，十等分future forecast在wire时间独立解析生成、tau=wire-origin、H1/原epoch/request_sequence，fresh guard每row G1，未使用actual未来state。原initial/dynamics/history沿1e-8独立核对，新与原coarse mean最大差6.4285e-10实际记录；原request/z/source不修改，旧拒绝不改写PASS。

五原可行场景及A-FULL/A-ATT各20个request的新完整后缀零/小球path+terminal正余量通过，大球全部拒绝；A-CP五个原成功candidate全部不获新full-contact资格，原request5 .25s/raw2/null失败不变。A-PRED新零/小球只有11/8个后缀通过，原actual名义成功保留；INFEASIBLE仍零command证书。151/148/0为重复/条件记录，不能当独立着陆成功率或四态任务成功率。新solve/command/plant advance=0、未新闭环；原NMPC实际资格见§14.2，真实触地/反弹/稳定性未证。

新RUN=`build/contact_candidate_rollout_20261011`；前置合同、首次注册失败/首次PASS、强化原动态/history与source关联后最终复现、真实日志/退出码/SHA、九个旧RUN/index/范围外dirty保护见[报告](../results/CONTACT_CANDIDATE_ROLLOUT_VALIDATION.md)、[理论](CONTACT_CANDIDATE_ROLLOUT.md)与[指南§16](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。本节rollout不单独证明same-result/T/source/generation绑定；该实例绑定和必要reachability的后续实现见§14.7，window/four-state/full新offline链/冻结baseline公平对照仍未完成，runtime joint/execution=EMPTY、真实H=0，PX4/接触/正式采集禁令保持。

### 14.7 同请求终端候选绑定与必要可达性（2026-10-11）

当前 **CONTACT_TERMINAL_REQUEST_BOUND_WITNESSES_VERIFIED**，仅known-synthetic ideal-rate offline。新增单线程ContactTerminalCandidate独占solver/guard，deep-copy同request/packet，原实际VALIDATED/raw0、同N/fixedT、重验原candidate及完整rollout path39/terminal42正余量后才保存私有witness；外部result无晋升接口，失败clear history/witness，公开diagnostics无candidate。coarse source严格同值/同绝对时间，source sequence与request sequence分离，完整不可变packet可复用不同请求/T；同seq payload变更/回退拒绝。view精确绑定全部当前state/previous/误差球/physics/whole界/phase/time/request/source/generation/T；任何物理now推进即撤销，不证明延迟采用/PX4唯一控制权。

必要筛选以原30N box/0.01m gap上界和支持点杆臂推导capture可达球，严格分离才排除，不能单独COMMIT。23/23新GTest（22主入口+1相邻history补充）、6/6 standalone主门及最终独立参考补充，独立400 Decimal/8,000解析draw/1,600单调通过；原NMPC22门（固定ROLL/冻结HEAVE/warm-cold-reset/六场景/消融/完整名义precontact）及安全包565/33回归通过。五scene small完整1s正witness、同source T1/.95双请求通过；原保守ROLL两拒绝、COMBINED large球coverage拒绝、short实际失败/infeasible无backend保留。首次三失败及view变化五反例先复现再修复，原失败输入不改成PASS。

13保存evaluate mean/P95/max 17.140/25.518/26.807ms，包括12实际solve；仅1s离线门，非50ms/WCET。binder command/plant=0；旧名义回归actual不代表新窗口任务。无真实joint/执行/时域资格，H0、runtime/formal=false，禁令不变。见[报告](../results/CONTACT_TERMINAL_CANDIDATE_VALIDATION.md)、[理论](CONTACT_TERMINAL_CANDIDATE.md)与[指南§17](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，新RUN build/contact_terminal_binding_20261011。


### 14.8 有限接触机会、四态任务与完整离线precontact（2026-10-11）

当前 **CONTACT_WINDOW_TASK_OFFLINE_PRECONTACT_VERIFIED**，仅明确known-synthetic/冻结计算物理clock/ideal-rate。ContactWindowTask复用§14.7独占binder实际顺序搜索最多20个精确T，首个正witness停止、不同tick同T迟滞、COMMIT锁T/N递减重求解；无窗口有限WAIT，硬失效清history/无命令→RECOVER，独立恢复意图/反馈/显式ack，manual/clock/mission锁存ABORT。规划与owner资格分开，真实u0及独立reference经原首/后续连续性门；固定owner对象，更换撤销两者，新task接用已有active拒绝。这是串行对象软件契约，不证明实际publisher/PX4唯一权或命令采用。

新22/22 GTest、10/10 standalone（193 GTest及2 Python）、原NMPC22门/65 GTest含legacy1、预检6门与固定ROLL/冻结HEAVE原输入replay、AGENTS symlink/compile_commands安全包565/33回归通过。原5可行场景新完整1.0s各20周期（2独立保持+18真实terminal commands），共90终端命令、10保持、1,000actual samples；原infeasible零command/plant。独立原request/result/source/控权归属/完整plant重放和实际39/42、p/v/R/omega/impact核对最大误差8.116e-12；5例实际precontact足端gap约2.950–5.783mm、采样违反0，未发生碰撞/触地/反弹/settle。恢复控制动作与多机会/错失/公平baseline和新消融尚未集成验收。

101完整API调用mean/P95/max 8.218/21.691/50.289ms；50ms错期1/101，只有原1s离线开发门通过，不称realtime/WCET。首次fixture epoch错配、owner两反例、独立JSON/固定点速度比较失败均保留并先登记修复；原输入/门及已有模块未改。13文件scope、11旧RUN/dirty/index/HEAD/baseline保护一致。runtime/formal=false、真实joint EMPTY/H0，禁令不变。见[报告](../results/CONTACT_WINDOW_TASK_VALIDATION.md)、[理论](CONTACT_WINDOW_TASK.md)、[指南§18](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，新RUN build/contact_window_task_20261011。

### 14.9 多机会、有限等待与独立恢复检查点协议（2026-10-11）

当前 **CONTACT_WINDOW_MULTI_OPPORTUNITY_OFFLINE_PROTOCOL_VERIFIED**，仅明确known-synthetic/冻结计算物理clock/ideal-rate。复用§14.8 task及全部已验依赖，只新增离线protocol/独立参考和standalone登记，算法、默认配置/库、冻结baseline未改。原五场景每完整1s/20周期，WAIT每次真实短T拒绝后绑定1001、两tick迟滞，COMMIT换候选列表仍固定T/N递减。EMPTY/候选漏列负例均0.5s预算退出，独立missed audit正witness不回注task；人工/OOD/固定T耗尽共5stop事件0命令/0推进，positive gap不宣称DONE。

新7/7 GTest、12/12完整门（200 GTest+3独立Python）、原NMPC22/22及AGENTS symlink包565/33实际通过。新协议168实际区间/1,680小步=112terminal+36独立approach+20独立恢复；1,096候选状态独立对照，最大误差8.11624e-12，原预算不变。五主场景实际terminal42正、gap2.950–5.783mm（五主场景的总范围），已模拟区间sampled path违反0；ZOH几何数值区间下界最小2.887861mm正，不是全部39维formal连续资格或真实概率。

恢复源请求/post-request POSITION/显式ack事件已真实记录。SOURCE失败停止状态从1000.22 post-feedback检查点执行独立vertical PD完整1s，实际上升88.122mm/path门通过；**1000.2→1000.22切换空窗未模拟**，恢复capture terminal42最小-10.1611保留，不能宣称完整连续任务恢复/PX4 position响应。实际landing/inside-outside contact/false-safe/rebound/settle均未测量（actual touch0）。

153次完整API mean/P95/P99/max=7.550/22.732/29.652/52.576ms，50ms miss1/153；之前通过phase56.582ms miss/首导出失败均保留，1s开发门不等于实时/WCET。10文件范围、12历史树/范围外dirty/index/HEAD保护，runtime/formal=false、真实H0/registry EMPTY及全部禁令保持。[理论](CONTACT_WINDOW_OFFLINE_PROTOCOL.md)、[报告](../results/CONTACT_WINDOW_OFFLINE_PROTOCOL_VALIDATION.md)、[构建§19](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)和RUN actual_facts/qualification_decision为证据。公平baseline、新消融、恢复切换/再规划和真实执行/contact仍未最终验收。

## 15. 安全边界

- 默认 `descent.enabled=false`、final descent disabled。
- `NAV_LAND / Automatic Disarm = 0 / 0`。
- 负固定倾角、动态姿态、combined 和 rigid_body_motion 禁止下降与接触。
- Ground Truth 不得进入控制器、窗口、估计器或状态机。
- `--environment legacy` 仍是默认路径；`--environment marine` 必须显式选择。
- Marine 只允许 GNSS rendezvous、Planar Board/near Marker 视觉捕获、安全高度跟踪和 deck-motion shadow；相对下降、最终下降和任意 terminal-contact stabilization 会在启动前拒绝。Planar Board 实现与诊断本身不构成下降授权。
- Marine 已引入固定版本的 VRX WAM-V visual，并启用 visual-only `WaveVisual` 动态 Gerstner 海面；仍没有 wave-driven vessel dynamics、JONSWAP/PM 船体响应、RAO、Buoyancy、Hydrodynamics、wind、current 或 CFD。`MotionProfile` 仍是唯一 vessel motion source，视觉海浪不能进入控制器或 Ground Truth。
- 非有限 setpoint、非法四元数、无效 PX4 frame 和过期观测必须拒绝。
- 实机自动解锁不属于默认配置；所有自动动作仅面向 SITL 并需显式授权。


### 14.10 原生PX4执行适配的离线草案与未通过参考门

2026-10-11审批通道恢复后，原13文件补丁应用到实际仓库；新增独立float32参考及其前置协议后，共14文件落点。未修改可写目录设置，仓库操作仍通过审批；未stage/commit/push。新证据为build/contact_native_execution_20261011，原/tmp证据只读。只读PX4 PositionControl/ControlMath/AttitudeControl、同源码DTO/default YAML独立host编译，standalone_repository重现原9/9与double FAIL；随后空standalone_float中9/9 GTest和新增float32参考334条通过，最大各字段绝对差2.384185791e-7，未调用native库或使用actual内部输出作为expected输入。原double门5e-5/23条rate/max2.314115334e-4保持FAIL，完整CTest2/3、exit8，整体资格仍未通过。float软件参考通过不能消除原double差异或证明完整误差域。

四段完整2s/160实际区间/1,600小步复现，independent plant max2.220446049e-16低于原1e-10。前三tracking末误差7.017/8.796/14.019mm，recovery上升114.917mm；terminal42均有负margin，landing/contact等未测量。默认参数不等于历史冻结运行参数；physical29.43/COM/ideal-rate是显式synthetic假设，旧task30不改。本轮实际仓库新目录窗口12/12（200 GTest）、NMPC22/22、预检6/6、原ROLL/HEAVE及AGENTS symlink包565/33全部通过；14文件范围外dirty/index/HEAD、13旧树32,556文件、原/tmp4,248 artifacts与PX4状态保护PASS。并行回归负载下完整API max102.090ms、6/153超过50ms，P95=47.223ms；旧52.576/56.582ms失败保留，实时/WCET未qualified。详见[报告](../results/CONTACT_NATIVE_EXECUTION_VALIDATION.md)。正式冻结baseline公平比较/消融、实际PX4采用、联合校准H、50ms/WCET、连续恢复空窗/实际触地仍未验；runtime/formal=false，真实H0，禁令不变。


### 14.11 冻结源码基线桥接与刚体参考点：完整执行参考通过，冷实例门失败

2026-10-11，FROZEN_BASELINE_SOURCE_WIRING_VERIFIED_WITH_COLD_GATE_RETAINED_FAIL，整体acceptance=false。新增test/contact_baseline_offline仅复用原Rule/Relative/PIRMPC classes及native adapter，当前YAML42字段+历史vff=.25生成source profiles，未改冻结算法/参数/默认GN/guard OFF；不是历史完整参数快照。central coordinate_transform新增p/v/a固定杆臂转换，6新用例/原coordinate18、六相关math106全部PASS。180手工原类接线周期、future position/twist边界、bad prediction回退、27 invalid/0 advance验证通过。

15段完整2s=三profile×五scene，600 native调用/6000实际小步；B点反馈正确转换自COM及左极限held omega/alpha0，不把desired q写入actual。独立point/native float/plant最大差1.110e-16/1.490e-8/2.498e-16，各原预算保持；sampled path违规0、terminal6000样本拒绝，未触地。phase schedule是适配tracking/terminal停用测试，不是完整着陆任务。bridge+native P95 .186ms/max3.182ms/miss0，不是NMPC时耗或WCET。

新bridge7/8：真实speed10 QP primal infeasible回退及warm=false通过，但reset后与新实例首命令差1.029164343e-6>原预登记1e-9，门/输入/日志保持FAIL。直接原类相同序列得到完全相同差异、与bridge误差0，原reset保留workspace；未证明具体内部数值原因，未改冻结实现。首次误把dt .025当非法的新增oracle已按独立原类审计更正，保留该输入/改前source与失败，model仍.05。原native9/9及float334 PASS；原double23/max2.314e-4继续FAIL。正常完整CTest8/11、2 FAIL/1依赖Not Run/exit8；直接独立Python复算真实15段exit0，分别报告。

本轮新隔离window12/12（200 GTest）、NMPC22/22、预检6/6、原ROLL/HEAVE及AGENTS symlink包571/33/raw604全部PASS。并行负载下window完整API max53.651ms/2次50ms miss，旧102.090/52.576/56.582ms失败保留。16文件范围外dirty/index/HEAD/PX4、14历史树保护核对见[报告](../results/CONTACT_FROZEN_BASELINE_BRIDGE_VALIDATION.md)及RUN build/contact_baseline_bridge_20261011。整体cold/native资格、完整原任务公平比较/消融、连续恢复handover、实际接口/校准/接触仍未验；runtime/formal=false、真实H0，禁令保持。


### 14.12 校准评分前的数据分离守门

2026-10-11，PREDICTION_DATASET_SEPARATION_GUARD_VERIFIED。现有evaluator formal design/heldout CLI显式registry必填；role/seed/identity/usage及raw db3 SHA在评分前核对，改名跨split/同split复制、已用formal、缺原design evidence、artifact/dataset/registry损坏拒绝；评分中源数据变化不生成calibration。v2设计artifact携带完整design dataset/SHA及使用receipt，旧v1/报告只读，development原诊断入口保留。43既有函数/类与数值门不变，CMake仅登记新Python入口。

新15+原10 Python单测、包内2/2 CTest及AGENTS隔离symlink-build/compile_commands包571 GTest/33target/raw604实际PASS；缺registry实进程退出2、复制raw实进程退出1，两个拒绝output均未创建。仅假opaque元数据与mock残差，真实Bag/heldout未读，新真实校准未进行；mock H=.1不构成真实资格。证据RUN build/prediction_dataset_separation_20261011及[报告](../results/PREDICTION_DATASET_SEPARATION_VALIDATION.md)。

登记声明/重新编码或裁剪/未声明共同来源/虚报UNUSED无法由SHA独自证明独立，外部usage登记与跨运行one-shot仍未资格化；真实联合registry EMPTY/H0。15历史树/范围外dirty/index/HEAD/PX4保护按本RUN核对；冷实例、double与50ms旧FAIL保留。恢复空窗执行语义待用户回复，未推进plant；公平完整任务/消融、真实校准/接口/接触和全部运行禁令保持。


### 14.13 连续恢复空窗已核验，实际重新COMMIT仍FAIL：2026-10-12

新增ROS-free test/contact_recovery_offline复用全部已验模块与native默认内核。用户授权的20ms空窗重放1000.15已采用terminal命令，1000.2 OOD失败自身仍0命令/0直接推进；请求1000.202/独立反馈1000.21/native采用1000.22分开记录。实际持续1.45s/304积分子区间/25native+2原terminal，空窗下移0.745323mm，旧控制采用年龄70ms。首nativeΔT1.01956N/rate最大1.135e-4rad/s/reference跳3.056e-5rad，原连续性门通过。1000.9实际爬升51.867722mm、1000.949才ack到WAIT，原恢复/WAIT/mission预算保持。实际path39违反0/min0.108464、几何数值下界0.0216297，ZOH差2.743e-14、独立plant/metric3.553e-15、point5.551e-17、nativefloat25条0差；均只在synthetic ideal域。

新generation的10次T1001.95重规划全部数值收敛，但robust coverage status4拒绝（path lower -0.000333…-0.000667、terminal lower -0.134627…-0.057918），诊断candidate清空，无新terminal采用；1001.45按有限WAIT进入RECOVER。新增成功重新COMMIT验收FAIL：4/5 GTest，完整17 CTest14 PASS/2 FAIL/1 NotRun、exit8；直接独立Python仅核验连续恢复math/lineage PASS，recommit=false，不能称完整恢复链qualified。原native double23条FAIL保持。原window12/NMPC22/预检6/ROLL/HEAVE及隔离symlink包571/33/raw604 PASS。新协议APImax43.838ms/0miss，但原task53.833ms/1miss及protocol51.206ms/1miss，全接口50ms门仍未通过。实际末态gap约.121634m，无touchdown/landing success/反弹/settle统计。状态CONTINUOUS_RECOVERY_VERIFIED_RECOMMIT_RETAINED_FAIL，real H0/runtime/formal=false；全部运行禁令保持。理论、构建/复现、错误修正与SHA保护见[报告](../results/CONTACT_RECOVERY_HANDOVER_VALIDATION.md)。


### 14.14 显式候选余量预留及完整连续恢复重新COMMIT

2026-10-12，**CONTACT_CANDIDATE_RESERVATION_FIXED_T_PRECONTACT_VERIFIED**。原10个连续恢复失败请求及201节点source逐值不变，原名义策略仍拒绝，显式proposed策略在原path39/terminal42/coverage及数值门上10/10 Bound。新增非负下界入口、最多4次顺序扣量构造与同请求私有已验证primal重积分/零dual；生成数学、参数/代价/容差、默认GN/guard OFF及冻结Rule/Relative/PIRMPC保持。构建和输入开关分别默认OFF/false，只有显式known-synthetic离线目标启用。任一失败清history/无candidate/命令/直接plant推进。

19/19新GTest、2/2 CTest和追加独立复核通过，原窗口12/200、NMPC22/preflight6/固定ROLL与HEAVE及包571/33(raw604)通过。完整连续1000→1001.95，原20ms空窗/native恢复后真实重新采用18条terminal命令、408个实际子区间；path违反0，几何区间最低9.669mm，实际末端足gap9.735–9.738mm、terminal42最低0.026224。独立公式差2.776e-15、plant/metric差3.553e-15；10次实际提交primal与前一真实成功u相同且pi/lam=0。尚无碰撞，actual_touchdown=false/landing_success=null，末端固定T结束RECOVER，不是DONE或实测稳定性。

最终standalone_release完整协议26次API max27.297ms，所有预留solver/backend调用累加记账；最终原窗口完整wall max49.268ms/0错期，protocol52.974ms/1错期，完整50ms/WCET未通过。前轮window53.356ms/1错期、protocol52.080ms/1错期及全部旧时序失败保留。最终依赖套件14/17 PASS、2 FAIL/1 NotRun，保留原名义恢复和native double失败；原reset/fresh、A-CP不撤销。首轮只重采用1命令、后继失败和早期全局profile造成的拒绝语义FAIL都有独立证据；最终显式策略保留原测试输入/预期，并独立通过完整T门。证据根build/contact_candidate_reservation_20261012，[理论](CONTACT_CANDIDATE_RESERVATION.md)、[报告](../results/CONTACT_CANDIDATE_RESERVATION_VALIDATION.md)、[指南§23](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。零计算/采用延迟及已采用命令保持仍是授权离线假设；真实H=0、联合资格EMPTY、PX4/接触/正式采集/实机禁令保持，GOAL未完成。

### 14.15 五场景完整连续恢复与增量预留

2026-10-12，**CONTACT_RECOVERY_FIVE_SCENES_FIXED_T_PRECONTACT_VERIFIED**。原连续协议仅参数化scene，原STATIC轨迹/native字节与封存结果一致。新显式增量预留默认false；已有正下界扣量增长时再预留同一增长，原首次公式/4次预算/eta/代价/物理/库/门保持。冻结TRANSLATION首个失败请求/source不变通过，原26 cold raw2仍保留；不宣称全域robust证明。

STATIC/TRANSLATION/HEAVE/ROLLPITCH/COMBINED各完整1.95s、原20ms保持/native恢复/ACK后重新采用18条terminal，合计2,040实际子区间/85native/90重采用，sampled path违反0/min0.000333434，几何数值区间最小0.520912mm、实际terminal42最低0.00294229。独立公式差2.776e-15、plant/metric4.952e-14、point5.551e-17/nativefloat1.490e-8，各原门通过。新8/8 GTest、2/2 CTest及独立全量末端复核通过；原策略19/2、window12/200、NMPC22/preflight6/ROLL/HEAVE通过。旧profile16 PASS/2 FAIL/1 NotRun，原名义恢复/native double/reset/A-CP及全部首轮失败保留。INFEASIBLE按原硬几何拒绝后恢复超时ABORT，无task命令/plant，负例软件clock不计连续物理轨迹。

最终空目录release新130次完整API max46.447ms/miss0，旧46.528ms记录保留；原window50.777ms/miss1、protocol51.250ms/miss1，50ms/WCET未qualified。实际足gap最小0.588458mm且均正，无碰撞，landing_success=null；J/E/separation为代理，不能称触地/反弹稳定性。compute/adoption仍零延迟；多机会恢复、延迟覆盖、公平baseline完整任务/消融及真实PX4/校准/接触尚未验收。RUN build/contact_recovery_scenes_20261012及[报告](../results/CONTACT_RECOVERY_SCENES_VALIDATION.md)、[理论](CONTACT_RECOVERY_SCENES.md)/[指南§24](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)为证据；真实H0/registry EMPTY和原禁令保持。


### 14.16 已采用控制的50ms前缀与同source未来候选

2026-10-12，**CONTACT_DELAY_PREFIX_NUMERICAL_CANDIDATES_VERIFIED**。新ROS-free前缀复用原rollout/coverage，从当前估计及旧已采用control传播到原wire node1；source在Tc/Ta验证，solver原0.05s source age门保持。只输出前缀诊断与未来输入，无command/plant/history。显式initial_node_index默认0，仅1选择原后缀；solver/binder/reservation/JSON同起点，原21 coarse/201dense/source/T不改，unsupported binary无输出。默认GN/guard OFF和策略false保持。

新空目录10/10 GTest、2/2 CTest通过；独立55前缀/550 RK4与解析/550 Decimal严格球/5,500联合端点，最大均值及解析差1.110e-16≤原1e-10。19个N1..19时间选择、23拒绝/大球/50增球单调、warm/cold/reset/失败清history及未来witness不能被Tc context消费通过。五原scene实际N19同T candidate沿原门通过，后缀path最小0.012671877/terminal最小0.014166338；仅prospective，不是带延迟实际任务/采用/触地。

原zero-delay五段1.95s/18重采用的trajectory/native与封存raw字节相同；原策略19/2、window12/200、NMPC22/preflight6/固定ROLL/冻结HEAVE与包571/33/raw604通过。完整旧profile16 PASS/2 FAIL/1 NotRun，原名义恢复/native double及原cold26/reset/A-CP保留。新5次完整prefix+binder mean29.615/P95=33.639/max34.354ms/miss0，原window48.761ms/0miss、protocol52.458ms/1miss；全部历史失败保留，50ms/WCET仍未qualified。真实H0/联合registry EMPTY、runtime/formal=false、接触/正式采集/实机禁令保持。

RUN build/contact_delay_prefix_20261012及[理论](CONTACT_DELAY_PREFIX.md)/[报告](../results/CONTACT_DELAY_PREFIX_VALIDATION.md)/[指南§25](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)保存真实命令/源码/结果与首轮配置/launch失败。下一依赖为pending dispatch/独立receipt/owner接入、缺失/超时撤销与tail hold的完整非零延迟物理时段，再多机会恢复及公平冻结baseline/必要消融；不以模块数学候选称最终GOAL完成。

### 14.17 单周期非零延迟：独立接收与完整五场景接触前时段

2026-10-12，CONTACT_ONE_PERIOD_DELAY_FULL_PRECONTACT_VERIFIED。显式Tc pending/Ta receipt与原owner、cache/球/reference身份及tail保持接通，命令creation/source保留Tc，原20ms对齐保持；失败清history/无新command或直接plant推进。五原固定T1001各完整1s/200小步/17独立采用，总1000/85；新11/2与独立参考通过，最大差9.021e−15，path违规0，数值几何最小3.006544mm，实际terminal最低.015344679、足gap均正，到T为RECOVER，touchdown=false/landing_success=null。

原4warm超时请求冻结逐值不变，实际cold Bound；只在显式offset1 binder第一solve前清solver history，offset0默认warm/100迭代/库/模型/门不改，同请求reservation仍复用成功primal。原warm raw2/100迭代及全部deadline FAIL保留，当前100 planning max23.807ms/0错期、85 receipt max.318ms，不是全域50ms/WCET资格。原zero五组trajectory/native10字节相同，prefix10/2、reservation19/2、window12/200、NMPC22/preflight6/ROLL/HEAVE和包571/33通过；完整原21入口18PASS/2FAIL/1NotRun，原nominal恢复/native double/reset/cold26/A-CP不撤销。

证据RUN build/contact_delayed_dispatch_20261012，raw由archive_manifest索引/var/tmp归档，历史71334记录/dirty/index/HEAD/PX4保护；无审批/stage/commit/push/真实运行。见[报告](../results/CONTACT_DELAYED_DISPATCH_VALIDATION.md)/[理论](CONTACT_DELAYED_DISPATCH.md)/[指南§26](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。一般非对齐/多周期延迟、真实PX4采用/执行lag、公平baseline完整任务/消融与一般机会生成、校准/formal/碰撞尚未验收，真实H0/联合EMPTY、原禁令保持。

### 14.18 单周期延迟、多机会连续恢复及同输入求解策略

2026-10-12，CONTACT_DELAYED_MULTI_OPPORTUNITY_PRECONTACT_VERIFIED。原五scene、原source/误差/模型/阈值和有限预算下，显式候选I1/I2接通delay/receipt失败→获准20ms旧缓存空窗→原native实际恢复→ACK→同源候选重选→再次COMMIT→独立采用→固定T1001.9完整时段；各1.9s/397实际区间/17terminal+17native，合计1,985/85+85。source故障receipt1000.20拒绝新命令，1000.202请求/1000.210反馈/1000.220首次native、实际恢复1000.900/ACK1000.949分开；非未来端点不枚举、T=Ta原task排除，原机会不顺延，结束RECOVER无DONE。无第二机会/原WAIT到期、人工中止和缺恢复反馈独立退出通过；缺反馈physical止于.220，之后仅软件超时，不造继续飞行。

默认false use_delayed_validated_history仅offset1+显式reservation：相邻实际通过解由原warm_eligible全身份/previous=u0许可移位与RK4，原N变化recreate clean dual；同请求收紧显式FIXED_STEP alpha1，其余有效backend调用恢复原MERIT。原Hessian/库/codegen/门/maxiter/defaultcold/offset0不改，失败清history/无新命令/无直接plant。五cold原失败请求及HEAVE29 future JSON逐值相同、实际求解和独立检查通过；原cold/reset/失败后raw4保留，HEAVE MERIT/fresh-capsule失败保留，不是全步收敛证明。

空目录12/12 GTest、2/2 CTest和独立source/clock/cache/RK4/exact/39/42/20/native核通过，最大差1.944e-11≤1e-10，杆臂5.551e-17/native float7.451e-9。路径违反0，实际几何区间最低.518119mm，TRANSLATION足gap最低.586941mm>0。实际p/v/R/omega/J/E/normal/tangent详见报告；全部是实际precontact，touchdown=false/landing_success=null，代理不证明冲击/反弹/settle。

148完整planning最大35.197807ms、99receipt最大.974004ms、配对API最大27.073813ms，0错期；日志/source写入不在API内，synthetic物理时钟不是host实时。旧window47.090953ms/0错期、protocol50.058960ms/1错期，WCET仍false。原NMPC22/preflight6/ROLL/HEAVE/六scene消融、defaultdelay11/2、prefix10/2、reservation19/2/window12/200/zero五scene8/2、包571/33/raw604通过；zero trajectory/native10文件逐字节同前封存。原21入口18PASS/2FAIL/1NotRun，nominal/native double/reset/cold26/A-CP及所有历史FAIL不撤销。

证据RUN build/contact_opportunity_recovery_20261012、[理论](CONTACT_OPPORTUNITY_RECOVERY.md)/[报告](../results/CONTACT_OPPORTUNITY_RECOVERY_VALIDATION.md)/[指南§27](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，所有argv/env/exit/raw/source/dependency/SHA及原失败封存，保护79,027历史记录与dirty/index/HEAD/PX4；无审批/stage/commit/push/真实运行。当前只给定合成候选带，未资格化一般在线机会生成；公平baseline/必要消融、一般非对齐/多周期及真实接口/执行lag/校准/接触尚欠。真实H0/联合EMPTY及原禁令保持，GOAL未完成。

### 14.19 冻结基线视觉后垂直任务及原恢复锁失效

2026-10-12，FROZEN_BASELINE_VISUAL_PRECONTACT_WIRING_REPRODUCED_WITH_SAFETY_FAILURES。test-only复用原bridge/CV/window/relative/final/detector/native；double target保留、hold-last POSITION清FF、detector按原control_timer先任务后更新/下一周期消费。原YAML/节点/QP/reset无变动，offline explicit下降true不等于真实授权或历史参数。新8测试7PASS/1FAIL，原类手工接线与scalar240周期确认恢复后WAIT锁仍更新初始化relative参考：step140 h_ref1.985、step239 .671，安全门FAIL保留，不能宣称恢复重入安全。

三profile×原bridge五motion，新5mCOM初态/30s有限预算，15段15.95–16.145s到未提交下一步gap≤0模型域边界；4,819生成命令/48,117实际小步/15trial，无actual碰撞/触地、success=null。原path150负样本/min−.054832保留，首次p29推力增量超3N；沿途terminal诊断与path分开，停止处p/v/R/omega/normal/tangent/J/E/separation全保存。不是15完整30s通过或proposed公平对照。独立point/plant1.199e−13、native float1.490e−8、contact/margin6.253e−13通过原门，七actual文件与排队修正前逐字节相同。

空目录Release/compile_commands和全13入口8PASS/3FAIL/2NotRun/exit8；新重入锁、原bridge reset/fresh与native double FAIL保留，fixture依赖不运行保留。两个独立Python直接运行通过，不改CTest结果；包571/33/raw604通过。4,819完整source/point→task→native最大.384364ms仅该合成域，日志/plant在外，不是WCET或真实接口资格。上一RUN NMPC22/原ROLL/HEAVE等证据保留，本轮未改这些源码、不累计新样本。

[报告](../results/CONTACT_BASELINE_VERTICAL_TASK_VALIDATION.md)/[合同](CONTACT_BASELINE_VERTICAL_TASK.md)/[指南§28](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)、RUN build/contact_baseline_vertical_20261012；保护91,313历史/dirty/index/HEAD/PX4，raw归档索引和最终清单保存，无审批/stage/commit/push/真实运行。GNSS/视觉/估计/长失效和接触后完整任务、共同信息/执行域公平对照/消融、真实接口/校准/contact未验收，真实H0/联合EMPTY和原禁令保持，GOAL未完成。

### 14.20 48组共同输入与执行模型对照：独立重放及失败封存

2026-10-12，SHARED_INPUT_48_PRECONTACT_TRACES_REPLAYED_WITH_CONTROLLER_FAILURES。test-only共同视觉后5m初态、原五motion+25m/s不可行、33物理/native默认/29.43映射/.05 ZOH/.005理想COM plant、30s预算；Rule/Relative/PIRMPC/PROPOSED/A-UNC/A-CP/A-PRED/A-ATT实际8×6，共用3,600源文件/723,600节点。唯一带[1014.60,1014.65]运行前登记，原冻结节点/YAML/solver门/库/失败输入不改，开发SYN不宣称heldout/安全概率。

实际170,552小步，结果25完整周期>50ms拒绝采用、15预接触模型域终止、8预算到期；terminal采用0、无新共同任务恢复执行。16,469生成native/16,444采用/16,443消费，25生成未采用和1零时长采用保留。15碰撞trial未提交、实际foot gap均正，actual_touchdown=false、success/false-safe=null；endpoint p/v/R/omega/normal/tangent/J/E是最后采用命令条件下的precontact，不能替代触地/真实冲击。49,890路径负样本保留（不可行49,488/五场景402），沿途terminal诊断另存。25原solver请求21raw0、A-UNC四raw2，全部保留；raw0不等于采用或任务通过，无消融收益宣称，impact-only/tracking-only仍欠。

独立Python重构全部源/COM→B/native float/缓存/RK4/39/42及指标，通过原门：source2.220e−16、point8.882e−16、native1.788e−7、plant1.421e−12、metrics7.276e−12。完整period16,469 max1,095.025ms/25miss，包含同步快照序列化/I/O；window60 max269.791ms/4miss、solver25 max256.153ms/4miss、backendmax253.116ms/4miss，实时/WCET未资格化，不用子API或移除日志改原FAIL。

隔离Release/compile_commands配置/build和遍历48组C++fixture通过，仅runner验收。相关25CTest20PASS/3FAIL/2NotRun/exit8，原reentry lock/reset-fresh/native double保留；原vertical/bridge独立直接重放通过但不重分类NotRun。原固定ROLL/冻结HEAVE、preflight6/NMPC22、安全包571/33/raw604通过；所有历史FAIL保护。RUN build/contact_common_mission_20261012保存源/依赖/命令/日志/退出码、48行CSV、独立JSON和/var/tmp归档SHA；保护93,187历史/dirty/index/HEAD/PX4，无stage/commit/push/真实运行。[报告](../results/CONTACT_COMMON_MISSION_VALIDATION.md)/[合同](CONTACT_COMMON_MISSION.md)/[指南§29](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。一般机会/有效终端执行/完整API实时、必要impact消融、上游完整任务/校准/执行残差和真实接触尚欠；真实H0/联合EMPTY及所有原禁令保持，GOAL未完成。

### 14.21 命令边界诊断捕获与真实POSITION锚点的离线执行

2026-10-12，COMMAND_BOUNDARY_TERMINAL_ADOPTION_AND_RECOVERY_REPLAYED_WITH_FAILURES。仅test target的默认OFF两个选项：控制周期深复制原请求/diagnostics/真实witness、任务后大型JSON导出；确认tick仍POSITION/READY时实际采用原native输出再冻结真实时间/独立参考，不改原0.1s/20ms门或给缓存重标。首deferred phase五场景0.1000000000000227s时间差拒绝/0采用全部保留，default两选项OFF仍原25含I/O超时；原基线/节点/YAML/模型/solver/库不变。

同原48源/初态/33物理/29.43/.05/.005/30s/T1014.65，final82 terminal采用、173,995实际步/819候选状态、95授权20ms旧缓存子区间。full原五场景18/18/10/18/18采用；四场景到T后恢复1014.90，HEAVE tick285/N8 raw2/完整76.797ms失败，止于旧缓存1014.27，未造恢复成功。全48结果17恢复/8完整超时/15模型域/8预算，候选/触地不混同。222原诊断215raw0/7raw2，A-ATT虽raw0仍完整超时；旧所有FAIL保留，impact-only消融/最终接触尚欠。

独立source/杆臂/native/RK4/39/42/命令参考与原阈值通过，最大metrics7.276e-12、reference1.110e-16；全源字节一致，三基线/原25首请求279比较、corrected/final111 actual文件一致。native生成16,698/采用16,690，加82terminal，实际消费16,771 adoption；8未采用/1零时长及15未提交trial保留。terminal与其空窗path负样本0，min .000666768/.026898838；新增native恢复28负样本/min−.467040302，加原49,890共49,918，恢复checkpoint不等于路径约束通过。实际足gap正，full最小5.368398mm，无触地/成功率/false-safe/真实冲击、反弹或settle宣称。

完整period16,780 max325.831ms/8miss（含深复制/小记录/native CSV），window274 max322.777ms、solver222 max317.062ms各8miss；大型任务后导出304记录合计14.270953s/max1.166114s，导出无plant/owner/generation副作用，不撤销旧含I/O FAIL，WCET/实际执行lag未验收。原25相关入口20PASS/3FAIL/2NotRun，原独立refs直接通过不改状态；固定ROLL/冻结HEAVE/preflight6/NMPC22及安全包571/33/raw604通过；非法fresh ON/defer OFF配置退出1拒绝。

[报告](../results/CONTACT_COMMAND_BOUNDARY_VALIDATION.md)/[合同](CONTACT_COMMAND_BOUNDARY.md)/[指南§30](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，RUN build/contact_command_boundary_20261012；保护101,813历史/范围外dirty/index/HEAD/PX4与原归档，source/依赖/所有失败phase及raw /var/tmp归档SHA封存，无stage/commit/push/真实运行。下一阻塞为原HEAVE N8数值与8完整deadline、28恢复slew、必要impact消融/一般窗口/校准/全上游及真实PX4/contact；真实H0/联合EMPTY及原禁令保持，GOAL未完成。

### 14.22 同请求已验证primal的显式收紧策略与五场景终端时段

2026-10-12，VALIDATED_REFINEMENT_FULL_FIVE_TERMINAL_TIMES_REACHED_WITH_REMAINING_FAILS。默认false use_fixed_step_validated_refinement仅reserve/正确构建允许，独立于原offset1 history；同请求收紧调用原FIXED alpha1，仅真实same_request验证primal许可，nominal仍MERIT，模型/库/Hessian/100迭代/原门不改。HEAVE N8原nominal2步raw0、MERIT alpha.057648/100步raw2仍保留；相同N8新策略actual Bound约4.969ms。13原输入/两组26request逐字节相同，模块4/4与2/2、cold/failure/reset/非法flag和独立380状态通过，最大动态差1.923e-13。

同原48数据/初态/物理/执行者/T1014.65，full五motion各18terminal到T后原20ms缓存/native恢复至1014.90，共90采用；A-UNC25部分采用，全组115/1,213候选状态/174,517实际小步。19恢复/6完整超时/15模型域/8预算，15trial未提交，actual足gap正、无实际触地。261诊断260raw0/1原A-PRED HEAVE N19 raw2；4 A-UNC raw0终端迟到和A-ATT raw0超时保持，不以raw0当采用。原三基线及25首请求76字节比较通过，后续改变来自实际控制，原失败不换。

独立source/杆臂/native/RK4/39/42/参考/候选与原阈值通过，maxmetrics7.276e-12/reference1.110e-16。native生成16,710/采用16,708，加115terminal；16,822 adoption实际消费、2 native未采用/4合格但迟到terminal未采用/1零时长保持。原native正常路径负样本49,890加恢复42=49,932，恢复min−.467040302仍FAIL；terminal/空窗负样本0/min1.010e-7/.026898838，checkpoint不证明恢复路径约束通过。成功率/触地误差/false-safe/反弹稳定不可测。

完整计时改按period_time合并CONTROL_PERIOD与ADOPTION_DEADLINE_REJECTED，保留原漏算4次的脚本/汇总及物理数据：16,829完整max333.468ms/6miss、window315 max329.999ms/6、solver261 max319.854ms/5、backendmax313.045ms/4；不能把原2miss当实时通过。任务后导出380记录合计14.084861s/max1.169043s无控制/plant副作用，仍非WCET/真实lag。相关25入口20PASS/3FAIL/2NotRun，原ROLL/冻结HEAVE/preflight6/NMPC22、旧delayed-history12/2和包571/33/raw604通过；全部旧FAIL保护。

[报告](../results/CONTACT_VALIDATED_REFINEMENT_VALIDATION.md)/[合同](CONTACT_VALIDATED_REFINEMENT.md)/[指南§31](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，RUN build/contact_validated_refinement_20261012源/依赖/命令/退出码/CSV/旧失败和raw归档SHA封存，保护124,297历史/范围外dirty/index/HEAD/PX4，无stage/commit/push/真实运行。六剩余deadline、42恢复slew、独立impact消融/一般窗口/校准/上游任务/真实PX4/contact仍欠；真实H0/联合EMPTY及原禁令保持，GOAL未完成。

### 14.23 共同离线执行、连续恢复与一般机会选择

2026-10-12，OFFLINE_FIXED_TASK_TIMING_AND_RECOVERY_REPRODUCED; GENERAL_SELECTION_AND_CALIBRATION_FAILS_REMAIN。显式默认false nominal SQP全步不改变原模型/100迭代/门，六原请求及前序history字节保留；独立RECOVERY_GOVERNOR在post-request POSITION后约束首30ms与后50ms实际控制，保留原native请求。真实控制reference沿采用rate积分，未改native/冻结baseline/节点/YAML。详见[报告](../results/CONTACT_OFFLINE_CHAIN_EXECUTION_VALIDATION.md)/[合同](CONTACT_OFFLINE_CHAIN_EXECUTION.md)/[一般输入合同](CONTACT_GENERAL_OPPORTUNITY_INPUT.md)/[指南§32](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

原固定48输入独立Release实测175,646小步/180terminal/158恢复采用/1,548恢复小步/1,710候选状态；329诊断全部raw0，25恢复/15模型域/8预算。完整16,931周期mean/P95/P99/max=.239983/.185304/9.120124/26.070264ms、0miss，window/solver/backend全0miss；恢复path39最小.0322967902、连续几何数值下界6.070604mm、负样本0。首次同组max26.184ms/0miss输出保留，重复不计独立样本；原6超时/42恢复及正常native49,890负样本不重分类。

一般20精确端点由同源四渠道H/source生成，首次最早Bound、下一tick优先实际重算同pending；新更早机会导致确认重置先FAIL后修复。全部候选仍实际走原binder/coverage/owner，COMMIT绝对T不滚动。升序完整48实测170,689步/809请求/0terminal/24完整超时（max957.674ms），含9raw2/585raw4，FAIL保留。显式较长时域优先组172,797步/500请求/180terminal/50恢复采用；full/A-UNC五运动各18采用，完整max28.223ms/0miss；A-CP/A-PRED/A-ATT仍15完整超时，全组max161.992ms。该组solver max23.295ms/0miss不能代替累计window门，未声称一般实时资格或消融物理收益。

三组3,600共同源/723,600节点各与旧封存字节一致，三baseline的native/actual/trial共153文件比较通过；独立source/COM→B/native/RK4/39/42/控制reference/采用与恢复事件均按原门通过，metrics最大7.276e−12。所有actual足gap正，15trial未提交；actual_touchdown=false，success/false-safe/反弹/settle不可测。RUN build/contact_offline_chain_20261012 保存完整trajectory/失败/CSV/P99/请求/日志/退出码及raw归档SHA，阶段未ACHIEVED。

模拟观测→原6DoF estimator→预测独立入口两空目录Release/再replay/因果与11原测试通过，120episode/36,120origin/689,808残差，保留3,272 invalid origin。开发/calibration/test身份分离且七输出字节一致，但八calibration episode经验界在独立test覆盖.375–1.0、282/420行欠95%，CALIBRATION_UNQUALIFIED，未交guard/未转标deterministic或真实概率。[上游报告](../results/SYNTHETIC_OBSERVATION_PREDICTION_VALIDATION.md)/[复现](../guides/SYNTHETIC_OBSERVATION_PREDICTION_BUILD.md)。

独立FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY生成/导数/FD通过，18原first request字节一致；1,820实际步/182命令/2,169候选状态/3,097guard事件重放。五运动完整1s数量5/1/0，九raw2与18reported solve>50ms保留；沿原1s开发/zero compute-time，不是共同50ms资格或触地收益。[消融报告](../results/TERMINAL_IMPACT_ABLATION_VALIDATION.md)/[复现](../guides/TERMINAL_IMPACT_ABLATION_BUILD.md)。

加入longest之前相关25最新逐项20PASS/3原FAIL/2原NotRun，初轮新增旧oracleFAIL与修正单项PASS分开保存；protocol仍max52.405ms/1miss。preflight6/NMPC22/固定ROLL-HEAVE/delayed12GTest+2CTest、安全包33目标571GTest/colcon604无错误通过，但回归只归其封存源码snapshot，parent变化核验FAIL保留。加入longest后的当前core独立6/6 CTest（general4/window23/owner50+20及两Python）通过，26候选状态最大2.689e−15；不声称新树全包PASS。所有旧FAIL/dirty/index/HEAD保护，无stage/commit/push/真实运行，real_H0/joint EMPTY/运行禁令及GOAL active保持。未完成任务只在[NEXT §10](../plans/NEXT_DEVELOPMENT_PLAN.md#10-当前授权下一任务)维护。

### 14.24 原输入的一般消融资格与共同impact矩阵

2026-10-12，COMMON_IMPACT_ABLATION_REPLAYED_WITH_DEADLINE_FAILS。原Full-only候选reservation资格现按同实际generated变体映射扩展；A-PRED effective ZOH扣量、A-CP36 COM水平与A-ATT37/38常数原义保持，不借预留补回已移除姿态门。原15FAIL先实际复现；同300原20端点实际153几何Bound/143单候选≤50ms、22,730cells独立，201GTest/12CTest及原Full refinement4/2对应snapshot通过，5CP原长候选仍FAIL。[映射报告](../results/CONTACT_VARIANT_RESERVATION_VALIDATION.md)。

三原消融19个raw2/reported>50ms问题目标FIXED实际19/19 raw0/full42/1–2步，max3.823769ms、324state/356history/1798curvature独立通过；原九MERIT raw2逐值复现不重分类。[数值报告](../results/TERMINAL_ABLATION_NOMINAL_STEP_VALIDATION.md)。

FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY分别原48完整5m任务，same20端点/owner/native/33物理/.05ZOH/.005评估/30s与原门不改，共526,454步/1083terminal/317恢复。10800source与旧封存字节相同，153冻结baseline文件相同；三次完整独立数学重放exit0，10311候选state、原39/42/参考和恢复控制核对。FULL20恢复/5完整deadline，TRACKING18/7，IMPACT23/2，各15模型域/8预算；全部14完整超时、原49,890normal/native负样本每臂、原各组FAIL保留。恢复违规按原门0，连续几何数值下界≥6.053mm。完整max139.694/184.503/52.538ms，全部有mean/P95/P99/max统计，非WCET。FULL原A-PRED/A-ATT十场景不再超时，CP五场景仍FAIL；没有actual touchdown/landing/false-safe/反弹/settle宣称。[共同报告](../results/CONTACT_COMMON_IMPACT_ABLATION_VALIDATION.md)/[理论](CONTACT_COMMON_IMPACT_ABLATION.md)/[指南§33](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。

新的仿真观测joint grid protocol先仅development选择配置，冻结后995 independent episode（每scene99cal/100test、30s），原默认/旧input保持。597995origin/11420598residual，54157invalid与199634unsupported保留；独立stdlib全量重算995 score、99rank、global球及500test联合事件均逐值一致，五scene100/100 joint。grid_H1s仅该有限Synthetic/exact-odometry/固定canonical域；位置球≥51.998mm，原四足physical terminal gap0..10mm要求半径≤5mm，故该球表示的robust捕获集为空。不能扩gap/减noise；continuous/execution/real资格仍空，real_H0。inertial virtual-origin replay在不同dynamic/native UAV路径同noise最大差8.16e−14，原旧default三个source字节不变。完整观测窗口consumer与接触续段尚未验收，[消费契约](CONTACT_SIMULATION_JOINT_INPUT.md)仅拟接口。

新CP cold seed及postcapture evaluator正另组资格化，未用其开发/CPP PASS替代共同实际验收。Root前一矩阵scope122源码/976依赖及不同后端库、命令/退出/log/请求/trajectory/全部FAIL保持；CTest fixture误重跑保护拒绝与source-snapshot口径错误均另存，未换原raw。Git/index/HEAD/dirty保护、无stage/commit/push或真实运行，全部禁令保持，GOAL ACTIVE、离线未ACHIEVED。未完成工作只在NEXT §10。

### 14.25 Center冷预留的首次共同闭环

2026-10-12，FIRST_COLD_CENTER_COMMON_TRACE_REPLAYED_WITH_NEW_FAILS。默认OFF test-only CONTACT_COMMON_COLD_GAP_RESERVATION仅method5/Center启用，须reservation+nominal全步；invalid nominalOFF实际配置退出1拒绝。相同canonical FULL库/原48输入、20端点、33物理/5m初态/owner/native/50ms门不改。原first请求模块17GTest及15/300实际与独立通过归精确snapshot，不能宣称连续终端已通过。

新空共同实际2/2 CTest、完整独立Python重放exit0，175870实际步/347terminal/148恢复/1442恢复小步/3339候选状态；24恢复/1完整deadline/15模型域/8预算。CP五motion各1terminal，N20/N19/N18合法后N17原strict raw4安全拒绝并恢复，完整T未达到；这五新固定输入/真实history保持后续修复。A-PRED translation完整63.280529ms仍FAIL；首组与calibration归档CPU发生重叠已记录，不声明isolated/WCET。完整16954周期mean/P95/P99/max=.294073/.191079/9.308886/63.280529ms，1miss，其他边界全表交付。

3600source/51baseline native-actual-trial逐字节同旧，metrics最大7.276e−12、reference2.220e−16；恢复原path门负样本0，保留normal/native49890及15未提交碰撞trial，无actual touchdown/成功率/false-safe/反弹settle。source109/compileddeps848、原scope与后续开发区分，全部原/new FAIL保留。[报告](../results/CONTACT_COLD_COMMON_EXECUTION_VALIDATION.md)/[指南§34](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)，RUN build/contact_cold_common_execution_20261012。该首组完整连续CP未通过，后续独立新组见§14.26；全部运行禁令与realH0、GOAL ACTIVE保持。

### 14.26 合法相邻history的完整共同执行

2026-10-13，SEEDED_COMMON_PRECONTACT_EXECUTION_REPLAYED。cold-gap分支仅移除无条件solver reset，真正合法相邻history仍按原previous/身份/当前x0重积分/cold dual门复用，失败清理不改。原五实际N20→N17链20请求重新实际/独立通过，201GTest/12CTest相关回归对应精确snapshot，原N17 raw4保留。

同原48/FULL/20端点/5m/33物理/50ms门，新空组actual2/2 CTest及完整独立重放退出0：176712实际步/450terminal/125恢复采用/1200恢复步/4275候选状态，500诊断均raw0。五proposed变体五motion各18terminal再恢复，全48为25恢复、15模型域、8预算到期。已记录17034周期mean/P95/P99/max=.337644/.198080/10.557941/42.394648ms，0miss；封存runner漏记25个最终恢复ACK周期，完整终止周期资格尚未通过，原qualification由RUN内termination_timing_correction.json追加撤回，raw/archive不改；window/solver/backend也0miss，恢复原path负样本0、连续几何数值下界≥5.512457mm。

3600source及51冻结baseline actual/native/trial逐字节同旧，独立metrics最大7.276e−12；原49890正常native负样本、15未提交trial和全部旧FAIL保留。因磁盘容量，新raw记录写tmpfs，完整小记录/深复制仍计时，大JSON任务后导出；该I/O环境与旧磁盘组不同，本组0miss不替代旧FAIL/不证明WCET。所有actual足gap正，无touchdown/landing/false-safe或冲击settle收益。RUN build/contact_seeded_history_common_20261012，原命令/退出/log/109source/796依赖、48metrics/192timing/manifest完整保存；[报告](../results/CONTACT_SEEDED_COMMON_EXECUTION_VALIDATION.md)/[指南§35](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。恢复后再次COMMIT/观测输入/物理接触集成仍待验收，GOAL ACTIVE、离线未ACHIEVED。

本轮RAM重复raw的5,707文件/2,126,285,812B已重新逐档案SHA核对，并实际完整同名恢复通过后回收临时副本；原588006581B档案/SHA48ed…和所有raw/FAIL字节保持。RUN内restore_raw_cache.py可无覆盖恢复原cases，完整核对/恢复exit0与日志另存。

### 14.27 独立四足接触后代理评价器

2026-10-13，SYNTHETIC_POSTCAPTURE_EVALUATOR_QUALIFIED。新增test-only evaluator直接复用原首触前plant，最早closing足gap过零事件来自actual executed state；触后四足非吸引Kelvin–Voigt/Coulomb力及力臂力矩推进13维COM/q/实际omega，不做nominal/GT endpoint注入、投影或reset。合成参数范围和实际rate响应假设显式冻结，不作为实机物理资格。

新4GTest和原plant12GTest/2CTest、独立Python完整重放均退出0。27条h/h2/h4轨迹56085实际宏步、40548触后步、88826真正采用内部RK4段/18首次事件；最大state2.414e−11、force2.920e−9N、积分1.860e−11、event6.985e−13s、能量平衡2.204e−10J、角动量1.453e−13，所有原冻结门通过。15条SURROGATE_SETTLE_CRITERION_MET、6 NO_TOUCH、3 WINDOW_OUTSIDE、3 OUTSIDE_DECK_FIRST_CROSSING仅评价器fixture分类，landing_success均null。

首次fixed-step独立能量.019853J>.001及收敛FAIL保留，数值细分/步倍增/局部能量检查修复后独立通过；原REBOUND错误期望与LOW_SPEED真实再接触均保留。原实际末态输入来自method3/STATIC真正terminal末步及固定T1014.55s，其原cache续1s各分辨率NO_TOUCH；未换T/未取恢复状态。完整reaction impulse含驻留支反力，不能当首次impact J比较。封存125MB、191必要文件，RUN build/contact_postcapture_evaluator_20261012；[报告](../results/CONTACT_POSTCAPTURE_EVALUATOR_VALIDATION.md)/[复现](../guides/CONTACT_POSTCAPTURE_EVALUATOR_BUILD.md)。owner允许的实际接触续段、首次触地窗口/状态残差及完整任务未集成，原禁令、realH0和GOAL ACTIVE保持。

### 14.28 当前源码安全包回归

2026-10-13，SAFE_CPP_PACKAGE_CURRENT_SNAPSHOT_VERIFIED。最新冷预留/history核心snapshot在新空shm隔离colcon Release构建与安全33 CTest/571 GTest实际通过，colcon604为571用例+33包装，0error/failure/skip；独立解析XML确认。368源码/77编译单元/1263依赖和33测试/30运行库SHA、旧932项证据保护通过，禁止launch/flight的测试选择保持。shm执行探针确认本机无noexec，没有改mount。附加ldd漏ROS setup的诊断FAIL原样保留，按实际完整setup的新库检查通过；未重跑/替换旧测试。

15.021MiB持久raw archive的2483成员逐项验证，加43文件metadata archive；RUN build/contact_current_safe_package_20261013及[报告](../results/CONTACT_CURRENT_SAFE_PACKAGE_VALIDATION.md)。该包未注册acados/共同任务runner，不替代各离线实际重放；后续观测域或恢复重入改动必须再验证相关模块，不能把此snapshot PASS扩大为未来源码。全部旧FAIL/dirty/index/HEAD及运行禁令保持，GOAL ACTIVE、离线未ACHIEVED。

### 14.29 观测预测连续输入桥

2026-10-13，OBSERVED_SIMULATION_CONTINUOUS_INPUT_BRIDGE_VERIFIED_UNCONSUMED。同封存995仿真episode的597995 origin流式检查、原21均值重建最大8.88e−16。预注册各场景最低testseed的固定5×601帧，2005合格/H1、1000拒绝/H0，403005 dense201点；全60100端点保留，其中40100合格端点因原位置球≥51.998mm而必要robust捕获集为空，不减noise/球/原10mm门。

连续mean采用原CA和逐.05s midpoint Exp coarse节点，每段锚定原q_j；球用全canonical motion 2m/s、5m/s²、3rad/s、1rad/s²和原端点球扩张，计入实际右中心偏差及SO3 left Jacobian路径界。独立全部dense/四渠道offgrid重算通过，最大mean2.22e−16、bounds5.55e−17；四新GTest、原estimator11及joint数学3通过。未来tick301观测实际修改后≤300的原估计/packet/dense/endpoint逐字节不变；unknown artifact全H0，无效NaN suffix退出2并保留forensic输入/部分输出。

新derived proof SHA bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b只表示原simulation episode-grid事件与给定whole-motion下的条件连续传播。原统计artifact1410/qualification d7的continuous=false/execution=false及字节不改，real_H0、runtime/execution残差/真实contact概率仍未资格化。输入桥封存时source DTO尚未接控制消费者，无witness/command/plantadvance；后续显式仿真消费接口已完成数学验收，见§14.30，同观测共同任务的实际负结果见§14.32。

RUN build/contact_observed_prediction_20261012，64原始成员/372184148B逐SHA验证，133317672B完整archive持久保存于RUN，SHA f7ad505a1449e5dfbf49862d135cf26bf589412b50605990e25d73d5f6a0b0da；原72 artifact、9源码/566依赖、旧39+83 artifact保持。[输入桥理论](CONTACT_OBSERVED_PREDICTION_INPUT.md)/[复现](../guides/CONTACT_OBSERVED_PREDICTION_BUILD.md)。全部运行禁令和旧FAIL保持，GOAL ACTIVE、离线未ACHIEVED。

### 14.30 仿真联合连续集合的显式离线消费

2026-10-13，PASS_OFFLINE_SOURCE_CONSUMPTION。新增独立simulation purpose/scope/domain及expected-derived-proof，原Known默认不变、Runtime/ROS拒绝；source必须current-update age0、H≤1及caps=(2,5,3,1)，原统计artifact与qualification字节保持。false-known estimated-node合同仅接受唯一proof、原21-node/unit/time/grid门；NED→deck角速度按同源inverse逐字段比较，不加epsilon。loader实际核原995共享七文件、bundle/export SHA，位置球floor51.998mm拒绝零球伪标。原10mm捕获厚度不变，只有新purpose在guard.prepare后用2ρ>10mm的必要条件返回ROBUST_GAP_NECESSARY_SET_EMPTY，无solver结果/witness/命令伪填。

新9GTest、两完整3005-origin数学分支和独立重放通过；每分支403005点/60100原供应端点/40100合格端点必要空集完整。固定first-state的1492硬path拒绝保持；另当前estimated-mean+.202m纯数学fixture不推进plant/不替换失败实际输入。原absolute H尾点舍入造成16源只19eligible，原门不变。related15/delay2/terminal22全部实际通过；新scope安全33目标/571GTest/604colcon无error/failure/skip，精确源码snapshot独立于此前包。

所有旧scope/roundtrip、false-known、zero-ball、fixed-state、诊断workflow超50ms及取证错误FAIL保持；诊断77/89ms含JSON序列化，纯solver为21.424/33.163ms，不是完整周期资格。RUN build/contact_simulation_joint_consumption_20261013，157编译单元/1631源码依赖/80运行依赖；持久raw161170628B，SHA93638d518db2e258f15cf641cb2103b0ecac8c47e6e7ce4007e8cbde34fe6db6，6233路径含604同字节硬链接逐成员核验通过，实际恢复另存核验记录。[报告](../results/CONTACT_SIMULATION_JOINT_CONSUMPTION_VALIDATION.md)/[构建](../guides/CONTACT_SIMULATION_JOINT_CONSUMPTION_BUILD.md)。无实际触地，原stats continuous/execution资格不改，realH0、runtime=false，GOAL ACTIVE。

### 14.31 连续恢复后的真实再次提交

2026-10-13，新known-synthetic/FULL有限协议实际9用例和独立重放通过。五原运动都实际采用第二段命令、到达第二预先固定Tc并完成第二恢复/ACK；四负例为无第二机会、缺POSITION反馈、ACK超时及手动中止。保持原30s、20端点、.5s WAIT、.8s RECOVER、50ms和39/42门；继续与delay默认OFF，软搜索budget/cursor默认0，pending/prepared_request仅精确保存真实offset1求解输入，深复制计时。旧cache/native/reference/积分不在ACK时重置，未采用pending不能当warm donor。

实际29180小步/224terminal/77恢复/62dispatch与receipt/13ACK、2399候选状态独立通过原门。最终2813周期含9结束当周期，mean/P95/P99/max=.886813/6.748219/20.322091/35.359242ms，0miss；9段actual/native与前delayed逐字节同，不算新held-out输入。正常native90个path负样本保持，terminal/recovery原门负样本0。先前四累计deadline、HEAVE第二COMMIT无第二采用、19未采用raw4、非法JSON与独立读者/压缩IO FAIL全部保留。

RUN build/contact_recovery_recommit_20261013，104相关GTest、原机会恢复12GTest与直接独立重放通过；持久标准raw档案185186932B、SHA789155e7fad31eeb7237388cb067905920aadc387c8679075dc3dd2468ca1c8f，8903 payload及12000同源外部路径逐项核对，20806文件实际完整同名恢复通过；metadata另存SHA297b9964e123682d0836fbd97587fab82870b354e0e1517b4c7553c964ddd3f8。[报告](../results/CONTACT_RECOVERY_RECOMMIT_VALIDATION.md)/[复现](../guides/CONTACT_RECOVERY_RECOMMIT_BUILD.md)。本资格只覆盖明确known域，观测统计输入恢复重入、非对齐抖动/执行残差及真实first-touch仍未验收，无着陆/WCET声明，GOAL ACTIVE。

### 14.32 同一封存观测源的完整共同任务负结果

2026-10-13，MISSION_BUDGET_BEFORE_TEST_HEIGHT。固定五test身份×三冻结baseline与P-FULL，共20任务，原5m初态/33物理/noise/dropout/30s预算与所有门保持。actual和完整独立重放退出0仅证明数据完整性：123840实际小步/12000native采用/12000源身份，独立plant4.423e−13、39/42及误差指标4.547e−13、COM→B8.882e−16、nativefloat8.771e−7，均在原门内。

20组全BUDGET_EXPIRED，planning/terminal/recovery均0；五P-FULL实际Track→Wait→Descend，但原1s连续窗口受观测失效/年龄/速度/xy门反复重置，只89–108/600tick打开，30s最终高度参考2.33–2.80m>原TestHeight=.5m。没有恒定normal反向或tilt映射错误，不能将数学fixture当这些任务已调用window/NMPC。完整12000approach周期max.971754ms/0miss不证明未调用模块或WCET。正常approach原slew违规6952样本单列，footbox/绝对control/姿态/qnorm违规0；123840个terminal42拒绝只为沿途诊断，无实际terminal采用。

source4GTest与独立3005源/403005点映射通过，442非零age的CV只加原.1s lead，invalid清mean，真实visual freshness/age保持；零cov仅旧有限性占位。旧warm-reset、locked-WAIT和证据覆盖拒绝FAIL保持，不能称全部冻结回归通过。RUN build/contact_observed_common_20261013，实际前11源码及803编译依赖SHA、126项目依赖字节快照；全部轨迹/误差/39/42/失败/结束周期统计及完整持久封存保留；raw档案81556452B、SHAda47eddd28484188d968d01f32ed6ceb7e4fa6a9a3ba0c4d8fbdaa12f6489f1c，370 logical/532988064B实际完整同名写入并读SHA核验通过，原ENOSPC临时恢复FAIL另存。[报告](../results/CONTACT_OBSERVED_COMMON_VALIDATION.md)/[构建](../guides/CONTACT_OBSERVED_COMMON_BUILD.md)。观测驱动完整终端链未验收，realH0、runtime/execution=false、原禁令与GOAL ACTIVE保持。

本轮持久存储核验：旧120episode两个完成dataset的26文件全部SHA核对，仅14份同字节副本采用标准硬链接去重，所有文件路径/内容/SHA/原FAIL保留并重新核验，释放1148014367B；未修改任何原archive。新重放仍使用新目录，不写封存只读数据。RUN内storage_deduplication_evidence.tar.gz的5成员核验通过，SHA75c80ad51d81ced453582ea125bfd3532313c5a169959ccbeb567cb22a964e93，完整old inode/mtime与SHA ledger保留。

### 14.33 共同任务终止周期的完整重测

2026-10-13，COMPLETE_PERIOD_RECORDING_VERIFIED。默认OFF test-only记录修复结束ACK遗漏，不改变控制/plant/门。新原48任务actual2/2及独立全量重放退出0；17059完整tick周期含25最终ACK，mean/P95/P99/max=.333308/.195615/10.405726/42.327485ms，0个>50ms。原588MB档案完整SHA验证，3600source、48actual、48native及15未提交trial共3711物理文件逐字节同；原FAIL保留，本次0miss不是新heldout/WCET或包含上游预测生成的完整链耗时。

实际176712步/450terminal/125recover/1200恢复步/4275候选；500raw0，25恢复无触地/15模型域/8预算，正常native49890负样本保持，恢复原门负样本0。454源码/780编译依赖/10运行库及48metrics/192timing完整保存。持久差异标准档案97128712B、SHAf8c3bacd4e6f31d092ce964bab9fa4ad3790897f54f911e583a63f0f8572346c，6267文件含5707raw实际完整同名恢复和重新读SHA通过。RUN build/contact_common_period_recording_20261013，[报告](../results/CONTACT_COMMON_PERIOD_RECORDING_VALIDATION.md)/[构建](../guides/CONTACT_COMMON_PERIOD_RECORDING_BUILD.md)。原遗漏ACK的完整50ms资格撤回保持，无触地/landing声明，GOAL ACTIVE、离线未ACHIEVED。

### 14.34 同源观测预测的明确名义消费对照

2026-10-13，OBSERVED_NOMINAL_SOURCE_CONSUMPTION_WITH_DEADLINE_FAILS。新增immutable offline nominal purpose，复用原joint源/proof/domain/floor/age0/H≤1验证；只在接纳/转换后清effective deck预测四误差，原packet/均值/四球不改，UAV/control/previous/time/whole-motion与所有门保留。candidate/witness用途独占、原Full必要空集不跳，Runtime/ROS/unknown/H0/零球/stale/未来age0仍拒绝；general/delay及观测callback透传，不能回落Known/GT。

新7GTest与独立804配对输入/60实际迭代状态/200连续cell通过，原source转换差0、39/42差7.105428e−14、实际iterate动力学2.263377e−12。Full同源输入必要空集且0solver/witness；名义同源实际raw0/Bound并保留原201源，但53.847253与50.784741ms两完整candidate工作流FAIL保持，无50ms控制资格、命令/actual contact或概率声明。

新五P-DET完整实际/独立通过仅数据完整性，30960actual/3000native/source，五MISSION_BUDGET_BEFORE_TEST_HEIGHT，0planning/terminal/recovery；与旧P-FULL五steps/五native十文件字节同。1332正常native slew负样本和30960沿途terminal拒绝保留，3000approach周期max.282459ms/0miss只该边界。旧20默认Full/冻结baseline完整独立reader回归也通过，不是重跑baseline；原预算FAIL保持。

14 hierarchy、Full9、delay2/独立通过，新安全33/571GTest/604colcon通过且0error/failure/skip；未改terminal22独立旧证据以30原编译单元/662传递依赖SHA核对复用，没有重新运行22。before/current source、306实际对象/1424 current依赖/37独立运行库及33包test运行库、命令/退出/log/所有配置和测试FAIL保持，392是配置编译命令而非实际编译数。持久raw72795484B、SHA83cf0e9e0d35bdf2e016af4938a83a15c6447d74df36bb3aa7e988ebd4a5a257，2271 payload/653749271B实际同名写入/fsync/重新读SHA通过。RUN build/contact_observed_nominal_20261013，[报告](../results/CONTACT_OBSERVED_NOMINAL_CONSUMPTION_VALIDATION.md)/[构建](../guides/CONTACT_OBSERVED_NOMINAL_CONSUMPTION_BUILD.md)。原五来源已看回归，closed-loop资格和新独立controller test待NEXT验收；realH0/runtime=false，GOAL ACTIVE、离线未ACHIEVED。

### 14.35 控制器独立development观测与预测数据

2026-10-13，CONTROLLER_DEVELOPMENT_SOURCE_REPLAYED_UNCONSUMED。新增显式sensor-only development入口，原canonical五profile/30s/.05/旧bounded-uniform noise与完整dropout不改；五seed1100000001..1100400001与旧1115身份完全分离，新controller test未生成。实际3005观测/3005origin/1997supported/278invalid/57267有效预测残差；标准mt19937及18035 uint32/noise/visibility/truth/body全部独立重算，最大2.220446e−16。原Estimator config2与before binary同输入完整输出逐字节相等、11GTest通过；旧legacy三文件字节同，原artifact1410/qualification d7不改不重拟合。

入口缺失/覆盖拒绝/新test入口禁用/独立读者初始scene解析FAIL保存。source尚未登记新derived-proof/guard/控制消费，不拿旧五test bdc标签授权。持久档案14816316B、SHA9444969b1f61db258e500e0d9397844576301400693e8e3979a92afb414f90c1，85 payload实际完整同名写入/读SHA通过；RUN build/contact_controller_development_source_20261013，[报告](../results/CONTACT_CONTROLLER_DEVELOPMENT_SOURCE_VALIDATION.md)/[构建](../guides/CONTACT_CONTROLLER_DEVELOPMENT_SOURCE_BUILD.md)。realH0/runtime=false，GOAL ACTIVE、离线未ACHIEVED。

### 14.36 观测forecast的同源身份绑定

2026-10-13，OBSERVED_FORECAST_TRACE_ID_BINDING_FIXED。原adapter给packet统计kind id、给trajectory具体episode provenance，导致Full/nominal同输入实际前端InvalidInput、零backend；旧共同任务未到terminal而漏检。共享一行令packet id=trajectory provenance，artifact/proof/原四球/201均值/stamp/H/epoch/33物理/所有门不改。原FAIL保存，两个request及201源点before/after逐字节相等，只packet trace id修复。

新actual及独立通过：Full原必要空集/0solver，nominal原非零执行误差raw0/Bound/私有witness，60真实迭代状态最大独立2.462325e−12、200连续cell min path1.559257e−5/min terminal.001272116，零command/plant。50.026162ms>50ms新workflow FAIL保持，不能称控制采用或着陆。相关source4 GTest与独立3005frames/403005points/60100endpoints通过；273invalid/442非零age/534固定state拒绝/16严格H尾点保留。

持久raw1878612B、SHA58c392a194a17d32cd495371da3257076eb55efd69775add1af2d32abfff2c10，163 payload实际完整同名恢复/读SHA通过。RUN build/contact_observed_forecast_binding_20261013，[报告](../results/CONTACT_OBSERVED_FORECAST_BINDING_VALIDATION.md)/[构建](../guides/CONTACT_OBSERVED_FORECAST_BINDING_BUILD.md)。该修复归adapter新snapshot，原core/冻结baseline未改；新的development source尚待新proof接纳和接近/cache实现，GOAL ACTIVE，离线未ACHIEVED。

### 14.37 独立development源的连续预测与消费

2026-10-14，CONTROLLER_DEVELOPMENT_SOURCE_CONSUMPTION_VERIFIED_WITH_DEADLINE_FAIL。原canonical域同noise/dropout/20Hz/30s/exact odometry/原Estimator config2，独立五development来源export及完整propagation核验通过，原statistical artifact/qualification flags及字节不改、不生成新controller test。3005 origin/1997 H1/1008 H0、401397 dense点和60100全部端点保持；独立mean最大2.220446e−16/球5.551115e−17，未来301以后的观测修改不影响此前估计/payload/dense/endpoint byte，unknown/NaN负例保存。

新proof SHA c70fab895cc89c5a50222d88d0a47b0d54df5ff480223b1c91211ef1d16c9af5绑定来源/域/原statistical与独立连续证据；只为两个固定proof/身份表注册，旧bdc/Known默认不变、Runtime/ROS仍拒绝。guard/finite false-known/candidate/general/delay/Source/forecast一致透传，51.998mm floor、age0/H≤1/caps与原39/42不改，Role混用/零球/非unit/超时/未知contract拒绝。Python消费入口先核完整source/export/proof SHA，不用label替代认证。

新3实际GTest+finite边界1组、独立6010配对输入/60实际solver状态/200连续cell通过；39/42最大8.881784e−15，实际state动力学1.184164e−11，min path.000121794764/min terminal.00139308515。Full必要空集/0solver，Nominal数学fixture actual raw0/Bound，但工作流60.474485ms>50ms新FAIL完整保存；零command/plant，无controller实际接近/着陆资格。15旧Full/window等入口、delay2/独立、old Source4/完整独立与新安全33/571/604colcon通过，0error/failure/skip。242对象/1422 current依赖/源码及运行库记录。原低层22未本轮重跑，新contract七边界与真实求解另测，不扩大旧snapshot。

RUN build/contact_controller_prediction_input_20261013，[报告](../results/CONTACT_CONTROLLER_PREDICTION_INPUT_VALIDATION.md)/[构建](../guides/CONTACT_CONTROLLER_PREDICTION_INPUT_BUILD.md)。完整持久标准raw154134976B、SHA3f56908b497b0d59d8557d17bb859bb3b500bf1090124f0aa2faccf3fe2feccd，2047 payload/903775441B实际完整同名写入/fsync/读SHA核验通过；current primitive验证不等于完整控制任务。接近/H0/cache/恢复/新独立controller评价仍待NEXT；仿真统计条件不是真实概率，realH0/runtime/execution=false、GOAL ACTIVE、离线未ACHIEVED。

### 14.38 Development观测预测的实际接近与有限缓存

2026-10-14，OBSERVED_APPROACH_REPLAYED_WITH_FINITE_SOURCE_ABORTS_AND_KNOWN_REGRESSION_FAILS。新增test-only proposed接近，复用原Rule/MotionPredictor/下降/native，保留原控制球投影及原Continuous Coverage；冻结baseline/core/原球/所有门不改。五原development源实际及全量独立退出0：11369执行步/799新控制/193合格H0缓存周期/101未资格bootstrap，275完整1s footprint负结果原样另存，另验较短完整前缀；actual逐步39负样本0，11369 terminal全拒绝、0terminal命令。全部五任务在原长失效的10.85–10.95s耗尽H≤1缓存后有限中止，高度参考1.412–1.468m，无reset或新未来source。

独立159800完整cells/310990 Decimal cell checks、actual exact-ZOH/native/39/42及799测量/下降参考通过；margin差1.364242e−12、actual state8.881784e−16、actual metrics4.547474e−13、native float2.980232e−8。1098控制决策周期含5结束tick mean/P95/P99/max=5.900929/9.406510/9.752680/14.435600ms、0miss；799新请求子集mean8.109037ms。上游sensor/estimator/export/Source初始化与事件输出末尾/plant不在此API内，不能当完整链计时或覆盖原超时。

相关native9/Coverage23/rollout18及float reader通过；原vertical/bridge各1GTest FAIL、ideal-double FAIL完整复现，CTest4pass/3fail/2依赖skip，两个直接独立旧任务reader数据通过仍保留原locked WAIT、reset-fresh和native-double安全FAIL。没有改冻结输入/断言，不称全回归通过；另在全新目录实际colcon build/test/test-result完成33审计C++/571GTest/604colcon，0error/failure/skip；新两test为单独入口，不混入包级计数。低层22未本轮重跑仍归旧snapshot。单独接近54对象/819依赖和运行库/6binary/10库、package77对象/1263依赖/33binary/30库分别记录。

RUN build/contact_observed_approach_execution_20261014，[报告](../results/CONTACT_OBSERVED_APPROACH_EXECUTION_VALIDATION.md)/[构建](../guides/CONTACT_OBSERVED_APPROACH_EXECUTION_BUILD.md)。主持久raw77039804B、SHA062b5dbbd544e50534d6c66ce4dc804a957472e8dab194a9e1de306645a100b3，1436文件实际完整写入/fsync/读SHA通过；追加package档案8048632B、SHA4b8c176730bf330b31a538ae76ddd1785863fd99c1fd95b19e7742526ff2a6a7，1043文件实际完整写入/fsync/读SHA通过。仅development接近数据，无一般终端窗口/COMMIT/NMPC/RECOVER/触地或概率资格；realH0，完整链仍未验收，GOAL ACTIVE、离线未ACHIEVED。

### 14.39 原恢复后冷QP失败的同输入修复

2026-10-14，SAME_REQUEST_COLD_QP_FAILURES_REPAIRED_AND_EXECUTION_REPLAYED。原19validation raw4+bounded HEAVE同20 actual request逐SHA恢复，未改core前FIXED/MERIT40次皆首QP/alpha0失败。已有explicit fixed nominal冷QP失败后仅有界一次全reset与同请求有界制动冷rollout；失败iterate不作seed，默认MERIT/single-call/N1/validated refinement不变，39/42/100iter/KKT/动态/50ms/1s累计门不改。原20 raw4 first attempts及默认MERIT失败保持。

20新solver raw0/validated、独立323初值/323解通过，seed差7.105427e−15/exact7.767191e−11；再按原source/offset1传播球送同20原请求完整Candidate/Coverage，20Bound、3230cell独立通过，margin差2.825518e−14，complete candidate max38.375524ms/0miss；纯probe0command/plant。边界检查无future泄漏/失败清history/single-call/N1通过。

实际原五motion/四fault的9任务及完整独立通过，3000 source原字节同；29326步/247terminal/81recovery/13ack/85dispatch与receipt/3069候选状态，五motion两Tc/两恢复，四故障有限退出。正常native90负样本保持、recovery/终端门违规0。2827完整周期含结束mean/P95/P99/max=.891050/6.685573/20.890013/37.267194ms，0miss；只是已列known有限域，不覆盖原deadline或上游生成。actual_touchdown=false/landing_success=null。

相关13窗口/owner/coverage入口通过；独立低层22首次18pass/4缺运行库启动FAIL保留，原env后四项分别pass；新fixedROLL/HEAVE/prereplay通过。新安全colcon33/571GTest/604通过，排除launch/flight。fixture旧schema/namespace/来源锚点三类新FAIL保存，不修改原输入。129实际对象/860依赖最终SHA复核相等。RUN build/contact_recommit_cold_initialization_20261014，[报告](../results/CONTACT_RECOMMIT_COLD_INITIALIZATION_VALIDATION.md)/[构建](../guides/CONTACT_RECOMMIT_COLD_INITIALIZATION_BUILD.md)。持久主差异档案151658352B、SHA2260457e94969b6dc63b05eebbf1bc7cc6d1defcb935c91c799aafff4deece7f，12316逻辑文件/2732988621字节逐文件实际写入/fsync/读SHA通过，含5344payload/3801别名/3171旧成员引用；依赖原93638d档案不改。package8195844B、SHA95ee54231bf38ce6dc3fb21f29e2dd793750dc7e4481651b6a436130a4409333，1112文件/70399368字节同样通过。两者未同时保留全数据目录，完整保留恢复分支未作全量同时测试。首次ENOSPC/exit1/181264384B不完整压缩件SHA836e18及日志完整持久保留，逐SHA恢复后只回收自身旧输出重复副本，旧archive与FAIL仍可恢复。真实H0/原stats不改，观测续接/其余numerics/公平first-touch/上游完整time仍欠，GOAL ACTIVE、离线未ACHIEVED。

### 14.40 当前初始化策略下的三目标共同执行矩阵

2026-10-14，CURRENT_THREE_OBJECTIVE_MATRIX_REPLAYED_WITH_REMAINING_FAILURES。直接复用CommonContactMission/原reader，保留原三臂cold-gap OFF配置，仅新目录和已验证结束周期录制；无控制源码或基线改动。FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY各48实际及全量独立退出0，3600源/723600点三臂与原输入字节同、每臂51个冻结baseline native/step/trial文件字节同；三个实际链接库的54生成文件SHA分别不变，419执行前源码文件相同。

三臂实际步175407/174813/176234，terminal采用360/309/414，恢复采用100/98/119，恢复路径违规各0；完整周期miss5/7/2，max132.766759/191.050414/53.034929ms。总526454步/1083terminal/317recovery/3056恢复步/10311候选状态，正常native149670路径负样本保持。TRACKING A-ATT与IMPACT A-PRED均前三运动各18terminal后恢复、ROLL/COMBINED完整时限FAIL，FULL五A-CP完整时限FAIL保持，不由其他ON实验覆盖。1259独立diagnostic最终1253raw0/6raw4，六为TRACKING A-ATT ROLL tick271短N6..1，N6..2制动冷仍失败，原attempt/input均保存，未推断不可行。旧九raw2及全部FAIL仍保留。

50824完整周期含实际结束/迟到拒绝 mean/P95/P99/max=.307397/.183109/8.529333/191.050414ms、14miss；window1280/solver1259/backend1259及3798全样本重读archive核原每臂统计完全相同。只是原controller边界，不包含上游源/观测估计/plant或退出大导出，不宣称WCET、触地/真实概率。actual_touchdown=false/landing_success=null。

各35objects/780deps/2binary/10runtime libs记录；三个period实际回归通过。未改变源码，按419 source/1263 package及原860依赖SHA相等复用13相关/22覆盖/33-571-604旧安全包检查，没有宣称本轮重跑。RUN `build/contact_objective_common_execution_20261014`，[报告](../results/CONTACT_OBJECTIVE_COMMON_EXECUTION_VALIDATION.md)/[构建](../guides/CONTACT_OBJECTIVE_COMMON_EXECUTION_BUILD.md)，完整144指标、误差/约束/失败分类、50824周期及3798子边界样本交付。三个标准持久档案full/tracking/impact为240906940/228065500/269454420B，SHA3cc5d2800dc2d3d80bffdb07bfc6fbcec8258b872f9fafeab697b07eb64e7f6c / 4f8ae3c1269ead4d1b4b8bdd6fe5b7c5833b6aba30585550536aa10a2a0f34cd / 73ff958ef00d5e9224f06277a9f1f1b5ef7791ecc936d61a49810ed12d3d6ac4，5722/5574/5934文件实际逐文件写入/fsync/读SHA通过，非全量同时展开。仅回收精确可从原不变archive恢复的自身输出副本，旧FAIL/input持久字节不改。剩余14时限/6数值/观测链/实际first-touch仍未完成，realH0、GOAL ACTIVE、离线未ACHIEVED。

### 14.41 四足速度约束下的必要竖直可达性

2026-10-15，VERTICAL_CAPTURE_NECESSARY_EXCLUSION_VERIFIED_WITH_COMPLETE_PERIOD_FAILS。Candidate原prepare/3D球后、solver前新增zero-time-ball/upright RK4域的必要竖直松弛，保留原3D字段/所有物理及39/42/KKT/动力学/50ms门。原六TRACKING A-ATT ROLL tick271 N6..1请求不改，独立Decimal70/10个Fraction LP顶点问题验证最小实际分离.007903204717m，0backend/command/plant；适用域外未排除不授权。新5GTest及同输入独立重放通过，不声称全域formal或真实概率。

当前三目标库各48任务实际及全量独立通过，三臂3600源/723600点与原输入相同、各51冻结baseline文件字节同、各54生成模型文件不改。526715执行步/1101接触前terminal/322recovery/3104恢复步，恢复路径违规0；正常native149670负样本仍保留。1272实际solver最终诊断raw0，另1101 accepted副本不混计。50849完整周期mean/P95/P99/max=.303483/.182393/8.482848/170.844052ms、13miss；window/solver/backend1300/1272/1272，3844子样本从持久档案重读核原统计。计时仍原controller边界，不含上游/plant/末尾大导出，不是WCET。FULL/TRACKING各五A-CONTACT、TRACKING A-ATT ROLL/COMBINED、IMPACT A-PRED COMBINED超时保持。IMPACT本轮耗时改变一终止分支，不覆盖旧14miss/原六raw4或其他历史FAIL，不推断统计收益。

相关12项首次11pass/1readerFAIL，修正独立读者读取原球后直接重放通过，整次exit8保留；两旧GTest只更新同短输入的必要排除预期并强化无backend/正分离。新低层22实际全通过；隔离包首次构建中断后同源码/命令续建及33审计C++/571GTest/604colcon通过、0error/failure/skip。编译对象/依赖/运行库、全部输入/轨迹/约束/失败/计时及初始测试、存储、环境FAIL保存。三标准共同档案5722/5562/6008文件，模块4185/安全包1844文件，均实际逐文件写入/fsync/读SHA通过；只回收已验证自身重复副本，保留旧证据原逻辑路径与SHA。RUN build/contact_vertical_capture_reachability_20261014，[报告](../results/CONTACT_VERTICAL_CAPTURE_REACHABILITY_VALIDATION.md)/[构建](../guides/CONTACT_VERTICAL_CAPTURE_REACHABILITY_BUILD.md)，完整封存见RUN seal_complete.json。13超时、观测链续接/新独立controller/真实命令首次接触仍待验收；actual_touchdown=false/landing_success=null/realH0/runtime=false，GOAL ACTIVE、离线未ACHIEVED。

### 14.42 有限机会调度与Center冷预留共同任务

2026-10-15，BOUNDED_COMMON_SEARCH_REPLAYED_WITH_TWO_DEADLINES_AND_FIVE_NUMERICAL_FAILURES。common test runner新增显式默认OFF的有限搜索选择，复用原WAIT每tick最多2尝试/轮转、pending/Tc锁定与Center冷预留；共享Candidate/window/solver/owner/native、模型及所有39/42/KKT/动力学/50ms门不改。三臂各48实际任务、原全量动力学/约束独立重放与新调度核验通过；3600源/723600点及75首请求字节同原，每臂51冻结baseline文件字节同，三种实际链接库各54生成文件不变。

529505实际步/1271接触前terminal/386recovery/3727恢复步、恢复路径违规0，正常native149670负样本保留。FULL/TRACKING/IMPACT分别450/407/414 terminal，完整周期17059/17044/17013，miss0/0/2、max42.243948/38.339781/52.489204ms。总51116周期mean/P95/P99/max=.314543/.197040/9.575141/52.489204ms，window/solver/backend1503/1443/1443共4389子样本从档案重读核统计。只是原controller边界，不含上游/plant/末尾导出，不是WCET。全部30060端点记录中1448 TRIED/28612 UNTRIED、1428自然过期，未试不判不可行。

IMPACT A-PRED ROLL/COMBINED首N20各一次端点内nominal+两refine共3真实求解仍完整超时，不能靠减少另一个端点解决。TRACKING最终5 raw4为四Center N1及A-ATT ROLL N6；另21 raw0仍原门拒绝（18 terminal硬约束/1原始负gap/2预留lower），全部26 SolverRejected及5 Unreachable保持。原失败request/result逐SHA另存；原13/14/六短域和全部历史FAIL不覆盖。当前模块未满足全组三臂0完整周期超时目标，未以raw0当物理PASS。

新调度6种篡改自检及三臂记录核验通过；预算3 GTest/window任务共2 CTest、新三period回归通过，非法配置2项在common binary构建前拒绝。初始读者成功reason/数值flag误判及重复输出路径FAIL保留。原低层22/安全33-571-604仅在90对象/707依赖/35binary/11库及77对象/1263依赖/33binary/30库SHA相同范围复用，未宣称重跑；本轮各35对象/780依赖/2binary/10库与新回归37对象/781依赖另记。

RUN build/contact_bounded_common_search_20261015，[报告](../results/CONTACT_BOUNDED_COMMON_SEARCH_VALIDATION.md)/[构建](../guides/CONTACT_BOUNDED_COMMON_SEARCH_BUILD.md)。三标准档案6082/5958/5934文件及辅助725文件已实际逐文件写入/fsync/读SHA通过，只回收已验证自身重复输出，旧FAIL/dirty/冻结baseline保持；完整metadata/收据见RUN seal_complete.json。当前2完整超时、5 raw4及其他原门拒绝待同输入分析，观测恢复/新独立controller/实际首次接触仍未验收；actual_touchdown=false/landing_success=null/realH0/runtime=false，GOAL ACTIVE、完整离线未ACHIEVED。


### 14.43 保持预测冷预留共同任务

2026-10-15，当前非certifying初值按原mean法向平移/误差尺度与角速度球选择，显式common配置扩至A-PRED；所有原硬约束、20端点、两次预算与50ms保持。三库45首请求独立重放、A-PRED15/15 Bound；全seed空区间raw4、path-only超时、TRACKING HEAVE回归及修正前全部FAIL保持。

三臂144实际任务、529777执行步、1289接触前terminal/391recovery、恢复违规0，正常native149670负样本保持。3600源/723600点、75首请求和每臂51冻结baseline字节同原。51142完整周期mean/P95/P99/max=0.318697/0.196901/9.843579/54.448765ms，1miss；仍有5个原输入raw非零及其它原门拒绝，不把raw0当物理PASS。该计时不含上游/plant/末尾导出，不是WCET。

新12相关实际/独立回归、三period及安全33/571/604通过；各对象/依赖/运行库精确SHA另存，未宣称重跑原低层22。完整轨迹/失败/计时、源快照、命令/配置/退出码/日志SHA及五主档案均实际逐文件恢复核SHA，通过后仅回收自身重复输出。RUN build/contact_held_prediction_cold_reservation_20261015，[报告](../results/CONTACT_HELD_PREDICTION_COLD_RESERVATION_VALIDATION.md)/[构建](../guides/CONTACT_HELD_PREDICTION_COLD_RESERVATION_BUILD.md)，最终metadata/收据另存。已见开发域不是未见测试；连续观测恢复、未见controller、上游时限与真实采用仿真命令首次接触/驻留待验收。actual_touchdown=false/landing_success=null/realH0/runtime=false，所有禁令不变，GOAL ACTIVE、完整离线未ACHIEVED。

### 14.44 冻结确认周期与实际相邻预留下界

2026-10-15，原IMPACT A-PRED COMBINED tick272保持原request字节、actual previous及有序实际donor；仅显式held冷预留允许相邻已完整验证witness的lower移位/max作非认证初值，previous不匹配仍RESET_COLD，不复用控制/primal或证书。该请求从3次求解减为1次，完整共同周期54.448765→22.825613ms；原600 source/120600点的一项完整任务297周期mean/P95/P99/max=0.676875/4.175669/12.231331/48.162693ms、0miss。18 terminal及5恢复命令被实际消费，3079小步独立重放，恢复违规0，正常native10个负样本保留；止于RECOVERED_NO_TOUCHDOWN，不是着陆成功，也不能外推新144组均通过。

123冻结请求、10850 coverage cells、761曲率事件及原lower/actual previous独立核验；原TRACKING负gap276获原门Bound，5 raw4及20原门拒绝仍FAIL。四Center N1已独立定位到固定入口gap与refinement下界矛盾，仅证明内层构造问题，不证明原物理不可行。prefix全4N维谱/rho门保持；仅诊断复制/前缀/更复杂分块的中间超时和全部FAIL保留，分块版未采用。reset/失败/序号跳变保持原cold；新4个低层/独立、12相关及包33/571/604通过，不宣称原低层22全部重跑。

RUN build/contact_frozen_confirmation_20261015，源码/对象/依赖/实际库、全轨迹/计时/失败及恢复SHA见[报告](../results/CONTACT_FROZEN_CONFIRMATION_VALIDATION.md)、[构建](../guides/CONTACT_FROZEN_CONFIRMATION_BUILD.md)和[证据索引](../results/CONTACT_FROZEN_CONFIRMATION_EVIDENCE_INDEX.json)。该计时不含上游/plant/任务后导出，仍非WCET；已见开发域不是未见controller测试或真实概率。完整三目标矩阵、N1/A-ATT/其余拒绝、粗传感器长失效恢复、异步时延、完整上游和真正首次接触/反弹/驻留待完成。GT边界与全部运行禁令保持，完整离线未ACHIEVED、GOAL ACTIVE。


### 14.45 固定入口预留与四个原N1

2026-10-15，共享advance仅对第0节点已有足够coverage的纯状态行保留已提交lower，避免推力增量收紧时把不可改变的入口gap下界外推成内层矛盾。39/42、strict gap、KKT/动力学/50ms、原误差球/物理参数、所有控制/后续/terminal原公式均保持。新注册小用例先在旧core实际FAIL后通过；原所有FAIL保持，未以raw状态推断原物理不可行。

原121 TRACKING请求/actual previous逐字节同，实际有序donor重新求解，四Center N1首轮仍为相邻移位primal、后续原同请求收紧均raw0并Bound，完整candidate调用0.784992–0.863108ms；与旧donor初值最大差1.289e-9，未放宽原1e-8许可，不声称donor比特同。当前100 Bound，剩余A-ATT ROLL N6一raw4及18 terminal/2 lower原门拒绝；原20拒绝仍FAIL。独立10500cells/746全4N曲率事件及actual donor/非减lower核对通过。原IMPACT两请求/390cells/23事件也通过，tick272完整candidate22.197425ms；前轮完整共同周期及297周期0miss归前轮源码，本轮未将candidate计时冒充完整周期。

三variant公式实际/独立通过，新空Release16相关CTest含原reservation/五恢复实际与独立全部通过。当前109对象/737依赖/5binary/11库及最终源码SHA另记；原package图1263依赖核SHA未变，原33/571/604保留但本轮未重跑。源码、命令/env/配置/退出码/日志及所有旧新FAIL封存，实际有界逐文件恢复核SHA，详见[报告](../results/CONTACT_CAUSAL_RESERVATION_VALIDATION.md)、[构建](../guides/CONTACT_CAUSAL_RESERVATION_BUILD.md)与[证据索引](../results/CONTACT_CAUSAL_RESERVATION_EVIDENCE_INDEX.json)，RUN build/contact_causal_reservation_20261015。仅回收已先恢复核SHA的自身精确副本，原档案/FAIL/dirty/暂存内容保持，无stage/commit/push。

剩余拒绝、当前完整三目标共同矩阵、粗传感器长失效恢复/连续续接、新未见controller测试、非对齐时延/含上游耗时及实际命令首次接触/反弹/驻留均未验收。当前为已见开发回归，无实际触地/着陆成功或真实安全概率；realH0/runtime=false、全部运行禁令保持，完整离线未ACHIEVED、GOAL ACTIVE。


### 14.46 原actual previous推力slew的必要捕获界

2026-10-15，screen_vertical增加原actual previous及3N/步slew、原margin/memory/四元数残差外扩的自由位置上界，与旧末速度LP取min；全部物理/39/42/strict gap/KKT/动力学/50ms门及原时间/姿态域保持。原A-ATT ROLL tick278 N6先实际复现两次cold raw4，再以同request/actual previous独立证明14.787114mm正分离，solver前必要排除、0backend/0witness/0命令，无换输入/搜索/恢复替代。并非找到可行控制或着陆成功。

原ROLL15及全121请求实际有序重放完成，当前100 Bound、20原门拒绝和1必要排除；四N1及276仍有真实witness。全部121原SHA、37适用bound、前轮100 Bound未误排除由70位Decimal独立核验；120 solver请求coverage和744全4N曲率事件重放通过。原六负例/10小LP顶点、350条独立RK4残差抽样/5600阶段、12相关实际CTest通过。全121完整candidate调用mean/P95/P99/max=8.977472/21.269294/24.428558/41.309903ms，0miss，仅API边界，不是新完整共同周期/三臂矩阵或WCET。

剩余18 terminal及2预留下界拒绝的独立末态检查均定位第27行，terminal stage的deck/physical与request相同；cached inequality=0与物理行不足的原因尚待核对，不先假定容差问题。原FAIL保留。包33/571/604、22低层及完整144组未重跑，不能外推。当前均为已见开发回归，不是未见controller或真实安全概率。

RUN build/contact_thrust_slew_capture_20261015，详见[报告](../results/CONTACT_THRUST_SLEW_CAPTURE_VALIDATION.md)、[构建](../guides/CONTACT_THRUST_SLEW_CAPTURE_BUILD.md)、[当前证据索引](../results/CONTACT_THRUST_SLEW_CAPTURE_EVIDENCE_INDEX.json)。完整64,505,568字节/2139文件/680链接已持久分卷保存，并从持久卷逐文件实际写入/fsync/读SHA、逐链接重建核验；小证据及最终源码/metadata亦实际恢复。实际ENOSPC与临时索引阶段保留。仅迁移已持久封存并实际恢复验证的自身副本：旧35份冻结副本原路径读取相同SHA的RAM缓存，重启按索引从旧metadata恢复；旧第二分卷移位到当前RUN p2.bin，原路径/SHA保持；小metadata实体移至本项目新store目录，原路径/SHA保持，新索引为普通JSON。具体映射见索引，不混用RAM与持久恢复凭证。全部旧档案/FAIL/dirty/暂存保护，未stage/commit/push；观测恢复、新独立controller、异步时延/上游计时、实际命令首次接触/反弹/驻留和三臂矩阵仍未完成。realH0/runtime=false及原禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。

### 14.47 共同终端约束的成本对照与原拒绝机制

2026-10-15，原20 TRACKING raw0拒绝经实际生成h_e、同z_N/p_N/lower及独立物理逐项核实：旧inner按已登记消融将terminal24..41置1，外full42正确拒绝，并非缓存错误。原库/20 FAIL不改、不改称PASS。新增默认OFF的共同约束cost-only选择，三臂72点/臂值及Jacobian/Hessian/有限差分预检通过；原默认18点及错误scope拒绝保持。canonical/math generator和全部原门不变。

新协议原121请求有序实际重放/actual previous逐字节不变，116 Bound、4数值失败(raw2/4/4/4)、1原N6必要排除；原100正例全部保留，原20输入16新协议Bound不冒充旧FAIL修复。新donor按原匹配门自然产生，不声称与旧库donor数值相同。独立13,100coverage cells最大误差1.2529667077097392e-10；116完整曲率事件误差2.842170943040401e-14，另758仅核标量。9 C++ targets/201 GTest及3 Python共12 CTest通过，首轮选择器/读者/ENOSPC失败完整保留。

全部121 candidate API mean/P95/P99/max17.555407/21.415602/23.805232/929.915134ms，1miss来自新NoAtt ROLL tick276 attempt0 raw2，不能报时限合格；不含上游/完整controller周期。没有plant推进或新完整三臂矩阵，未重跑整包或旧IMPACT完整任务。RUN build/contact_terminal_constraint_consistency_20261015，[报告](../results/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_VALIDATION.md)/[构建](../guides/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_BUILD.md)/[索引](../results/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_EVIDENCE_INDEX.json)给出持久封存与实际恢复状态及缓存映射。长视觉失效恢复、未见controller、非对齐时延/上游完整时限及实际采用命令first-touch/rebound/驻留仍待验收。所有禁令保持，接触前不称着陆成功，GOAL ACTIVE、完整离线未ACHIEVED。

### 14.48 原previous率与推力slew的逐步必要捕获界

2026-10-15，screen_vertical复用原geometry/Ez/Ev及控制/误差约定，以逐步rate-slew的RK4角度上界和Tlo/Thi形成独立加速度superset，按末速度预算求必要LP。原共同约束NoAtt ROLL tick277 attempt1 N7保持原request/actual previous/ordered history，正分离50.406921mm，0backend/witness/命令/plant，完整调用.072131ms；原N6必要排除保持并加强至107.273972mm。仅正分离才排除，非零时间球/域外仍未排除，未修改原任何候选/执行门。

实际原121队列116 Bound/3数值失败/2必要排除，前轮全部116正例逐项保持。独立70位Decimal重建65适用界，含initial-v与非恒定容量10顶点及原10顶点、原13,100 coverage cells/39/42/lower/轨迹通过；114完整4N事件最大误差2.842170943040401e-14，758仅核标量。12 CTest（9 targets/201 GTest与3 Python）及最终caller 2 GTest/121界复核通过；上一轮221文字误计已按原XML更正，旧封存文本保留。

全部121完整API mean/P95/P99/max19.102453/23.267790/25.430020/1031.066421ms，仍1miss，来自N10 raw2/100SQP/QP9912次及互补残差.068636；N9/N8另raw4。原提前制动初值实验未改善，未采用并恢复solver原SHA，全部FAIL单独封存。计时不含上游/完整controller/plant，不是WCET；当前未重跑原IMPACT完整确认任务或三臂共同矩阵。

RUN build/contact_causal_capture_initialization_20261015，[报告](../results/CONTACT_STAGEWISE_CAPTURE_VALIDATION.md)/[构建](../guides/CONTACT_STAGEWISE_CAPTURE_BUILD.md)/[索引](../results/CONTACT_STAGEWISE_CAPTURE_EVIDENCE_INDEX.json)给出三个runtime、metadata、实际恢复及缓存映射；所有输入、FAIL、baseline、dirty和原暂存保持。完整共同矩阵、长视觉失效粗恢复、未见controller、非对齐时延/上游全耗时及真实采用仿真命令first-touch/rebound/finite-settle尚未验收，所有运行禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。


### 14.49 冻结正定QP互补循环与原N10修复

2026-10-15，保持原121队列/request/actual previous、实际有序donor，在原NoAtt ROLL N10失败后只读取得真实full/condensed QP和HPIPM选项。40维切空间H最小特征值.00561375，原stationarity约3.4e-13而互补.068636；修正后精确QP重建逐数组roundtrip保持，原cond_pred_corr=1仍100次失败，仅置0普通Mehrotra以8次达到互补9.09e-11。共享configure_problem固定该一个数值选项并记录实际读回值；不新增搜索/初值/重试，不改原任何门、成本/物理/误差球、100次上限及50ms。首版错误转置及漏refine lower独立工具FAIL保留并撤销资格，不把独立QP解喂controller。

无采集器原121有序验收117 Bound/2 raw4(N9/N8)/2必要排除(N7/N6)，原116 Bound全保留，N10原929.915/1031.066ms→10.414933ms raw0，4+3 SQP/33+24 QP；全部121 API mean/P95/P99/max10.098205/21.883892/23.180123/24.735391ms、0miss。仅补N10完整矩阵导出的同队列重放最大23.418443ms也0miss，第二次不作为未见数据或择快。独立13200 coverage cells、22全4N曲率事件及实际lower/39/42/strict gap/轨迹通过；实际最终primal/dual/runtime p/每次lower重算NLP stationarity1.84e-12、互补9.31e-11，未用cache冒充独立证明。

新IMPACT原完整确认任务600源/120600点从原持久档案实际恢复与新源字节同，原tick272请求/actual previous同，完整周期22.961482ms。297周期mean/P95/P99/max.694107/3.715950/12.557072/49.022466ms、0miss；18 terminal/5 recovery实际消费、3079小步独立重放、恢复违规0，正常native10负样本保持。RECOVERED_NO_TOUCHDOWN、实际最小gap约2.630mm，无触地/着陆成功。计时不含上游/plant/任务后导出，不是WCET或全144矩阵。

相关9 targets/201 GTest与3 Python通过；首次临时存储满导致3用例导出异常及依赖Python未运行，保留退出码8/中间文件，封存实际恢复后仅受影响项新目录重跑通过。未重跑原低层22/整包33-571-604。RUN build/contact_qp_complementarity_20261015，[理论](CONTACT_QP_COMPLEMENTARITY.md)/[构建](../guides/CONTACT_QP_COMPLEMENTARITY_BUILD.md)/[报告](../results/CONTACT_QP_COMPLEMENTARITY_VALIDATION.md)/[索引](../results/CONTACT_QP_COMPLEMENTARITY_EVIDENCE_INDEX.json)列出采集/首次验收/矩阵重放/首轮回归/最终runtime及metadata、源码/77对象/799依赖/11库SHA和逐成员实际恢复。仅回收已核验自身成功导出/历史对象缓存的精确重复占用，所有原FAIL、冻结输入/baseline、dirty及sole staged计划保持，未stage/commit/push。

原N9/N8、当前三目标完整共同矩阵、长视觉失效粗传感器恢复/连续续接、未见controller、非对齐时延/上游全耗时及实际采用命令first-touch/rebound/finite-settle仍未完成。旧inner消融20FAIL不覆盖；仿真校准非真实安全概率，GT边界与全部运行禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。


### 14.50 跨步推力slew必要界与原N9/N8闭合

2026-10-15，原NoAtt ROLL N9/N8各两次cold raw4的线性子问题失败仍不由raw判不可行。新增必要位置对偶保留原3N/步推力slew耦合，将正负推力目标系数配为原差分不等式；无新QP/初值/搜索/配置/依赖，原物理/39/42/KKT/动力学/strict gap/50ms和控制策略不改。先新断言旧core完整121真实FAIL，再在新空Release验证原121/request/actual previous/实际history：117 Bound、4必要排除、0数值或coverage失败，原117 witness的初值/最终primal/dual/lower及历史来源与前轮持久档案完全相同。

原N9/N8必要分离16.816641826/80.802070103mm，0backend/witness/命令/plant，完整API .252939/.091619ms；N7/N6加强至128.688846365/164.460099911mm。全121 API mean/P95/P99/max9.797249/21.311859/22.965063/24.204385ms，0miss，仅候选API边界。实际guard末态误差球重新导出，四分离与原ordered evaluation逐位同；70位Decimal重建65适用界、243精确小顶点、全部121输入及球单调/invalid检查通过。早先手工末态球探针保留但不替代实际guard证明。

独立117完整轨迹/13200coverage cells及39/42/strict gap/lower通过，18完整4N事件最大误差2.84e-14，另756仅核成功标量。9 targets/201 GTest和3 Python最终通过，另必要界2 GTest和实际guard导出1 GTest通过。首轮旧bound读者断言FAIL已同步新公式后仅该Python重放通过，日志不覆盖；旧stagewise专用CLI保持旧档案口径。原旧inner消融20个full42正确拒绝不覆盖；当前共同约束同20输入17 Bound/3必要排除，原N6另必要排除，不把新协议结果冒充修复旧负消融。

当前源码原IMPACT完整确认任务600源/120600点从旧持久档案实际恢复后字节同，原tick272请求/actual previous同，完整周期22.619018ms。297周期mean/P95/P99/max.666295/3.876831/12.219910/47.581085ms、0miss；18terminal/5recovery实际消费、3079小步独立重放、恢复路径违规0，正常native10个负样本保持。RECOVERED_NO_TOUCHDOWN，无触地/反弹/驻留验收，不含上游/plant/任务后导出，非WCET或新144完整矩阵。

RUN build/contact_slew_coupled_capture_20261015，[理论](CONTACT_SLEW_COUPLED_CAPTURE.md)/[构建](../guides/CONTACT_SLEW_COUPLED_CAPTURE_BUILD.md)/[报告](../results/CONTACT_SLEW_COUPLED_CAPTURE_VALIDATION.md)/[索引](../results/CONTACT_SLEW_COUPLED_CAPTURE_EVIDENCE_INDEX.json)列明原失败、当前队列、相关、mission、真实guard/最终caller及metadata持久封存和逐成员实际恢复。相关与mission大成员在RAM恢复，档案在HOME持久fsync。首次HOME恢复ENOSPC工具退出120、stdout和exit JSON空原件保持，部分8,798,208字节与完整档案成员前缀SHA同且实际完整恢复后才回收副本；不补造失败日志。只去重自身已核验成功导出/相同历史编译缓存，所有原FAIL/输入/baseline/dirty/sole staged保持，未stage/commit/push，未重跑原整包和低层22。

当前共同输入/执行模型下三组权重完整144任务、必要消融、长视觉失效粗恢复与连续续接、未见独立controller、非对齐时延/上游耗时、实际采用命令first-touch/rebound/finite-settle仍待验收。仿真校准非真实安全概率，GT与全部运行禁令保持；GOAL ACTIVE、完整离线未ACHIEVED。


## 14.51 共同约束三组成本完整任务与原始失败冻结

2026-10-15，用户确认共同约束三组成本，旧inner消融及FAIL另行完整保留。当前FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY三臂144任务实际执行和独立数学重放已交付：共同3600源/723600点逐字节同，三组各51份冻结baseline输出实际逐字节同原；529996步、1325终端采用、51162完整controller周期，mean/P95/P99/max=0.296842/0.196033/8.734829/45.866353ms，0miss。仍只有显式known-synthetic开发域，完整周期不含上游/plant/末尾导出，不是WCET或真实安全概率。

当前保留4项数值/原门FAIL：FULL与TRACKING的A-PRED ROLLPITCH tick289 N2 raw4，以及FULL COMBINED tick286 N5、TRACKING COMBINED tick275 N16 raw0后负支撑gap拒绝。各原request/previous/有序history独立冻结，不以恢复退出或其它权重结果替代修复。全部1479请求/2511attempt含7个早期raw4均保留。任务为47 PRECONTACT_MODEL_LIMIT、73 RECOVERED_NO_TOUCHDOWN、24 BUDGET_EXPIRED，未触地。149670原生接近/baseline路径负样本不删除；实际terminal14142步path无负值，恢复3718步按原1e-8独立比较预算违规0，同时保留20个-2.22e-16原始浮点负余量。

采用前重复诊断复制已改为独占返回值所有权转移；默认OFF的成功矩阵精简只作用退出后副本。完整/compact原任务所有控制/轨迹/600源/38请求与非计时字段同一；首次tick271超时与全部工具FAIL保持。当前原IMPACT tick272 request/previous与原失败文件及前轮完整任务逐字节同、603成员实际恢复核同，完整周期24.083808ms，297周期0miss。独立名义39/42/实际lower与12668节点检查覆盖1325实际witness，全部2511选项读回cond_pred_corr=0；394完整4N导出事件和15643标量事件分开资格，不称所有KKT/连续coverage已独立证明。

当前capture/period/search及恢复9场景回归通过；已见50ms对齐恢复29326步、85 dispatch/receipt、247终端采用、2827周期0miss、恢复/Tc违规0。首次RAM ENOSPC原6/9与空/部分文件、截断封存、错误读者均完整保存并按真实scope修正。新旧已完成请求/源及六完整执行同一，第七为精确I/O字节前缀。隔离包33 GTest目标/571 cases、colcon604项均通过；其它包/全部Python CTest未复测。

完整数据/指标/耗时、真实命令/日志/退出码/SHA与持久档案实际恢复映射见[报告](../results/CONTACT_COMMON_WEIGHT_MATRIX_VALIDATION.md)、[构建](../guides/CONTACT_COMMON_WEIGHT_MATRIX_BUILD.md)和[当前索引](../results/CONTACT_COMMON_WEIGHT_MATRIX_EVIDENCE_INDEX.json)。当前事实只证明相应离线开发scope，GOAL ACTIVE、完整离线未ACHIEVED；原运行禁令与GT边界保持。

## 14.52 相邻预留原输入候选与最终矩阵前的回归

2026-10-15，当前共享seed将旧非认证相邻lower在原donor点重表达到当前held参考；固定入口纯状态行保留当前cold seed，未来四脚gap采用既有1e-7正预留，原严格raw gap/39/42/KKT/物理/误差/50ms门不变。四个原FAIL已在原request/actual previous/私有有序donor下验收，最终raw0/Bound；完整API分别1.101/1.084/3.405/7.665ms。59原请求逐字节同、55前缀全部非耗时迭代/lower/参数/witness同原，两个原负gap末态仍严格拒绝。这个重建开关仅存在于专用测试构建。

原IMPACT tick271/272额外历史回归逐项核同原private donor，首轮旧策略tick271出现52.464244ms新FAIL，完整保留。refinement合并改为移动不再使用的attempt诊断容器；同一历史下最终tick271/272为45.283450/22.213071ms，所有非耗时矩阵/迭代字段完全相同。四目标及59请求的118份diagnostic/witness也完全同移动前。61请求共7470连续覆盖小区间独立重放、89完整4N事件与194标量事件分开验证；不外推WCET或所有KKT。最终普通无宏121队列117 Bound/4必要排除、最大29.162654ms，独立重放通过；隔离包33 C++目标/571 GTest及colcon604项、0 error/failure/skip，其它包/所有Python未复测。

最后所有权修改之前的IMPACT中间48任务已实际执行/独立重放，3600源及51 baseline输出同原；17063 controller周期0miss、max43.344472ms，原tick272完整21.331433ms。该中间矩阵有15 PRECONTACT_MODEL_LIMIT、25 RECOVERED_NO_TOUCHDOWN、8 BUDGET_EXPIRED，无触地；不能称最终源码三组矩阵通过。当前完整三成本144任务、相关恢复/连续接管回归、长视觉失效后的粗传感器恢复、未见controller、非对齐时延/上游完整耗时及实际命令到first-touch/rebound/finite-settle闭合仍未完成，GOAL ACTIVE。

命令、配置、全部旧新FAIL、源码/binary/SHA和逐成员实际封存恢复见[本轮报告](../results/CONTACT_ADJACENT_RESERVATION_VALIDATION.md)、[构建](../guides/CONTACT_ADJACENT_RESERVATION_BUILD.md)与[当前索引](../results/CONTACT_ADJACENT_RESERVATION_EVIDENCE_INDEX.json)。中间完整IMPACT需父完整archive+新delta+logical manifest共同恢复，所有7022成员已真实恢复核验；RAM缓存有已核验副本回收及baseline同SHA来源别名，不假设活目录完整。旧共同矩阵、原FAIL和冻结baseline原文件不改；不stage/commit/push，GT边界和全部运行禁令保持。

## 14.53 零附加预留作用域与共同执行回归

2026-10-16，原0470862…正常三成本144任务保留FULL/TRACK各8 raw4与80.250574/59.843449ms超时，原稠密读者FAIL不改。当前核心SHA ccd767877babb645720b46a8c08c709d0dd64ab0467e05fcf7a5255ac64c3d7a，只对原cold seed已启用的脚追加既有正floor，避免将零分支变成首次增量外推；原advance/39/42/KKT/严格gap/误差/物理/50ms/搜索预算不变。16原目标、72相同request、56原失败前缀非耗时字段精确同，最大目标API32.857869ms；独立2640连续区间/122稠密事件通过。scene2=HEAVE、scene3=ROLLPITCH的文字勘误不改输入/旧封存字节。

当前源码无test-control宏的三成本各48任务均实际执行和独立重放，3600source与各51原baseline输出同字节。1500候选全部Bound，2527 raw0 attempt及1中间raw4保留；530180实际步、1350终端采用、51181周期0超50ms，三组max分别32.545018/24.445113/43.326730ms。合计mean/P95/P99/max为0.293021/0.198676/8.529939/43.326730ms；完整144行指标与58284条分边界耗时（含重复）已实际读回核对。原全轨迹149670 path/529698 terminal拒绝计数及逐阶段误差保持，不能称全域零违规。结果45 PRECONTACT_MODEL_LIMIT、75 RECOVERED_NO_TOUCHDOWN、24 BUDGET_EXPIRED，无触地。边界不含上游、plant和导出，不是WCET；95完整4N与16064标量保存事件分开检查，不外推全部witness独立KKT/连续coverage。

原四目标和原IMPACT私有历史共61调用在当前源码再次实际/独立通过，383 JSON除数字耗时外所有字节同父档案，原request/previous/donor不变；IMPACT原tick271/272完整API46.258964/21.940211ms，两原负gap末态仍拒绝。普通原121队列117 Bound/4必要排除、0新增数值失败，独立重放通过。另以生成的隔离harness保留旧前缀/当前target，在原实际命令积分下复现原request/previous/私有历史，完整非耗时诊断和最终primal核同；原tick271/272完整controller周期46.938703/21.872785ms，297周期0超时，tick272实际COMMIT且仅1原机会。3079步/18终端采用、600 source及219完整4N均独立重放，1090成员真实恢复后再次重放同一；上游计时不在此边界内。普通新矩阵前缀迭代与原历史不同的对照FAIL保留，未混用其周期。隔离包33 C++目标/571 GTest、colcon604项0 error/failure/skip；其它包/所有Python未复测。capture/period/search三个相关CTest通过。

九恢复首轮因未显式固定线程环境保留；随后同binary/输入、OMP/OPENBLAS各1的九项均实际执行、完整数据真实恢复及独立重放通过。29326步、247终端采用、85 dispatch/receipt、13恢复确认，2827周期0超50ms，mean/P95/P99/max为0.917487/7.064737/20.424379/34.562170ms；恢复path和固定Tc违规0，90个前接近path拒绝样本保留。原执行steps/native/request与父完整档案逐字节同。新读者可仅选原9组合中的一项，省略选项仍保留原完整9项；公式/预算不变，非法组合实际拒绝。第8项执行成功后的空间守卫FAIL与批次exit1保留，从同一完整staging继续封存，未重跑控制器。当前仅证明已见、50ms对齐的相应scope。

完整记录、原命令/env/退出码/全部新旧FAIL、数据/源码/binary/SHA与缓存恢复顺序见[阶段记录](../results/CONTACT_REFERENCE_TRANSPORT_COMMON_VALIDATION.md)、[索引](../results/CONTACT_REFERENCE_TRANSPORT_COMMON_EVIDENCE_INDEX.json)与[构建](../guides/CONTACT_COLD_SEED_FLOOR_SCOPE_BUILD.md)。大数据不在Git；数字耗时编码保持所有字节且924原历史成员已实际恢复、完整bytes比较并重新数学重放。自身副本回收仅在核验后，原FAIL/dirty/sole staged/baseline/持久档案不变，未stage/commit/push。

29.8秒视频是此前IMPACT/A-PRED/COMBINED已核验执行日志的几何回放，最小间隙2.629532mm、RECOVERED_NO_TOUCHDOWN，不是当前完整链路、SITL或实机录像。长视觉失效粗恢复/连续续接、未见controller、非对齐时延/上游计时、实际采用命令first-touch/rebound/finite-settle仍未完成。GOAL ACTIVE、完整离线未ACHIEVED，GT边界和全部运行禁令保持。


## 14.54 观测长失效的GNSS粗恢复与视觉续接

2026-10-16，仅test-only ROS-free、原五development输入/c70 proof。复用原noisy GNSS模型与GNSS/visual/native primitive，不改变视觉数据/noise/dropout/30s/H≤1/四球/33物理/39/42/50ms；GNSS测量只进粗恢复，GT只进sensor/evaluation，GNSS不生成精确forecast。失效时从实际body/previous连续爬升，重捕获后实际视觉控制续接，不reset plant/native或重标旧预测。最终target共享入口锁住Abort，原同输入接口FAIL保持。

最终同源码五30s任务共30960小步、1047视觉和1617粗采用、10次粗恢复/5次视觉重捕获，续接后313视觉采用。3000决策API mean/P95/P99/max=3.091865/9.797037/10.201182/13.192227ms，0超50ms；未包含上游sensor/estimator/export、最终event/plant或封存，不是WCET。实际39采样负值0，42沿途拒绝30960；最小采样gap .976354534m，未到.5m TestHeight，无一般终端窗口/COMMIT/NMPC/触地或着陆成功。粗恢复没有原连续接触/执行证书，采样通过不外推形式/真实安全概率。

五全量恢复副本独立重放209400完整cells/404350严格Decimal cells；最终guarded任务steps/native/全attempts/metrics四完整文件字节同这些原件、3000非耗时事件同，新GNSS/阶段/目标再独立核算。512个完整rollout path负结果（含19个严格trusted-coverage invalid）完整保留，不扩H或加时间epsilon。750条GNSS测量独立MT/normal/ECEF审计通过，位置差4.192186e−9m、速度0；明确固定工具链模拟域。传输缺失负例在6.5s有限Abort、0粗/终端命令，并完整恢复/独立通过。

80相关GTest+1 Abort与334 native float独立通过；父530 src字节相同，复用旧33/571/604资格，未声称新colcon。所有新旧FAIL、原source/baseline/dirty/sole staged保留。RUN build/contact_observed_coarse_recovery_20261016，完整轨迹/误差/39/42/失败分类/全部耗时见[报告](../results/CONTACT_OBSERVED_COARSE_RECOVERY_VALIDATION.md)、[构建](../guides/CONTACT_OBSERVED_COARSE_RECOVERY_BUILD.md)、[索引](../results/CONTACT_OBSERVED_COARSE_RECOVERY_EVIDENCE_INDEX.json)。base/delta/manifest与缓存bootstrap按索引恢复，不能假设RAM目录完整。核心仍ccd7678，原14.53资格保持；未seen controller/非对齐与上游/一般窗口NMPC/实际首次接触反弹驻留未验收，realH0/runtime=false及运行禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。

## 14.55 逐周期观测估计与可信预测处理

2026-10-16已在隔离ROS-free任务周期内实际执行原Observation→DeckMotionEstimator/config2→predict→连续四球build→一般机会→原接近/粗恢复。完整3005帧与原全部21/201源/失败同一，57545行/1611260数值及整个coarse CSV字节同。原五30s任务30960实际步、313次续接后视觉采用，四数字文件同父全量数学；五完整恢复副本再次独立核新模式/机会/时间。3000决策API mean/P95/P99/max=3.136808/9.819219/10.117605/11.459049ms；计事件/独立plant末尾为3.494132/10.190596/10.500984/11.817168ms，0miss。保留39821 covered eligible端点和60000个负必要gap宽，不当作witness/COMMIT。新3+原投影1+原估计器11通过；新空目录按文档完整构建/源检查/静态30s实际任务/完整恢复独立复核通过。原FAIL/dirty/staged保持。仍为原记录原点exact-odometry同步域，未计像素/噪声生成、装载或非对齐lag；未到.5m、未激活owner/NMPC、未触地，不是完整上游/未见controller/真实安全概率。完整证据见[报告](../results/CONTACT_STREAMED_OBSERVATION_PROCESSING_VALIDATION.md)及[索引](../results/CONTACT_STREAMED_OBSERVATION_PROCESSING_EVIDENCE_INDEX.json)，GOAL ACTIVE，全部运行禁令保持。


## 14.56 实际采用命令的首次接触、反弹与驻留失败

2026-10-16，仅新静态/FULL known-synthetic development ROS-free输入。从原5m初态连续执行原native→一般窗口/owner→18条NMPC→原20ms POSITION确认/ack→固定1s相对反馈；唯一实际13维状态无nominal/GT终点注入，触后actual omega不reset。原Tc1014.55s不变；first-touch1015.3136605033707s，有反弹，最长采样驻留82ms<100ms，主任务与空目录复现均exit1。分类ORIGINAL_WINDOW_MISS_AND_FINITE_DWELL_NOT_MET，landing_success=null，不是着陆成功或任务验收通过。

原开环mg−.1N完整NO_TOUCH对照、首轮native增量拒绝及全部FAIL均保留；新POSITION实际box/dt-slew边界复现同一失败输入/previous后修复，NMPC绑定命令不事后投影。反馈相对.1N/wn8/1s在实现前预登记，不因FAIL调参；与NO_TOUCH从初态至1014.57s的contact步及全部native CSV字节同一。两个完整15550步案例均实际全量恢复后独立物理重算；新237个首触后步、事件/力/39/42/能量动量/身份通过原数学预算，原负余量全留。固定采用schedule的h2/h4共93300完整小步及原收敛门通过，但驻留仍FAIL；采样评价不充作连续区间证书。

新312周期API/含plant末尾max24.500633/30.234953ms、均0miss，全部分位数/样本保留；known source装载/生成及像素/估计等上游不含，不与14.55拼接冒称完整链路。空目录5控制边界+原3接触数学通过，完整实际轨迹等681文件字节同一，39 solver/summary除指定耗时键同一，原FAIL精确复现；数学按字节身份复用而非第二次全重算。父97档案与原32失败文件重新核SHA，sole staged与原生产ccd7678/common0bcdd2不改。

观测联合球捕获集仍空，观测→终端owner/NMPC、动态/三成本/冻结基线公平contact比较、未见controller、非对齐/完整上游、真实首触窗口与连续驻留/执行残差均未完成，仿真校准不是实机概率。运行禁令保持，GOAL ACTIVE。完整[报告](../results/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_VALIDATION.md)、[构建](../guides/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_BUILD.md)、[证据索引](../results/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_EVIDENCE_INDEX.json)，RUN build/contact_actual_contact_20261016；实际恢复/全部FAIL与缓存别名按索引，不能假设RAM即完整档案。


## 14.57 首触分段后的采样驻留计时

2026-10-16，原100ms采样计时会把首次接触所在宏步的接触前部分也累加。共享sampled_contact_duration_s现验证原成功步分段并只返回dt−pre_dt，非法/失败/矛盾flag返回空；三个C++调用者及两个Python main统一。原力/状态/积分函数源码/AST同一，参数/39/42/Tc/1s不改。真实首触record的clock-only反例显示100个原步为100ms，但实际首触后仅99.339496629351ms；仅隔离时钟假设quiet，不冒称原轨迹资格。

4时间+3原数学+5原控制边界通过，原15550步六列时长/quiet/累计与独立Python逐项同一。原首段23ms改为22.339496629353ms，最后最长82ms不变、仍FAIL；空目录12项及完整clock CSV字节同一。父108档案和原source/FAIL/staged重新核SHA。只完成时间接口及原记录重放；原27物理fixture后续已补充实际回归，原完整静态controller的后续实际回归见§14.58，quiet仍是宏步末端采样，不能称连续驻留/着陆或完整离线通过。新大数据需要持久存储空间，RAM仅暂存。

[报告](../results/CONTACT_EVENT_SPLIT_DWELL_TIMING_VALIDATION.md)、[构建](../guides/CONTACT_EVENT_SPLIT_DWELL_TIMING_BUILD.md)、[索引](../results/CONTACT_EVENT_SPLIT_DWELL_TIMING_EVIDENCE_INDEX.json)，RUN build/contact_contact_interval_timing_20261016；原源码/首触/编译FAIL留证并按索引实际恢复。完整原窗口/观测链/公平比较/未见与异步上游仍未完成，所有禁令保持，GOAL ACTIVE。

14.57补充：当前CPP按原九fixture/原三分辨率实际积分27条，84份数字输入/steps/summary/负例trial及golden共85文件字节同原完整独立资格数据；每份从原canonical逐完整成员实际恢复核验后仅回收自身重复输出。旧独立物理按精确字节身份复用。流式独立采样计时复查56085宏步/40548触后步/18事件，原27条settled布尔及时间戳不变。隔离副本只加fixture选择与选中计数断言，模型/输入/门不改；连续驻留/原窗口FAIL及其它全目标仍未完成，GOAL ACTIVE。

## 14.58 存储恢复与原静态controller完整计时回归

2026-10-16，按用户授权清理约12GB可再生成缓存，原2.2GB封存档案完整复制/fsync/独立核SHA后移至/home/j/aruco-offline-archives，原路径链接、字节、mode、mtime及tar成员保持；迁移后又实际恢复三个成员。24份约3.5MB元数据恢复为持久普通文件，最新接触视频及pending RAM证据持久保存/逐成员实际恢复。清理后112父档案、1353源/810依赖和原dirty/staged保护核验通过，GOAL数据库恢复可写；当前存储映射与命令/退出/全部FAIL见[存储报告](../results/CONTACT_EVIDENCE_STORAGE_RECOVERY_VALIDATION.md)和[恢复说明](../guides/CONTACT_EVIDENCE_STORAGE_RECOVERY.md)。

当前clock源码的原静态/FULL完整controller已实际运行：原初态/previous/private history、Tc/.1N/1s/物理不改；273 native、18 NMPC、20续控和15550步再次产生first-touch1015.3136605033707/反弹，原Tc外且最长采样82ms<100ms，主GTest仍exit1。681文件字节同原，39完整solver/summary仅四项指定耗时键变化。726文件base+delta有界完整恢复后，再在新目录同时完整恢复，当前独立Python重算全部15550步/237触后步，原数学预算通过、path154/terminal15109负样本保留。非旧摘要复用，非新的未见controller或观测到接触链。

312周期API mean/P95/P99/max 0.654364/3.423761/13.923932/29.717856ms，含plant为6.765077/10.312251/19.904874/35.290356ms，0个50ms miss；不含完整上游、非WCET。证据按[计时报告](../results/CONTACT_EVENT_SPLIT_DWELL_TIMING_VALIDATION.md)与最新索引的controller_recheck补充读取。该单例完成的是共享计时修复后的原完整controller回归；首触窗口、连续驻留、观测一般窗口/owner/NMPC、未见/非对齐/完整上游及公平contact矩阵仍未完成，GOAL ACTIVE、离线未ACHIEVED，原禁令保持。


### 14.59 原窗口采样评价拒绝（2026-10-16）

源码、原5m输入和完整history实际核查发现Trace.finish/独立读者漏掉原时间窗口。新CONTACT_ORIGINAL_WINDOW_ACCEPTANCE合同/构建先冻结，再以原返回表达式实际编译复现“窗口外但采样驻留成立仍被接受”的exit1反例，修复为有限、非负、存在原COMMIT、first精确等于原Tc且settled不早于first；未加epsilon。人工settled只隔离接受逻辑，原任务settled=-1和全部FAIL保持。summary新增sampled_contact_acceptance及continuous_dwell_qualified，均false，landing_success=null。

RUN build/contact_original_window_acceptance_20261016；两套空目录各14 C++和2 Python检查通过，原15550帧时钟CSV同父SHA。原完整静态/FULL真实controller再次15550步：680文件字节同原、39完整求解/summary仅原四个耗时键不同，接触summary仅新增两个false字段，全部311 ADOPT逐值一致；726全量封存恢复后当前独立物理重算实际15550/237步通过，state1.65e-13/force1.41e-11/energy4.18e-12，原负约束诊断和全部FAIL不删。312周期API mean/P95/P99/max为.612630/3.178496/13.114480/24.443123ms，含actual plant/I/O为6.795390/9.454527/18.831156/30.150093ms，均0miss；不含完整像素上游，不是未见或WCET。

实际原Tc1014.55处仍有约9.73mm四足正gap；首次接触1015.3136605033707，反弹且82ms采样驻留不足，主任务仍exit1。原零时间误差合同与严格正gap捕获门不能同时给出Tc首次触地；已请求用户明确是保留旧捕获门另订物理阶段，还是另订旧Tc首次触地的接触用终端合同。在选择前未改Tc/39/42/.1N/1s/物理。新修复只关闭评价漏检，不是物理窗口/连续驻留修复或完整离线完成。所有生产核心/common/dirty/staged/冻结baseline及禁令保持，证据见CONTACT_ORIGINAL_WINDOW_ACCEPTANCE_VALIDATION/EVIDENCE_INDEX，GOAL ACTIVE。


## 14.60 连续驻留否定证据与独立全量重放

2026-10-16，RUN build/contact_dwell_exclusion_20261016。新增ROS-free流式违反点上界：复用原quiet门，记录原accepted half/end，不改变积分器、控制、原Tc或物理。原静态/FULL 15550步/727完整恢复/16440点独立重算通过；连续100ms驻留上限81.394702911ms，故可明确否定，原窗口外首触/反弹/82ms采样FAIL不变。680原文件字节相同、39仅计时不同、311 ADOPT相同。原九fixture×三步长27实际执行/112全恢复/56085独立步/104390点通过，9条否定18条UNRESOLVED，零连续正资格。两套20 C+++4 Python边界/回归与原15550行clock同一；完整隔离3包791 tests、0错误/失败/跳过。原312周期API/含plant max26.886275/32.613373ms、0miss，非完整上游/未见/异步资格。原配置缺solver前缀/固定VRX blob超时及全部旧新FAIL留证，最终固定依赖离线隔离构建通过，未启动任何运行仿真。

用户已明确选择保留旧捕获门、旧Tc/39/42及全部FAIL，新增单独命名物理接触阶段与事前冻结窗口，要求原5m/实际previous/history完整重跑；无需再等合同选择。新阶段及连续正证书尚未实现，不能将新窗口事后套旧轨迹宣称成功。完整观测→估计预测/不确定性→一般窗口/owner→NMPC→接触驻留、公平三成本/基线、未见/非对齐/完整上游仍待验收。GOAL ACTIVE，landing_success=null、完整离线未ACHIEVED，全部运行禁令/GT边界保持。详见CONTACT_CONTINUOUS_DWELL_EXCLUSION理论、构建、VALIDATION/EVIDENCE_INDEX。


## 14.61 独立物理接触合同与完整失败复现

2026-10-16，RUN build/contact_physical_contact_contract_20261016。按用户选择，旧Tc/39/42/全部FAIL保持；新物理首触窗事前冻结为[Tc+.020,Tc+1−.100]、结束Tc+1及100ms连续驻留/.1N/物理不改。单独固定反馈频率8/.88、原默认8保持；两空目录新完整5m轨迹及311 ADOPT相同，原600源/全部request同一，与旧策略POSITION确认前14570步/291 ADOPT相同。新首触1015.3039288616823在窗口内，但反弹/未settled，独立连续驻留上限72.289749146ms<100ms，分类CONTINUOUS_DWELL_EXCLUDED，固定时间分配策略未修复驻留、保留FAIL。旧默认682文件同父、39仅计时，原FAIL不变。三条727文件全恢复，新旧各15550步/16448与16440点独立物理重算通过；两套23 C+++6 Python与新隔离3包791 tests通过。新312 API/含plant max24.561708/30.219453ms、0miss，非上游/未见/非对齐资格。新23.4s实际状态回放显示窗口内接触、反弹与FAIL，无状态插值，不是运行SITL或实机。首次fixture编译/summary检查器scope FAIL及所有完整GTest exit1留证。

此模块实现并验证独立合同与失败分类，未证明物理接触合同成功、连续正驻留或完整离线ACHIEVED。后续必须从本次冻结失败及实际history继续修复触后续控/连续正证书，并闭合完整观测、未见/非对齐/完整上游与公平contact矩阵。所有旧门/物理/FAIL/dirty/staged及运行禁令/GT边界保持，GOAL ACTIVE，landing_success=null。详见CONTACT_PHYSICAL_CONTACT_CONTRACT理论/构建/VALIDATION/EVIDENCE_INDEX。


## 14.62 几何预载负例与实际积分记录超时

2026-10-16，RUN build/contact_geometric_preload_20261016。预登记四足测量0～2mm/接近/footprint触发恒.1N预载，未用评价/GT反馈，原频率、门、物理和时长不动。原5m两次完整新轨迹682字节同一/311ADOPT同一，父触发前15150步/303ADOPT及冻结触发测量/previous/forecast完全同一；旧8/9.09完整回归各682同父、39仅计时不同。新首触提前至1015.2320898941271、窗内仍反弹，连续驻留上限41.442634582ms<100ms。COM首触速度20.430194mm/s、采样Fn峰值2.930535N，相对父5.378755mm/s/0.759907N更大；单等效点首触proxy与含驻留全过程冲量独立保存，不能称冲击改善。几何预载方案仍FAIL，不晋升默认/成功控制。

四条727全封存/实际同时恢复，新旧三策略46650独立步/802接触后步/49463点通过全部原数学预算，两空目录29 C+++8 Python及独立重放后相关回归、新隔离3包791 tests通过。四任务1248 API周期无50ms超时；但旧默认实际plant+记录3次超时max210.708249ms，API max25.024378ms不能代替该完整周期FAIL。新/父/复现含plant max36.339719/31.435432/31.520382ms；不由此覆盖旧默认3 FAIL，原计时起止和全部数据保留。完整上游/未见/非对齐时延仍未资格。

此轮反例要求后续将接触速度与原slew纳入续控，而非继续单独调频/切换；还需修复上述完整时限、连续正驻留、完整观测/一般窗口/owner/NMPC及公平contact矩阵。GOAL ACTIVE，landing_success=null，完整离线未ACHIEVED；旧Tc/39/42/物理/1s/.1N/100ms/预登记物理窗、全部FAIL/dirty/staged/GT边界及运行禁令保持。详见CONTACT_GEOMETRIC_PRELOAD_CONTINUATION理论/构建/VALIDATION/EVIDENCE_INDEX。


## 14.63 法向slew/接触速度QP、可达候选与首触边界

2026-10-16，RUN build/contact_normal_slew_mpc_20261016。从同一原POSITION ACK/actual previous/forecast构造法向线性QP：原box与dt缩放slew、节点gap、终端g=0/v=−.005/T=原.1N预载；原固定Tc+.45中点status3保留，精确有理数有界Farkas否定冻结浮点QP（严格余量.01180265798）。后续先预登记全部N3..18格点/解析前缀KKT充分witness，一次选最早、锁定，不向后端换seed/重试目标。初版raw零请求被原严格正入口拒绝导致前缀为空，其源码/二进制/两任务保留；修复为原最大下降实际前缀后，N10..17为名义充分witness，选Tc+.50s；不是全可行集最短时间、连续窗口或不确定性安全概率。

同一完整任务曾在1015.299→1015.3发生首次接触区间UNRESOLVED，原15299成功步与失败状态/命令/old/输入冻结。原通用曲率下界的固定比较预算不能排除极小严格正末gap。共享locate只在原深度20、STATIC/严格零rate/q位同一/初始vz非负/叶端非负且增长/两端严格正gap的支持域补原RK4单调无根证明；原符号根/层数/比较预算/RHS/物理不变。冻结同一步可推进且仍严格离板，下一原连续状态原根事件成立；原15299步字节同一，失败一步输入未移动。原九fixture×三步长27实际原物理轨迹/summary同一，完整112恢复及56085步独立重放通过，动态/非支持域没有授予新证明。

正确前缀两空目录从原5m完整运行，每份15550步/311ADOPT、682文件字节同一/39仅计时差；原600forecast/全部request/38 solver（除计时）同一、POSITION确认前14570步/291ADOPT同父及第一ACK测量/previous/source同冻结。新原始请求由原governor/owner实际采用，8个单次QP+2个有序尾部+10预载，不重置触后实际omega。首触1015.0500000000009、COM下速5.000mm/s、宏步总Fn峰值.747424912N，反弹，采样settled_at1015.205；旧Tc1014.55仍拒绝，主GTest仍exit1。原1s/.1N/100ms和新物理首触窗保持，连续违反点上界444.25ms只给UNRESOLVED，无正资格，landing_success=null。495个原path负诊断、15448个terminal负诊断完整保留。

两新/一旧geometric完整恢复后46650步、1318首触后步、49421点独立数学通过；新控制每次矩阵/原对偶/KKT、16候选80位KKT、真实cache/有序来源/所有实际采用逐项通过，KKT对照最大1.302e−11，状态最大1.399e−13（新case）。同一预测根边界CPP/NumPy均first=1015.0499999999998但一侧多检查预载命令，按原1e−10时钟预算单列，实际命令/窗/速度不放宽。两空目录各30 C+++14 Python、独立后同量相关回归、复用父隔离3包前缀的791包tests通过；不能称新的空目录package构建。四中间/最终实际case各727全成员封存有界实际恢复，两个最终case另727同时全恢复；全部原失败、构建/旧二进制误跑、读者/元数据遗漏FAIL和旧默认3次210.708249ms完整记录超时保留。

最终两任务624周期API/含实际plant与记录均0miss，primary mean/P95/P99/max分别.642541/4.006014/13.486704/25.261552ms与6.633230/9.570304/19.186201/30.831020ms；不含完整观测上游，不能覆盖原3 FAIL、未见/非对齐/WCET资格。新增23.4s视频展示真实记录回放，首触前后字幕按实际时序、不插值状态；不是SITL或实机。完整观测→一般不确定性窗口/owner/NMPC、连续正驻留、原完整时限、公平contact矩阵和独立测试仍未完成。全部生产核心/原common/dirty/sole staged/冻结baseline/GT边界和运行禁令保持，GOAL ACTIVE、完整离线未ACHIEVED。详见CONTACT_NORMAL_SLEW_MPC_CONTINUATION理论/构建/VALIDATION/EVIDENCE_INDEX及两个补充理论。


## 14.64 静态触后末段的连续ODE条件证书

2026-10-16，RUN build/contact_static_energy_dwell_20261016。仅新增普通C++17/GTest纯离线评价器与独立Fraction/Decimal80读者，无生产/controller、原RHS/plant/quiet/39/42或轨迹修改。固定取原完整任务最后101个1ms宏步，不按quiet挑段；两个原normal最终case的同一实际状态/零rate命令，在STATIC共面四足/对角惯量/原接触RHS和显式初值各分量±2e−9、时钟±1e−10s假设下，连续保证长度100.9999998ms>100ms。用矩形接触势能的局部严格凸下界、原servo/接触/摩擦耗散及全命令包络闭合能量bootstrap，证明整个区间处于原接触支持域且满足所有原quiet门，不用采样插值、缩门或延长任务。

原实际模型/输入预登记后两空目录实际求证结果字节相同。C++向外区间只是候选，独立有理数完整重建；Decimal80开方候选以原有理数平方精确核界。50个原始区间/全部不等式核验通过：E0上界7.392826138e−10J，连续E上界1.407946501e−9J<辅助cap下界1.521620594e−9J，单足Fn下界.009666628N、总Fn下界.077906290N>.02N、gap绝对上界8.874µm、全足速度≤.138252mm/s、姿态≤4.874e−5rad、实际角速度≤3.357e−4rad/s，footprint内部。辅助cap由原几何/原力/阻尼公式事前推导，未调参。原首触历史须true才用触后RHS，缺guard的早期源码/binary/结果保存，原正输入该标志本已true、全部界/输入字节保持；新增未首触板下状态拒绝。

两个最终case通过该条件证书；原8/9.09/几何预载与错误空前缀case仍ENERGY_BOOTSTRAP_NOT_CLOSED，原中断case仍INCOMPLETE_ORIGINAL_END。源七case各727全成员SHA复核、108599原成功步/2172ADOPT字面身份核验，两个正case各101原数值点及初值球能量/原quiet/全界一致；不是新增controller或全量再积分。父46650步/原27物理重放按原完整数据和RHS/读者SHA身份复用。10个小证明输入文件base+delta完整封存/实际同时恢复后独立重算，7情景/6损坏证据拒绝和精确零开方检查通过。两新空目录各7 GTest、独立后7、原两套各30 C+++14 Python相关回归及复用父隔离三包791 tests通过；无新空目录package构建。

本证书的±2e−9仅原数值重放分量预算被显式作为局部初值假设；未证明整个5m连续ODE误差或真实执行/估计误差在此球内。原观测联合不确定性球没有减小/转标，原大于5mm的空捕获集保持。因此只有conditional_continuous_ODE_dwell_qualified=true；observed_initial_ball_proven/full_5m_exact_ODE_proven/model_mismatch/完整物理合同/未见/非对齐/完整上游资格仍false，landing_success=null。原旧Tc主任务仍FAIL，原STATIC/FULL旧默认3次完整记录超时/max210.708249ms保持，不能用新离线证书计算max.026ms或含输出max.145ms替代。科学图明确区分数值点与连续界。

完整观测链、全程误差与模型失配、上述时限根因、公平五运动/三成本/冻结基线contact矩阵仍待完成。所有原生产/common/dirty/sole staged/冻结baseline/FAIL、GT边界及运行禁令保持，GOAL ACTIVE，完整离线未ACHIEVED。详见CONTACT_STATIC_ENERGY_DWELL_CERTIFICATE理论/构建/VALIDATION/EVIDENCE_INDEX。

存储续接说明（2026-10-16）：当前6个重复full-restore payload缓存按build/contact_actual_period_recording_20261016/restore_cache_recovery_plan.json核canonical/各archive/727成员SHA后回收1,102,535,883字节，原canonical/FAIL/全部档案和receipt未变。restore_reclaimed_cache.py已实际重建一整727 case/fsync/逐SHA重读后再次回收；这些cache需按映射重建再运行依赖它们的历史review，不能将历史恢复receipt视为当前payload均存在。该存储操作不代表三周期时限已修复。


## 14.65 同步实际周期记录优化与固定原输入回归

2026-10-16，RUN build/contact_actual_period_recording_20261016。原STATIC/FULL旧默认cycle240/261/272的210.708249/52.294275/52.119831ms超时输入、原ELF及全部50子步/actual previous/有序采用历史先冻结。它们与历史IMPACT A-PRED COMBINED 54.448765ms不同，全部旧FAIL保留。一次同原ELF/原5m的strace诊断保留15550步/311ADOPT同一，最长write/writev124µs；instrumented无miss不作为修复证据，旧211ms唯一根因仍未证明。

最小改动限于offline共享数组记录与实际周期资源观测：原classic/defaultfloat/17位有限double/float数组在固定4096栈块内格式化，同步写入原ofstream且仍在原period中；不兼容类型/格式/locale/舍入/非有限数在写前返回原路径。无异步队列、mmap、新线程或调度变更。原common主CPP与production core/控制/求解/plant/RHS/误差球/门限不改。线程CPU/上下文切换/缺页追加原CSV，原whole_s起止和50ms门保持；新增through_cost_record_s覆盖新资源采样及其字段记录，自身最后标量/换行仍在采样之后。CPU仅诊断，不替代墙钟。

两个空目录按同一冻结configure profile实际构建，格式/资源各10 GTest通过：原15943个失败语料浮点值、10万个finite位模式、IEEE边界、负零/float提升、跨块/空数组、回退及I/O异常。两套各5重复微基准保持330110字节，仅说明用户态格式成本降低，不能替代controller时限。事前固定legacy/normal各两套完整5m任务均完成原15550步/311ADOPT，原旧Tc主GTest仍exit1。各682文件字节相同、39结果只原四成本字段变，600源/全部request、完整实际状态/控制/previous/history和事件除成本同一；未换输入/首请求/重搜/恢复退出。

四任务各312周期，API、原whole_s和新增through-cost全1248样本0miss；原whole_s各max27.565297/26.786214/26.880295/29.394352ms，覆盖新增记录的墙钟各max27.570301/26.790828/26.884416/29.398109ms。全部原分组mean/P95/P99/max、CPU带符号差、资源计数、binary进程/外层进程及原post-task export单列保存；600源准备/原deferred OCP导出位置不变。周期和导出之外的余量只叫未分配耗时，不假称已分别测得setup/finish，更不是像素/估计预测完整上游。无事后择优重跑。

5条727成员case（含一次诊断）literal base+delta封存后全部成员实际写出/fsync/重读；4条最终case再完整同时恢复，各15550步原13D/采用/首触/反弹/采样驻留独立重算，共62200步通过原预算；独立11列成本读者及6项损坏/保留miss检查通过。两新空目录各17控制+3数学+10时钟及14 Python相关回归通过，原golden/15550行clock字节同一；原静态能量证书7 GTest/精确有理数7情景重算同一（仅独立计算耗时不同）。比较脚本曾误要求耗时逐位相同的exit1及全部日志留存，修正比较范围后未重跑controller。复用父隔离三包build/test/result791 tests通过，不冒称新空目录package。

本次证实原输入记录成本改善和固定样本时限回归，不证明旧唯一停顿原因、OS长尾消除或WCET；完整上游/未见controller/非对齐/模型失配/全5m连续误差与观测球资格/完整物理合同仍未完成。原局部连续驻留仅按14.64条件证书复用，旧Tc拒绝与全部物理FAIL不改，landing_success=null。完整观测一般窗口/owner/NMPC与共同五运动/三成本/冻结baseline的公平contact矩阵继续待办。原dirty/sole staged/全部档案和禁令/GT边界保护，GOAL ACTIVE，完整离线未ACHIEVED。理论/构建/VALIDATION/EVIDENCE_INDEX以CONTACT_ACTUAL_PERIOD_RECORDING命名。


## 14.66 原始位姿一致平移拟合的开发候选拒绝

2026-10-16，RUN build/contact_coherent_translation_fit_20261016。当前源码确认旧DeckMotionEstimator在KF位置序列上拟合v/a，同时使用当前KF位置作为p；这不自动证明旧方法错误。唯一新对照在相同原门接纳的raw惯性NED位置、原1.5s/至少6样本窗口上作列主元QR二次拟合，以同一多项式输出p/v/a；所有q/w/alpha、当前update/invalid、观测age与采样/失效/重初始化门沿原stream。仅新ROS-free test模块，未改production估计器、原stream、任何control/plant/窗口/39/42/球或proof；新DTO不携带旧联合资格，始终H0/NOT_CALIBRATED。

先理论/构建/固定双max门与旧源码SHA，再实现/两空目录实际构建与每套6 GTest（5数学/异常及全部3005帧完整开发重放），原五development/601tick/noise/dropout均不替换。base完整57545行CSV与原封存预测逐字节相同，两套candidate完整CSV也字节同一。6个独立证明输入及两套各7输出文件literal封存并全部实际写出/fsync/重读，再三份完整同时恢复；独立NumPy从原接纳raw位置重新求最小二乘、重建全部平移输出，各57545行原始均值核验max差1.260104e−13，所有姿态/角速度/角加速度原值与支持/失效集合保持。GT只在独立开发误差解析式评价，未进入拟合。

事前门要求全五源supported集合在τ=.05与1s的位置max均不变差且至少一项改善。原模型两项为28.055634771/239.575767794mm，新候选为31.465872603/258.438705882mm，两套完整误差/分位数一致，故DEVELOPMENT_CANDIDATE_REJECTED，独立accuracy gate exit1留存。没有按变好场景选择输入、改门或覆盖旧FAIL，也未启动新的calibration/test或接入controller。新方法比旧方法更一致这一结构性质并不足以满足开发性能要求。图及所有逐点四通道误差/各运动21时域统计完整保存，误差样本不是真实安全概率或统计球。

原stream3+投影1、原估计器11两套相关回归和独立后5数学通过；早期回归脚本套件名错误选中0项被计数检查拒绝，exit1/0项XML保留，正确11项及另一套完整4+11补齐，不重跑开发候选挑结果。父隔离三包build/test/result791 tests通过。所有拟合/含两CSV和trace的逐帧墙钟、进程/预检/构建/封存/重放成本均保存；数据装载在逐帧计时之外，仅进程覆盖，计时末字段/换行在其采样后。没有完整controller、像素/FoV、非对齐或完整上游时限资格。

该失败候选仅保留为开发实验与回归证据，当前已验证控制器仍为原模型。原52mm联合球/5mm空捕获结果、原Tc/所有接触FAIL和历史超时保持；14.65固定4次周期回归仍是其原范围。完整观测窗口/owner/NMPC与误差/失配/未见/非对齐/完整上游/公平contact矩阵仍待验收，landing_success=null，GOAL ACTIVE。详见CONTACT_COHERENT_TRANSLATION_FIT理论/构建/VALIDATION/EVIDENCE_INDEX。


## 14.67 同KF历史的截距单因素对照拒绝

2026-10-16，RUN build/contact_filtered_intercept_ablation_20261016。在14.66 raw拟合候选拒绝后，唯一新实验直接复用原stream/config2的当前KF位置和原接纳历史，在同1.5s/至少6样本窗口求相同QR系数；只保存Δp=C0−pKF并给原21点位置加此常量，所有原v/a/q/w/alpha逐字段复制。每次拟合还核系数导数与原当前v/a在2e−12重放比较预算内，未用此预算放宽任何物理/安全门。重初始化清历史和shift，缺测不添加外推伪样本；base无预测时无候选。新的DTO始终H0/NOT_CALIBRATED，不携带旧联合球/proof，不改变原production、stream、控制、窗口或plant。

先理论/构建/固定双max开发门/原源SHA，两空目录构建（最初同一行多个GTest异常宏造成重复标签、两exit2完整保留，仅拆测试行后各fixed构建通过）。两套各6 GTest，完整3005原五development/601tick帧均值与原base float同一，所有未改列逐字段相同，candidate完整CSV两套字节同一。原6证明输入及两套各6输出literal base+delta封存/全部成员实际写出/fsync/重读，三份完整同时恢复后独立NumPy从原KF current位置重新建立队列/QR/shift；每套57545行位置核验max差6.217249e−15，独立重算导数一致性也通过，支持/invalid集合不变。原全部运动/21时域的四通道误差与mean/RMSE/P95/P99/max及逐点输出留存。GT仅在独立development解析误差计算中使用。

事前门不变：全五源supported τ=.05与1s位置max均不差且至少一项改善。原28.055634771/239.575767794mm，新候选32.015961393/243.852394013mm，两项均变差，DEVELOPMENT_CANDIDATE_REJECTED/accuracy gate exit1保持；两套完整误差一致。该结果不支持仅以同一多项式截距替换原当前KF位置；14.66原raw拟合FAIL也保留，没有换输入、挑场景或调门救援。候选不接控制，不启动新cal/test，不把开发样本误差叫真实安全概率。

两套原stream3+投影1/估计器11、独立后5新数学/clock测试和父隔离三包791 tests通过；prefix复用，不是新空目录package。逐帧算法/含同步输出墙钟与binary进程、所有命令/配置/退出码/日志/源/依赖/ELF/SHA完整保存；全量loader不在帧边界，仅进程总时间覆盖，最后自身时间字段/换行在采样后。没有实际controller、像素/FoV、非对齐或完整上游资格。

本轮仅排除了开发候选，当前控制器与旧统计球/52mm floor/原5mm空鲁棒捕获结论/旧Tc及所有物理、数值、deadline FAIL不变。完整观测一般窗口/owner/NMPC、全程执行与观测误差/失配、未见/非对齐/上游与公平contact矩阵仍未验收，landing_success=null、GOAL ACTIVE。旧6缺失cache仍需原14.65 helper；父7重复恢复cache已共享canonical inode、全部路径/SHA/receipt和原canonical inode/mtime/bytes保持，并实际拆分副本/fsync/重读再共享核验，存储补充见父RUN continuation_state及delivery_outputs。仅按不可变数据读取，新实验新目录。理论/构建/VALIDATION/EVIDENCE_INDEX见CONTACT_FILTERED_INTERCEPT_ABLATION。

封存辅助脚本首次将父索引路径误指向尚未生成的自身索引，读取前即exit1；原脚本/日志保留，修正为冻结父e327a49c…后以新命令封存，不改任何输入、模型或门。


## 14.68 原接纳下因果Singer过程模型开发门通过

2026-10-16，RUN build/contact_singer_translation_model_20261016。先理论/构建及有限六候选、全五DEVELOPMENT四通道双时域门，再实现独立NED三轴(p,v,a)因果KF：白jerk幅度.02固定，纯CA及Singer相关时间.25/.5/1/2/4s、相同R/P和原接纳，不用GT速度/相位或未来输入。原stream先核身份/时钟/观测门并重算baseline；初始化/重初始化清状态、missing/rejected不观测更新；原q/w/alpha完整保持。新模型精确块指数Q、Joseph更新与无副作用预测，均值始终H0/NOT_CALIBRATED，不复制旧联合球/CA连续proof。

两空目录构建、各7 GTest通过；两套六候选每套3005帧、57545行完整CSV无损压缩且逐字节同一，原base全部均值float同原。六输入及两套各31输出literal封存/全部实际写出fsync重读，三份完整恢复后独立SciPy各345270行重建状态/P/预测，最大差4.725387e−14，所有原支持/invalid及角通道同一。所有五运动/21tau四通道逐点误差与supported/all-valid完整分位统计、逐帧和进程耗时均留存。首次reader在最终JSON写出时int64序列化exit1，部分摘要/完整误差/原源码与外层exit1保留；只转计数Python int后primary_fixed独立重放，不重跑模型或改输入/门。

原supported双时域四通道门下纯CA拒绝（1s位置242.096677mm/速度345.762517mm/s超过原239.575768/340.512699），五Singer通过，事前排序锁定T=.25s。新50ms/1s位置max21.719771/65.713555mm，原28.055635/239.575768；速度47.002300/49.393656mm/s，原124.667107/340.512699；两角通道原值。frozen_mean_model.json只锁均值和输入/更新合同，不是安全概率/校准资格，旧52mm floor、原5mm空捕获及所有FAIL均不被改写。新cal/test/未见controller尚未启动。

两套原stream4+estimator11、独立后7数学/clock及父隔离三包791 tests通过；package复用原prefix。记录模型和含同步stdout输出墙钟/进程装载压缩成本，逐帧边界未含loader/像素生成/控制/plant，不能称完整上游或WCET。原生产估计器/stream/窗口/owner/控制/plant未改；全部原物理/数值/deadline/工具FAIL、冻结baseline、dirty和sole staged保持。完整观测一般窗口/四态/NMPC、执行与观测误差/失配、未见/非对齐/上游与公平contact矩阵仍未验收。landing_success=null、GOAL ACTIVE，所有运行禁令保持。理论/构建/VALIDATION/EVIDENCE_INDEX见CONTACT_SINGER_TRANSLATION_MODEL。

本轮开发导出时限负结果：六模型×两套共291个through-output样本超过50ms，最高634.299069ms；选定模型两套各24次，max574.662071/634.299069ms。同步stdout→xz工具存在输出反压，这些样本全保留；不是原controller/plant周期结果，也不能据模型计算小于50ms称新链路实时合格。见export_output_timing_limits.json。


## 14.69 因果观测生产者与Singer连续条件界（H0）

2026-10-16，RUN build/contact_singer_prediction_source_20261016。先理论/构建和全新前瞻协议冻结，再实现只读当前对齐观测的Producer：原config2接纳/age驱动冻结T=.25/j=.02平移KF，q/w/alpha仍原输出，不读profile/GT/未来信息；严格episode/seed/epoch/sequence/tick/时钟门先检查。输出21coarse/201dense均值，始终H0/NOT_CALIBRATED，不复用旧CA source/proof/球，不产生命令。

新Singer cell流使用同一精确F，SO3保留原左锚Exp流；完整后缀检查，四球以Singer加速度衰减/弦余项、速度Lipschitz、SO3左Jacobian范数≤1和凸性路径独立推导，返回条件数学界，不是校准集合/资格。端点原球保持，未改原52mm floor/5mm空robust捕获。

首7项夹具单位姿态/短重初始化间隔违反原门，原FAIL/源码/ELF/日志保留，仅修fixture后两套7项及3005完整帧通过。后补有限极大值反例实际复现flow/条件界输出溢出未拒绝，overflow_before_guard exit1保留；只在新输出增加finite硬拒绝，同固定反例通过。两套最终8项和同原五development/3005帧完整重跑，两次前版与两次最终版正常数据五文件字节同一，全部四套计时保留。每套57267coarse与548127dense点；10输入+四7输出全literal/base+delta封存、全部实际写出/fsync/重读，五份完整同时恢复后独立四重放。coarse每浮点同父选定模型，dense独立max差2.220446e−16；204条件fixture四球独立max差3.469447e−18，解析真值路径采样仅作实现检验，连续依据理论条件，不赋概率。

原stream4+estimator11两套、父Singer7、最终后置8及父隔离三包791 tests通过；prefix复用。新二进制同步记录覆盖当前CSV读取/解析、估计、21预测、201均值与输出/成本字段，压缩移至进程结束后；四套全部分位/样本留存，未含像素生成/检测或控制/plant，不是完整上游/WCET；前轮291次输出>50ms/max634.299069ms保留。实际本轮最大第二wall见VALIDATION，所有初始/最终记录均保存。

前瞻协议仅冻结新cal495/test500及controller保留100seed（与旧namespace不交），model/scales来自父development，cal99/rank99/.01、test100/scene覆盖≥.95、每episode支持≥.50，原噪声/profile/20Hz/30s保持；尚未生成新cal/test/controller，controller完整协议后续另冻结。没有统计资格或真实安全概率，需先cal封存artifact再新test与完整source/连续资格，不能用本轮开发重放替代。

核父1449源码/164档案与补充后，20个完整已恢复case的3919重复缓存与其immutable canonical共享inode，释放1099587584B，全部路径/SHA/mode和canonical inode不变；实际split/fsync/重读/rejoin已验证。另29个本轮重复输出释放332210176B。原6缺失cache仍按14.65原plan恢复；共享两plan及拆分helper见RUN。canonical、全部原FAIL/archives/dirty/sole staged与禁令保持。完整观测→不确定性一般窗口/四态/NMPC→独立执行与contact、误差/失配、未见/非对齐/上游与公平矩阵仍未验收，landing_success=null，GOAL ACTIVE。理论/构建/VALIDATION/EVIDENCE_INDEX见CONTACT_SINGER_PREDICTION_SOURCE。


## 14.70 冻结Singer的全新495cal/500test联合网格验证

2026-10-16，RUN build/contact_singer_joint_calibration_20261016。先理论/构建、冻结协议3ef3a326…/profile/模型/scales，再用独立sensor-only进程与只读observation的21-grid exporter；原Producer/Filter/接纳和T=.25/j=.02/q/w/alpha均未改，GT只用于sensor及独立评价。controller100保留seed未生成。

全部495cal（每scene99）逐轨迹两套实际程序、literal封存/全成员实际恢复/fsync重读及独立MT/SciPy/GT重放后，按原rank99/.01和development scales冻结artifact SHA 6d150f79decf5bc7aa5b6e5d08134e9429e8640e74617a0f649aea1c552b1ccc；自身封存/实际恢复/独立rank/bounds通过后才开始第一条test。全部500test每scene100/100 joint inside、全episode支持≥.50，固定原≥95/100门通过，artifact未改。仅canonical五运动/原噪声/失效/20Hz30s/exact odometry有限21-grid经验结果；99%有交换性/同源假设，不是真实安全概率/未见controller或完整source/连续/执行资格，H0/未登记保持。

新597995帧、543755 valid/398421 supported起点、主11418855预测格点，两实际构建完整均值/meta一致；独立sensor差max3.330669e−16、平移均值9.769963e−15。所有原始观测、完整21-grid、逐点四误差、失效/支持、score最坏点、每scene/tau全部统计和主/副全部耗时/进程/病例成本保存。原201内部均值仍算，但本事件/记录21格，未另称201域已校准。纯整数XOR/byte置换/LZMA literal codec无lossy/浮点重建；995档案25375成员共1673702916B（rawtar4536780800B）全部实际逐病例恢复/复算后回收自身成功缓存，再独立全SHA复核。915档案在HOME，80在/var/tmp同名RUN/cases/test，两个完整index明列所有archive/member/SHA/原路径/真实恢复凭证；不是全995同时展开，不能仅复制HOME。

新future位置球min49.232168mm、1s144.781712mm仍大于原5mm必要半径门。实际contact_terminal_candidate.cpp:419及原gap幅宽10mm注释核对，20点Fraction严格余量全正，按同一joint合同注册后必要筛选仍为空；这不是实际owner/controller执行，也不称物理机会不存在或捕获/着陆成功。旧52mm球/所有原FAIL不覆盖，门不改。

首include错build exit2、helper非法字段名解析exit1、相关环境漏copy exit1及源码/日志均保留，仅工具修正；三个非法generator输入为预期exit1无输出。两套Source8、后Source8/父Singer7、joint4/codec4及两套4stream+11估计器、父隔离三包791通过；prefix复用。按照已授权清理，2105个可重建Zotero HTTP cache文件释放929083392B，先核未被项目证据引用；项目/文库/FAIL/档案不动。源/编译依赖/ELF/环境/所有命令/日志/退出/SHA均封存。主/副共1195990帧cost全部保留，当前生产者帧不含像素生成/检测、owner/control/plant，部分test末段与包回归重叠，不称完整上游/WCET，旧291次/历史deadline FAIL保持。

完整观测一般窗口/四态/NMPC、source/连续/全运动/执行合同登记和可实际采用的精确估计/不确定集、未见controller、非对齐/上游、全程误差/失配与公平contact仍待验收。已看本轮cal/test不得再调参，未来模型须development选择后另新cal/test。原Tc/39/42/50ms、dirty/sole staged/baseline、全部禁令和GT边界保持，landing_success=null、GOAL ACTIVE，无stage/commit/push。理论/构建/VALIDATION/EVIDENCE_INDEX见CONTACT_SINGER_JOINT_CALIBRATION。

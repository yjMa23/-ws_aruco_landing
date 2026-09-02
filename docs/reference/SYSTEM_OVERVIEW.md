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
- Frame-pair interval camera-twist visual deck-velocity theory/build 随后按 plan `5be51f5` 冻结 `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE_READY_FOR_OFFLINE_IMPLEMENTATION`。新 source 不重建 previous camera pose，而是在与 adjacent KLT 完全相同的 `[t_prev,t_cur]` 上，对已 release 的 VehicleOdometry same-record `R_NB/v_B^N/omega_B^B` 先通过 frozen lever arm得到 `v_C^N/omega_C^N`，再在 NED 中做 trapezoidal interval average。start boundary允许 current-image release 前已存在的 bracket interpolation；current boundary只能 latest-prior hold；support gap/current hold age均<=24 ms且 future receipt/sample use=0。平均 angular twist 由 current `R_NC` 转到 current camera frame直接进入 existing 6-state image-motion solve；measurement/release time冻结为 frame midpoint/current image。design gate仍为 coverage>=99%、RMSE/P95<=0.10/0.20 m/s、abs(lag)<=0.05 s、pixel P95<=2 px、5/5 blocks、worst-block<=0.12 m/s。当前只授权 offline evaluator/test，reserved rigid held-out与production/下降权限均未打开。完整文档见 [`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY.md`](FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY.md)、[`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_BUILD.md`](FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_BUILD.md)、[`FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE.md`](../results/FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_ARCHITECTURE.md)。
- Tracked Board optical-flow deck-velocity offline evaluator 随后按 plan `0cb75f4` 实现并在 frozen `combined_s1` design 上正式冻结 `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`。runtime-only candidate=`983/984=99.8984%`，future image/odometry usage=`0/0`，KLT/plane/rank/condition/solve failure=`0/0/0/0/0`；FB error P95/max=`0.00803/0.02026 px`、scaled condition P95/max=`3.779/12.927`、source age P95=`18 ms`、exact previous-pixel residual P95=`0.22319 px`。但 GT 后置 scoring 的 horizontal velocity RMSE/P95=`0.172329/0.299951 m/s`、best lag=`+0.10 s`、worst 5-block RMSE=`0.185425 m/s`，因此 accuracy/timing/stability gate FAIL。首个 scoring invocation 仅暴露 percentile API probability-scale bug（`95.0` 应为 `0.95`），已用 regression 锁定并更正，未改变任何 candidate/gate。design FAIL 后 held-out 未访问；production source、DeckMotion、Landing Window、SITL 与下降/contact均未修改。targeted regression=`12/12 PASS`；同步后的 fresh 全工作区回归=`542 tests, 0 errors, 0 failures, 0 skipped`、`git diff --check=PASS`。完整证据见 [`TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_QUALIFICATION.md`](../results/TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_QUALIFICATION.md)。

固定正倾角的成功不能外推到负倾角、动态 `rollpitch` 或 `combined`。

## 13. 安全边界

- 默认 `descent.enabled=false`、final descent disabled。
- `NAV_LAND / Automatic Disarm = 0 / 0`。
- 负固定倾角、动态姿态、combined 和 rigid_body_motion 禁止下降与接触。
- Ground Truth 不得进入控制器、窗口、估计器或状态机。
- `--environment legacy` 仍是默认路径；`--environment marine` 必须显式选择。
- Marine 只允许 GNSS rendezvous、Planar Board/near Marker 视觉捕获、安全高度跟踪和 deck-motion shadow；相对下降、最终下降和任意 terminal-contact stabilization 会在启动前拒绝。Planar Board 实现与诊断本身不构成下降授权。
- Marine 已引入固定版本的 VRX WAM-V visual，并启用 visual-only `WaveVisual` 动态 Gerstner 海面；仍没有 wave-driven vessel dynamics、JONSWAP/PM 船体响应、RAO、Buoyancy、Hydrodynamics、wind、current 或 CFD。`MotionProfile` 仍是唯一 vessel motion source，视觉海浪不能进入控制器或 Ground Truth。
- 非有限 setpoint、非法四元数、无效 PX4 frame 和过期观测必须拒绝。
- 实机自动解锁不属于默认配置；所有自动动作仅面向 SITL 并需显式授权。

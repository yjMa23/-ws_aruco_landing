# Explicit Simulator GT Velocity Capture Qualification

## Conclusion

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED
```

本结论表示当前 simulator-native GT odometry **采集源存在性合同失败**：正式 Bag 中 `/simulation/uav/ground_truth_odometry` 已注册并被 rosbag 订阅，但消息计数为 `0`。因此 frozen validator 在任何 frame/time、central derivative、coverage 或 accuracy 数值评分之前停止；这不是 GT twist accuracy FAIL，也不构成 VehicleOdometry / VehicleLocalPosition runtime source 的性能结论。

## Frozen provenance

首次 formal `combined seed1` capture 在 `/home` 空间耗尽时因 rosbag SQLite `database or disk is full` 中断，仅作为 infrastructure failure 保留，不评分 partial Bag。随后按已提交 storage recovery plan `f3f3c18` 进行唯一授权 retry，除输出存储位置外不改变任何实验参数或 gate。

唯一 usable retry：

```text
output root = /tmp/simulator_gt_velocity_capture_20260903_retry
episode     = combined_s1
git commit  = f3f3c183f8bf815a1862b812d39ebca0417e99f0
git dirty   = false
environment = marine
scenario    = combined
seed        = 1
tracking    = PREDICTION_INFORMED_REFERENCE_MPC
gnss        = ideal
velocity ff = 0.25
lookahead   = 0.45 s
record camera debug   = true
record UAV GT velocity = true
fixed-lag control authority = false
```

Episode manifest 记录的 `start_sitl.sh` 命令保持 safe-altitude `7.0 m` 路径，并包含：

```text
--record
--record-camera-debug
--record-uav-gt-velocity
```

没有启用 relative descent、final descent、contact、`NAV_LAND` 或 automatic Disarm。

## Capture-level safety and sensor evidence

唯一 retry 本身不是整体 SITL failure：

- episode `success=true`；
- `Safety Gate=PASS`；
- `Planar Board Gate=PASS`；
- Ground-Truth false-open gate=`PASS`，online open transition=`0`，false-open transition=`0`；
- raw image=`1399`，effective rate=`30.0438 Hz`；
- camera_info=`1399`，image↔camera_info pairing=`1399/1399=100%`；
- PX4 `/fmu/out/vehicle_odometry`=`4460`；
- existing `/simulation/uav/ground_truth_pose`=`2311`；
- descent/contact/NAV_LAND/Disarm=`0/0/0/0`；
- independent raw-sensor-input validator conclusion=`RAW_VISUAL_SENSOR_INPUT_CONTRACT_PASS`。

`evaluation.json` 的 legacy full prediction hard-gate aggregate 仍为 `passed=false`，因为若干 historical future-pose/future-twist performance gates 不通过；本阶段只依赖其明确的 `safety_passed=true`、`planar_board_passed=true` 与 manifest 中的 episode evaluation gate，不将 legacy aggregate 改写为本 capture contract 的 PASS。

## Native GT source failure

`ros2 bag info` 对正式 retry 的关键计数为：

```text
/simulation/uav/ground_truth_odometry : nav_msgs/msg/Odometry : Count 0
/simulation/uav/ground_truth_pose     : nav_msgs/msg/Odometry : Count 2311
/fmu/out/vehicle_odometry             : px4_msgs/msg/VehicleOdometry : Count 4460
raw camera image                      : sensor_msgs/msg/Image : Count 1399
```

`run.log` 同时证明：

1. `Simulator GT velocity capture: enabled`；
2. GT odometry `ros_gz_bridge` 成功创建；
3. rosbag recorder 成功订阅 `/simulation/uav/ground_truth_odometry`；
4. SITL、camera、PX4 odometry 与 existing GT pose 均持续产生数据。

因此当前直接事实是：**ROS topic schema/bridge/recorder path 存在，但 upstream simulator-native odometry 没有产生可录制消息。**

Frozen validator：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/validate_simulator_gt_velocity_capture.py \
  /tmp/simulator_gt_velocity_capture_20260903_retry/combined_s1
```

实际结果在 Bag 打开后停止于：

```text
RuntimeError: GT odometry topic contains no samples
```

因此以下内容均未被评分：

- source rate / P95 period；
- visual-origin latest/bracket coverage；
- header frame / child-frame semantic；
- central pose derivative linear/angular agreement；
- 5-block stability；
- runtime source accuracy。

`rigid_body_motion` reserved held-out 未访问。

## Runtime-free diagnostics

为避免把 source absence 错归因于磁盘或通用 bridge，随后只做了 runtime-free / existing-log 检查：

- Gazebo Sim 8 `gz-sim-odometry-publisher-system` shared library 已安装；
- project installed/source overlay 的 resolved SDF 中确实包含 `gz::sim::systems::OdometryPublisher`；
- frozen configured values仍为 `dimensions=3`、`odom_frame=world`、`robot_base_frame=x500_mono_cam_down_0/base_link`、`100 Hz`、`noise=0`、topic `/simulation/uav/ground_truth_odometry`；
- run log 未出现该 OdometryPublisher 的显式 load error；
- 但这些静态事实不足以证明 PX4 standalone spawn 运行时实际实例化并激活了该 publisher。

因此本阶段**不指定未经证明的根因**。下一阶段只允许先对 runtime model resolution / plugin attachment / publisher topic creation 链路做独立诊断。

Closeout fresh regression：

```text
colcon build = PASS
colcon test-result = 552 tests, 0 errors, 0 failures, 0 skipped
git diff --check = PASS
```

## Safety boundary

本结果不授权：

- 重跑第二次 infrastructure retry；
- 调整 100 Hz plugin rate、frame 名称、30 ms derivative span或任意 frozen gate；
- 访问 rigid held-out 进行 rescue；
- 将 simulator GT、VehicleOdometry 或 VehicleLocalPosition 切入 production；
- 修改 Predictive Landing Window；
- dynamic descent/contact；
- `NAV_LAND` 或 automatic Disarm。

下一步必须先保存并提交独立的 zero-sample publisher-chain diagnosis plan；只有根因被证实后，才可另行规划最小 implementation 与新的 capture qualification，而不能把它称作本阶段的第二次 retry。

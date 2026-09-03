# Simulator GT Velocity Zero-Sample Publisher-Chain Diagnosis

## Conclusion

```text
SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_ROOT_CAUSE_IDENTIFIED
```

根因不是 rosbag、ROS bridge、磁盘、Gazebo plugin library 缺失或 frozen numerical gate，而是：

> `start_sitl.sh --record-uav-gt-velocity` 只把 project `models_gt_velocity` prepend 到 `GZ_SIM_RESOURCE_PATH`，但 PX4 Gazebo standalone spawn 顶层 vehicle model 时并不通过 `GZ_SIM_RESOURCE_PATH` 搜索 `x500_mono_cam_down`。PX4 `px4-rc.gzsim` 直接构造 `file://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf`，而 `PX4_GZ_MODELS` 仍固定为 `/home/j/PX4-Autopilot/Tools/simulation/gz/models`。因此实际 runtime 顶层 SDF 是 PX4 upstream `x500_mono_cam_down/model.sdf`，其中没有 project-added `OdometryPublisher`，目标 Gazebo odometry publisher 从未被实例化。

这条链能直接解释 formal capture 中“GT bridge 创建、rosbag subscription 建立、ROS topic schema存在，但 `/simulation/uav/ground_truth_odometry` Count=`0`”的全部现象。

## Evidence chain

### 1. Project startup only changes `GZ_SIM_RESOURCE_PATH`

`scripts/start_sitl.sh`：

1. source `/home/j/PX4-Autopilot/build/px4_sitl_default/rootfs/gz_env.sh`；
2. close-range camera path将 project camera models prepend 到 `GZ_SIM_RESOURCE_PATH`；
3. `--record-uav-gt-velocity` 时再将 `models_gt_velocity` prepend 到 `GZ_SIM_RESOURCE_PATH`；
4. 不修改 `PX4_GZ_MODELS`。

Generated PX4 `gz_env.sh` 明确写入：

```text
PX4_GZ_MODELS=/home/j/PX4-Autopilot/Tools/simulation/gz/models
PX4_GZ_WORLDS=/home/j/PX4-Autopilot/Tools/simulation/gz/worlds
```

formal retry 日志虽然打印：

```text
Gazebo model priority: /home/j/ws_aruco_landing/install/moving_deck_sim/share/moving_deck_sim/models_gt_velocity
```

但该“priority”仅表示 Gazebo resource search path 首项，并不能改变 PX4 顶层 vehicle SDF 的 explicit file URI。

### 2. PX4 standalone spawn bypasses resource search for top-level SDF

PX4 `ROMFS/px4fmu_common/init.d-posix/px4-rc.gzsim` 在：

```text
PX4_SIM_MODEL=gz_x500_mono_cam_down
PX4_GZ_MODEL_NAME unset
```

时得到：

```text
MODEL_NAME=x500_mono_cam_down
```

随后明确构造：

```sh
sdf_str="<sdf version=\"1.6\"> <include> <uri>file://${PX4_GZ_MODELS}/${MODEL_NAME}/model.sdf</uri> ... </include> </sdf>"
```

因此 runtime top-level source 被锁定为：

```text
/home/j/PX4-Autopilot/Tools/simulation/gz/models/x500_mono_cam_down/model.sdf
```

而不是：

```text
/home/j/ws_aruco_landing/install/moving_deck_sim/share/moving_deck_sim/models_gt_velocity/x500_mono_cam_down/model.sdf
```

### 3. Upstream top-level model contains no target publisher

PX4 upstream `Tools/simulation/gz/models/x500_mono_cam_down/model.sdf` 只有：

- merged `x500` include；
- `model://mono_cam` include；
- fixed camera joint。

它没有：

```text
gz::sim::systems::OdometryPublisher
/simulation/uav/ground_truth_odometry
```

对 upstream `x500_mono_cam_down`、`x500`、`x500_base` 与 project runtime `mono_cam` include 做只读搜索，同样没有目标 publisher/topic。

因此只要 PX4 顶层仍从 upstream SDF spawn，就不存在任何 component 能发布 `/simulation/uav/ground_truth_odometry`。

### 4. Formal run log is consistent with this resolution

formal retry `run.log` 同时包含：

```text
Gazebo model priority: .../models_gt_velocity
INFO [init] Spawning Gazebo model
```

并且 nested x500/x500_base warning 的 source path明确来自：

```text
/home/j/PX4-Autopilot/Tools/simulation/gz/models/x500_base/model.sdf
```

close-range `mono_cam` 的 warning则来自 project install tree，说明 `GZ_SIM_RESOURCE_PATH` 的确能影响 nested `model://mono_cam` resource resolution；这反而进一步证明“nested resource search生效”与“top-level explicit PX4 file URI不受其替换”是两个不同机制。

### 5. Overlay itself is present and fresh

project source overlay 与 installed overlay `cmp` 完全一致。resolved project overlay SDF 确实含：

```text
filename=gz-sim-odometry-publisher-system
name=gz::sim::systems::OdometryPublisher
dimensions=3
odom_frame=world
odom_publish_frequency=100
odom_topic=/simulation/uav/ground_truth_odometry
```

本机 Gazebo Sim 8 也安装了：

```text
libgz-sim8-odometry-publisher-system.so.8.14.0
```

项目内 working deck/vessel models 使用相同 plugin filename/name、`odom_frame=world`、3D 与 standard odom topic structure。因此“plugin library不存在 / 基本 plugin XML 格式错误”不是当前 0-sample 的第一根因。

新 overlay 当前使用：

```text
robot_base_frame=x500_mono_cam_down_0/base_link
```

而 working deck examples使用 model-relative entity names。这个差异在未来真正加载 overlay 后仍需通过 implementation test/capture验证，但它**不能解释本次 formal run**，因为本次 runtime 根本没有实例化 project overlay plugin。

## Why bridge + recorder still existed

`ros_gz_bridge parameter_bridge` 可以按声明的 topic/type 创建 bridge，即使 Gazebo upstream 当前没有 producer。rosbag recorder也可以订阅对应 ROS topic。因此 formal run 中：

```text
bridge creation = success
rosbag subscription = success
Bag topic schema = present
message Count = 0
```

与“upstream simulator publisher不存在”完全一致，并不矛盾。

## Excluded causes for this formal zero-sample event

已排除作为第一根因：

- `/home` ENOSPC：唯一 retry 已在 `/tmp` 完整运行，其他高带宽 topic正常；
- rosbag subscription failure：run log显示已订阅；
- ROS bridge startup failure：bridge creation log存在；
- Gazebo OdometryPublisher shared library absent：library已安装；
- stale project overlay：source/install overlay一致；
- target numerical accuracy/frame gate：validator在0 sample处、数值评分前停止；
- whole-SITL failure：camera/PX4/existing GT/Safety/Planar均正常。

## Minimal repair direction

当前根因只要求修复**top-level model resolution**，不需要改外部 PX4 source。最小实现候选是：

```text
record_uav_gt_velocity == true
→ preserve upstream PX4 model tree in GZ_SIM_RESOURCE_PATH
→ conditionally point PX4_GZ_MODELS at project models_gt_velocity before PX4 starts
→ PX4 explicit file URI therefore resolves project x500_mono_cam_down/model.sdf
```

默认 `record_uav_gt_velocity=false` 必须继续保持原 `PX4_GZ_MODELS` 与 normal spawn 完全不变。

在实现前必须另行提交 plan，并用 static/dry-run tests锁定：

1. default path仍使用 upstream PX4 top-level model；
2. opt-in path的 PX4 explicit file URI指向 project overlay；
3. project overlay的 nested `x500` / `mono_cam` include仍可解析；
4. no production subscription/change；
5. 不在 implementation 阶段生成 formal Bag。

## Safety / provenance

本诊断：

- 未生成任何新 Bag；
- 未运行第二次 formal combined capture；
- 未访问 rigid held-out；
- 未修改 PX4 checkout；
- 未修改 production source/config；
- 未调整 100 Hz、frame、30 ms derivative span或 frozen gates；
- 未授权 Landing Window / dynamic descent / contact / NAV_LAND / automatic Disarm。

下一步只能先提交最小 top-level model-resolution implementation plan。

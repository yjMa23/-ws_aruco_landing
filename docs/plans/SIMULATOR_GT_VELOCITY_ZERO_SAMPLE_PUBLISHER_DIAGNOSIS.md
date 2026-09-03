# Simulator GT Velocity Zero-Sample Publisher-Chain Diagnosis Plan

## Trigger

Formal safe-altitude `combined seed1` native-GT qualification 已冻结：

```text
EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED
```

唯一授权 retry `/tmp/simulator_gt_velocity_capture_20260903_retry/combined_s1` 来自 clean commit，Safety/Planar/GT false-open/raw-input 均 PASS，但 `/simulation/uav/ground_truth_odometry` 在 Bag 中 Count=`0`。run log 已证明 ROS bridge 创建和 rosbag subscription 成功，因此当前 blocker 位于 simulator-native publisher 到 ROS evidence topic 之间，尚未证明具体根因。

## Scope

本阶段只做**静态/只读 publisher-chain diagnosis**。不修改代码、不生成新 Bag、不运行第二次 combined/rigid capture，也不调整任何已经冻结的实验参数或 gate。

需要回答以下问题：

1. PX4 `PX4_GZ_STANDALONE=1` + `gz_x500_mono_cam_down` 的实际 spawn path 如何解析 model SDF？
2. `GZ_SIM_RESOURCE_PATH` 中 project `models_gt_velocity` 的优先级是否真的决定 PX4 runtime spawn 使用的 `x500_mono_cam_down/model.sdf`，还是 PX4 使用自身 checkout 中的固定 model source？
3. project overlay 的 `gz::sim::systems::OdometryPublisher` 在 merged/included model 结构中是否能被实例化？
4. `<robot_base_frame>` 应使用 model-relative link (`base_link`) 还是 fully scoped runtime entity (`x500_mono_cam_down_0/base_link`)？
5. `<odom_topic>`、plugin filename/name 与 Gazebo Sim 8 installed implementation contract 是否一致？
6. source overlay 与 installed overlay 是否完全一致，启动脚本引用的是否是当前 install tree？
7. 与项目内已经工作的 deck/vessel `OdometryPublisher` 配置相比，新 overlay 唯一结构差异是什么？

## Evidence order

### A. Runtime model resolution audit

只读 PX4 startup/spawn code、model search logic、environment variables与启动日志，形成一条可追溯链：

```text
start_sitl.sh
→ PX4_GZ_* env
→ PX4 startup/spawn implementation
→ model URI/path resolution
→ actual SDF source
```

成功标准：能够证明 runtime 使用 project overlay，或证明它实际上仍使用 PX4 upstream model。

### B. Plugin contract audit

对比：

- project `models_gt_velocity/x500_mono_cam_down/model.sdf`；
- installed overlay；
- PX4 upstream `x500_mono_cam_down/model.sdf`；
- project working `moving_deck` / vessel OdometryPublisher examples；
- locally installed Gazebo Sim 8 OdometryPublisher headers/docs/package metadata（若可用）。

成功标准：识别一项可由本机源码/配置直接证明的 invalid attachment/frame/topic contract，或明确排除这些静态假设。

### C. Existing-log consistency

只读唯一 retry 的 `run.log` / Bag metadata，确认：

- no plugin load error；
- bridge creation；
- recorder subscription；
- camera/PX4/existing GT publishers正常；
- target topic Count=`0`。

不使用新的 SITL run来补证据。

## Classification

本阶段只允许以下两类结论：

```text
SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_ROOT_CAUSE_IDENTIFIED
```

要求：至少有一条本机静态/runtime-existing-log evidence chain 唯一支持一个根因，并能解释为什么 bridge/topic schema存在但消息为0。

或：

```text
SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_ROOT_CAUSE_NOT_IDENTIFIED_STATICALLY
```

要求：列清已排除项，并定义后续最小 runtime introspection；不得通过重跑 formal capture替代诊断。

## Stop rules

禁止：

- 再次执行 formal `combined seed1` capture；
- 访问 `rigid_body_motion` held-out；
- 修改 100 Hz plugin rate；
- 修改 frame/topic/30 ms derivative span后直接重跑；
- 放宽 coverage/accuracy/safety gate；
- 将 simulator GT 或任何候选 runtime source接入 production；
- 修改 Landing Window / descent / contact / `NAV_LAND` / automatic Disarm。

若识别根因，本阶段仍**不修改实现**。必须先同步 diagnosis result、SYSTEM_OVERVIEW/NEXT_DEVELOPMENT_PLAN，并提交；之后另行保存并提交最小 implementation plan，才能进入修复。

## Verification

本阶段只有文档和只读命令：

```text
root-cause evidence chain complete
no new Bag generated
reserved rigid held-out untouched
production source/config unchanged
git diff --check = PASS
```

# Raw Visual Evidence Capture Contract — Build & Validation

## 1. 现有能力

`scripts/start_sitl.sh` 已经提供：

```text
--record-camera-debug
```

启用后在普通 bag topics 基础上追加：

```text
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/camera_info
/aruco/debug_image
```

本阶段不改这条 runtime recording path，只增加独立 validator。

## 2. Validator 实现

新增：

```text
scripts/validate_raw_visual_evidence_capture.py
```

输入一个 rosbag directory，读取三个固定 visual topics，输出 JSON：

- topic count；
- first/last header stamp；
- duration/effective rate；
- backward/duplicate stamp count；
- image→camera_info nearest-header pairing coverage 与 dt summary；
- image→debug-image nearest-header pairing coverage 与 dt summary；
- frozen gate pass/fail；
- conclusion。

不读取 Ground Truth。

## 3. Pure helpers

将 header-time contract拆成 ROS-free helper，便于普通 unittest：

```text
stamp_sequence_diagnostics(times)
nearest_pairing_diagnostics(reference_times, candidate_times, tolerance_s)
classify_capture(...)
```

## 4. Regression

新增：

```text
src/aruco_precision_landing_cpp/test/test_raw_visual_evidence_capture.py
```

至少覆盖：

1. monotonic sequence通过；
2. backward timestamp失败；
3. duplicate timestamp只报告不直接失败；
4. effective-rate公式；
5. nearest pairing选择最近 sample；
6. pairing tolerance边界；
7. camera_info coverage gate；
8. debug coverage gate；
9. image-rate gate；
10. missing topic / empty stream classification失败。

接入 package CTest。

## 5. 后续正式 capture 命令模板

contract提交后，新的独立 capture stage才允许执行，例如：

```bash
python3 scripts/run_single_experiment.py \
  --environment marine \
  --scenario combined \
  --seed 1 \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --record-camera-debug \
  ...
```

具体 controller参数必须由下一阶段 capture plan从当前 strongest safe-altitude frozen配置继承，不在本阶段改变。

## 6. 交付门

```bash
git diff --check
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon test
colcon test-result --verbose
```

全部通过并同步 README / package README / OPERATIONS / SYSTEM_OVERVIEW / DATA_PROVENANCE / docs index / NEXT_DEVELOPMENT_PLAN 后提交 clean checkpoint。

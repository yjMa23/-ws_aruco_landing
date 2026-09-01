# Raw Visual Evidence Capture Contract Plan

## 1. 目的

现有 formal control Bag 缺少 raw camera image / marker-corner coordinates，无法离线研究 image-space multi-frame visual twist。项目已有 `--record-camera-debug` 开关，可额外录制 raw image、camera_info 和 detector debug image，因此本阶段不修改 detector算法，只把这条现有录制能力冻结成可验证的数据契约。

## 2. 范围

本阶段只实现：

- raw visual capture validator；
- 单元/CTest；
- 文档与操作命令；
- 对 `--record-camera-debug` 现有 topic contract 做静态核对。

不运行新 SITL，不修改 ArUco 检测、DeckMotionEstimator、controller、Landing Window 或 state machine。

## 3. 冻结 topics

现有 camera bridge：

```text
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/camera_info
```

`--record-camera-debug` 额外录制：

```text
<raw image topic>
<camera_info topic>
/aruco/debug_image
```

validator 不允许用 Ground Truth替代任何 visual topic。

## 4. Validation gate

对后续每个 raw-visual Bag 必须验证：

```text
raw image count > 0
camera_info count > 0
debug image count > 0
finite/nonzero header stamps
header stamps monotonic nondecreasing
raw image -> nearest camera_info pairing coverage >= 99%
pairing |dt| <= 0.05 s
raw image -> nearest debug-image pairing coverage >= 95%
pairing |dt| <= 0.05 s
raw image effective rate >= 20 Hz over formal span
```

同时报告 duration、counts、rate、pairing dt P50/P95/max、duplicate stamp count。

## 5. 输出

新增：

```text
scripts/validate_raw_visual_evidence_capture.py
src/aruco_precision_landing_cpp/test/test_raw_visual_evidence_capture.py
```

并接入 CTest。

## 6. 退出

validator 与全 workspace regression通过后，同步 docs/README、OPERATIONS、SYSTEM_OVERVIEW、DATA_PROVENANCE、NEXT_DEVELOPMENT_PLAN 并提交 clean checkpoint。

只有该 checkpoint 后才允许单独保存 capture plan并生成 `combined_s1 + rigid_body_motion_s1` safe-altitude raw-image数据。Dynamic descent/contact、NAV_LAND、automatic Disarm继续禁止。

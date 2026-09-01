# Raw Visual Evidence Capture Contract Theory

## 1. 目标

后续 image-space multi-frame visual twist 只能建立在真实 runtime-observable visual data上。现有 formal control Bag只有 `/aruco/pose` 和聚合诊断量，缺少 raw image，因此本契约先保证 raw camera evidence 的时间、覆盖率和配对关系可复现。

## 2. 时间基准

validator 只使用 ROS message header stamp 评价 camera evidence，不用 rosbag wall time替代 sample time。

对 raw image i：

```text
t_i = image.header.stamp
```

camera_info 与 debug image分别取 header-time 最近邻：

```text
j* = argmin_j |t_info,j - t_i|
k* = argmin_k |t_debug,k - t_i|
```

有效配对要求：

```text
|t_info,j* - t_i|  <= 0.05 s
|t_debug,k* - t_i| <= 0.05 s
```

该容差只用于 capture completeness，不代表后续 estimator允许 50 ms 时序误差。

## 3. Monotonicity

每个 visual topic的 header stamp必须 nondecreasing。报告：

- backward timestamp count；
- duplicate timestamp count；
- first/last stamp；
- duration。

任何 backward timestamp都使 contract失败。

## 4. Effective rate

raw image effective rate：

```text
rate = (N-1)/(t_last-t_first)
```

要求：

```text
rate >= 20 Hz
```

这是为了保证后续 multi-frame twist 至少具有明显高于 5 Hz GNSS 的 temporal information density；它不是新的控制器运行参数。

## 5. Pairing coverage

定义：

```text
camera_info_coverage = paired_info_images / raw_image_count
debug_coverage       = paired_debug_images / raw_image_count
```

冻结 gate：

```text
camera_info coverage >= 99%
debug image coverage >= 95%
```

camera_info是后续几何重建必需输入，因此要求更高；debug image只作为 detector-level visual provenance，对偶发启动/关闭边缘帧保留少量容差。

## 6. Ground Truth边界

validator完全不读取 `/simulation/deck/ground_truth` 或 `/simulation/uav/ground_truth_pose` 来修复、补全或生成 visual evidence。Ground Truth可在后续独立 estimator qualification阶段用于 offline scoring，但不能成为 raw visual source。

## 7. 安全边界

本契约不修改 camera bridge、ArUco detector、DeckMotionEstimator、controller或Landing Window。它只验证已有 `--record-camera-debug` 录制结果是否足以支持后续离线视觉算法研究。

后续 capture 仍必须保持 safe altitude、no descent/contact、NAV_LAND=0、automatic Disarm=0。

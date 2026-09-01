# Raw Visual Evidence Capture Contract Implementation Result

## 1. 结论

```text
RAW_VISUAL_EVIDENCE_CAPTURE_VALIDATOR_READY
```

项目原有 `--record-camera-debug` 路径已经能够录制：

```text
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/image
/world/aruco/model/x500_mono_cam_down_0/link/camera_link/sensor/camera/camera_info
/aruco/debug_image
```

本阶段没有修改 camera bridge、ArUco detector、DeckMotionEstimator、controller 或 Landing Window，只新增独立 capture validator 与 regression。

## 2. Validator contract

新增：

```text
scripts/validate_raw_visual_evidence_capture.py
```

固定检查：

```text
raw image / camera_info / debug image count > 0
finite positive header stamps
header stamps nondecreasing
raw image effective rate >= 20 Hz
image->camera_info nearest-header coverage >=99%, |dt|<=0.05 s
image->debug-image nearest-header coverage >=95%, |dt|<=0.05 s
```

输出 machine-readable JSON，并报告 counts、duration、rate、duplicate/backward stamps、pairing dt P50/P95/max。

Ground Truth usage=`none`。

## 3. Regression

纯时间/配对逻辑 regression：

```text
12/12 PASS
```

覆盖 monotonic/backward/duplicate、rate、nearest pairing、tolerance边界、coverage gate、empty stream等。

## 4. Negative sanity check

对既有：

```text
results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag
```

运行 validator，得到：

```text
missing raw image       = yes
missing camera_info     = yes
missing debug image     = yes
conclusion               = RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL
exit code                = 2
```

这与前一阶段 topic audit完全一致，证明旧 Bag不能被错误提升为 raw-visual evidence。

## 5. 下一步

只有本阶段 clean checkpoint之后才运行新的 raw-camera capture。下一 capture stage必须先保存独立计划，并从 clean commit继承当前 safe-altitude PREDICTION_INFORMED_REFERENCE_MPC配置；只运行 `combined seed1 + rigid_body_motion seed1`，显式 `--record-camera-debug`，不开放 descent/contact。

每个新 Bag必须同时通过：

- raw visual contract；
- existing Safety/Planar/evaluation gate；
- no descent/contact/NAV_LAND/automatic Disarm；
- manifest `git_dirty=false`。

## 6. 安全边界

本阶段未运行新 SITL。dynamic descent/contact、Ground Truth runtime use、future horizontal twist、NAV_LAND、automatic Disarm继续禁止。

最终 full-workspace regression=`515 tests, 0 errors, 0 failures, 0 skipped`，`git diff --check=PASS`。

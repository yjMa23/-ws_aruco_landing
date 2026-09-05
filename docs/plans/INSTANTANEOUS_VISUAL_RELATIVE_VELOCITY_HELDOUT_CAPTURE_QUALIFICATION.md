# 瞬时视觉相对速度独立采集与资格化

## 目标和前置门

仅在已提交的design结果为 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_DESIGN_SUPPORTED` 后执行。本阶段取得独立rigid-body场景数据，检验冻结R0相对速度是否泛化；不把候选接入production。

冻结算法为 `qualify_instantaneous_visual_relative_velocity.py` 的 `recover_relative_velocity` 和既有measured-KLT/PnP/instantaneous solver。不得根据新数据改变候选、KLT/Board/角速度/姿态、相机杆臂、滤波器、阈值、lag集合或sample timestamp。旧失败的位姿quadratic-fit、绝对速度平滑/融合仍关闭。

## 数据策略与采集边界

不读取既有reserved held-out Bag。本轮只新增 **marine rigid_body_motion seed1** 一份prospective held-out采集，沿用combined design的强传统安全高度controller配置。新Bag包含native UAV GT odometry，供已修正参考点的离线relative真值使用。

必须先提交本计划；evaluator的held-out模式完成unit/regression并提交后，才允许采集。使用该实现提交的干净隔离worktree；保留用户主工作区原有未提交文件。正式manifest必须generation dirty=false。采集前确认没有其他用户SITL任务占用，不结束不属于本任务的进程。

固定配置：

```text
environment=marine
scenario=rigid_body_motion
seed=1
tracking_mode=PREDICTION_INFORMED_REFERENCE_MPC
gnss_profile=ideal
velocity_feedforward_gain=0.25
prediction_reference_lookahead=0.45 s
rendezvous_altitude=7.0 m (deck上方约5 m)
record_duration=30.0 s after tracking starts
startup_timeout=180 s
record_camera_debug=true
record_uav_gt_velocity=true
fixed_lag_shadow/control_authority=false
relative/final descent/contact=false
NAV_LAND/automatic Disarm=false
```

沿用matrix runner默认headless路径。输出到新建的 `/tmp` 实验目录（通过命令行传入），运行前至少有15 GiB可用空间。禁止覆盖旧数据、重复失败轮次、换seed或在结果后调整采集时长。基础设施失败保留日志/manifest，先提交原因与恢复计划，不自动重采。

命令模板（环境按OPERATIONS配置，执行目录为干净worktree）：

```bash
python3 scripts/run_deck_motion_shadow_experiments.py \
  --workspace "$VALIDATION_WORKTREE" --output "$CAPTURE_ROOT" \
  --environment marine --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --gnss-profile ideal --scenarios rigid_body_motion --seeds 1 \
  --velocity-ff-gain 0.25 --prediction-reference-lookahead 0.45 \
  --record-camera-debug --record-uav-gt-velocity \
  --record-duration 30 --startup-timeout 180 --require-clean-git
```

先对相同命令执行 `--dry-run`，确认高度和所有安全开关；通过后正式命令不带dry-run。如CLI当前名称与模板不符，只修正名称使冻结值不变并记录，不默默改参数。

## 采集资格化

先运行既有 `validate_raw_visual_sensor_input_contract.py` 与 `validate_simulator_gt_velocity_capture.py`。必须满足其原始冻结门，不修改validator来获得PASS。episode Safety/Planar/GT-false-open均PASS，no descent/contact/NAV_LAND/Disarm；manifest/code/config/hash完整且clean。

同时要求当前corrected native-GT frame与O→B→C reference-point qualification PASS；不能再使用unaligned oracle。单episode runner的matrix marker-count aggregate结论单独保留，不可伪装成episode sensor/safety gate；只有实际episode gates和上述validator全部PASS才可运行relative source评分。

## Held-out evaluator 变更

增加显式 `--held-out`（默认false），保持原design模式及982-origin/冻结B0/L0 metric replay不变。新模式只允许manifest `scenario=rigid_body_motion, seed=1, environment=marine, git_dirty=false` 且录制原始图像和native-GT启用、episode safety gates通过的输入。纯相对速度候选函数保持逐字不变。

新Bag不要求与design有相同origin数量或绝对误差；要求：

- 接受的instantaneous origins至少500；
- 报告上游runtime-origin生成failure_counts；相对该层输入的retention>=99%，不隐藏被过滤样本；
- 每个origin的B0重构与S0=R0消去max error<=1e-12 m/s；
- native-GT frame/reference-point PASS、GT缺失=0；
- frozen R0 coverage>=99%、RMSE<=0.10 m/s、P95<=0.20 m/s、worst-5-block RMSE<=0.12 m/s、abs(best lag)<=0.05 s；
- candidate construction/solve/nonfinite/future-use failure=0。

relative主评分使用同一图像sample time，固定lag诊断同时移动deck/body真值时间，不回写主评分时间。绝对B0/L0误差作为诊断保留，不套用design场景固定数值，也不作为R0性能门。

样本量、capture contract或provenance未通过，分别报告明确原因并停止性能解释。所有冻结门通过才为 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_SUPPORTED`；精度未通过为 `INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_NOT_SUPPORTED`。失败不产生后备候选、不调参重跑。

## 时钟与实时性边界

当前offline release契约使用rosbag storage timestamps排序，图像/映射后的motion使用simulation sample time。两个时钟之间未建立可复现映射，因此端到端image-receipt/control age继续报告NOT_MEASURED。绝不相减后报告虚假的延迟，也不把source lag=0解释成零处理延迟。

该限制不改变采样时刻的source精度验收，但production shadow之前必须新建真实ROS callback/control-time时序契约；未测实时性不允许直接控制或下降。

## 实现、测试与交付

先用合成manifest和固定source metrics验证held-out门、最低样本数、上游retention分母、source精度边界、失败优先级；design现有5项测试和冻结JSON选择/分类必须回归。复用既有loader、sensor/native-GT validator、rigid-body reference修正和统计；不增加依赖、production订阅或消息。

在隔离worktree按OPERATIONS构建全部三个包，执行colcon test/test-result及diff check；实现提交后再采集。采集/评分分别保存manifest、完整JSON、生成/评分提交、参数与数据哈希，结果同步SYSTEM_OVERVIEW、NEXT_DEVELOPMENT_PLAN、DATA_PROVENANCE、根/包README和操作指南。

## 最终目标衔接

Held-out通过后，下一步是独立production-shadow theory/build计划：实现真实image callback/控制周期时间记录、同输入隔离与relative source可见性/延迟验证，然后才做default-off safe-altitude控制A/B。其退出仍需连续true readiness>=1 s、有效online开窗、false-open=0及static/rollpitch无回退。

预测absolute deck motion、动态下降参考、combined触地、正式鲁棒性和HIL仍未完成。本阶段不解锁它们，也不改变任何下降/contact/Land/Disarm安全门。

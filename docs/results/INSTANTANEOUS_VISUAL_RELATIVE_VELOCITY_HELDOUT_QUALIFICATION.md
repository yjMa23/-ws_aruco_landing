# 瞬时视觉相对速度独立数据资格化

## 冻结结论

`INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_SUPPORTED`。

按计划 `1e8fc4b`，从实现提交 `23325f5cf879fdc8ce3c8ee6d7c07d26a37daa76` 的干净detached worktree只执行一次prospective `marine / rigid_body_motion / seed1`采集。原reserved held-out未读取，没有重采、换seed、调参或production接管。

## 采集与安全

固定PREDICTION_INFORMED_REFERENCE_MPC、ideal GNSS、velocity FF gain=0.25、lookahead=0.45 s、7.0 m local高度（约5 m deck-relative）、进入tracking后记录30 s。开启raw camera/native UAV GT录制；fixed-lag shadow/control authority、relative/final descent与contact全部关闭。

隔离worktree三个包构建成功，全仓 **570 tests, 0 errors, 0 failures, 0 skipped**。runner与launcher dry-run均通过，manifest generation dirty=false。正式runner exit=0、episode Safety/Planar/GT false-open均PASS；descent/contact/NAV_LAND/Disarm计数全0。在线window opens=0，此次飞行是已冻结controller的数据采集，不是R0接管后的readiness试验。

原始图像1452帧，约30.302 Hz；CameraInfo1451帧，按原50 ms契约image pairing=100%。native-GT3992条，约83.333 Hz、period P95/max=12/12 ms，visual latest/bracket coverage均99.931%。既有raw-sensor与native-GT validators原门全部PASS，未修改validator。

## Held-out source精度

R0恢复函数与design提交逐字一致。候选不接受绝对VO/VLP线速度或GT；measured-KLT、PnP、瞬时solver及所有阈值保持不变。

| 指标 | Held-out结果 | 原冻结门 |
| --- | ---: | ---: |
| Accepted origins | 994 | >=500 |
| Upstream retention | 994/994=100% | >=99% |
| R0 coverage | 100% | >=99% |
| Relative velocity RMSE | 0.06894143 m/s | <=0.10 |
| Relative velocity P95 | 0.14736106 m/s | <=0.20 |
| Worst chronological block RMSE | 0.07980262 m/s | <=0.12 |
| Best lag | 0 s | abs<=0.05 |
| Construction/solve/nonfinite/future-use failure | 0 | 0 |

五个block RMSE=`0.05494/0.07980/0.06560/0.06563/0.07598 m/s`。GT缺失=0、corrected native frame/reference-point PASS；B0 per-origin重构误差max=0、R0=S0消去误差max=`4.586e-16 m/s`。新场景不要求与design的绝对误差/982数量相同，原design默认路径仍保留这些固定回放门。

这里的upstream retention与coverage对应runtime-origin层，不是整个视觉前端相对所有1452 raw frames的可用率。原图像到有效marker/flow的任务级可用率仍需在online shadow中单独记录。

## 实现与时序验证

新增manifest、最少样本数、上游原始分母retention及失败早停检查首次因缺少入口/helper失败，随后9项unittest通过。原design冻结JSON gate/classification回归通过；设计函数没有修改。

motion样本相对image sample time的age P95=`13.9175 ms`。端到端image callback/control age仍为NOT_MEASURED：rosbag storage与simulation时钟没有资格化映射，不能相减；best lag=0不代表零处理延迟。该限制未进入source精度门，也不授权控制接管。

## 数据与复现

完整数据位于 `/tmp/instantaneous_relative_velocity_heldout_20260906/rigid_body_motion_s1`。验证日志、runner/launcher dry-run与采集前PX4参数快照位于同一root的 `validation/`。全部9个已关闭采集文件（含Bag、metadata、配置、manifest、evaluation与run.log）的哈希见 [数据哈希](INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_DATA_HASHES.json)。

[完整评分JSON](INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_QUALIFICATION.json) SHA256=`458eddf88604b4e7e2d73fe75ffc119709ade38d756fd4860fdc14e6b781746c`。

外部PX4 commit=`2ba5840a19ab00f92ce66ee5c09060745d3c6725`，px4_msgs commit=`f7d9fcb65e2cdf4cf556f658bde55682403dcc8c`。采集前parameters.bson/backup共同SHA256=`2ec3f7fbf2e5521cd9eea56cc04394f8f2f53a0846be6ec3a116c58b9a5984bf`；没有为本轮新增PX4参数覆盖。

采集与评分命令见 [操作指南](../guides/OPERATIONS.md#瞬时视觉相对速度-held-out-模式) 和 [冻结采集计划](../plans/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_CAPTURE_QUALIFICATION.md)。collector与evaluator均运行于23325f5，未修改独立worktree。

## 下一步与最终目标

先执行 [C++核心与分工等价性](../plans/VISUAL_RELATIVE_TWIST_CPP_CORE_AND_STAGING_PARITY.md)，为detector视觉端/landing角速度与坐标补偿端准备ROS-free核心；通过后再设计真实回调时序及default-off production shadow。

本次只证明一个独立rigid-body episode上的source泛化，不证明跨所有seed/场景或闭环控制收益。R0未进入MPC、Landing Window、下降参考或状态机。连续readiness、动态下降/combined触地、鲁棒性和HIL仍未完成；NAV_LAND/自动Disarm保持禁止。

持久归档：`results/instantaneous_relative_velocity_heldout_20260906.tar.gz`（1397346916 bytes，Git忽略）。SHA256=`7f5bd032691d2a5e0a5f36b833796cff22a9f947a046a8a6c5bc138ee8202b5e`。压缩后完整读回并逐一核对9个采集文件哈希，全部一致；归档包含validation日志与PX4参数快照。

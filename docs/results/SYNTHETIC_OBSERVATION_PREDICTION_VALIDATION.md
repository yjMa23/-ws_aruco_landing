# 模拟观测、原 6DoF estimator 与独立残差数据验证

2026-10-12。状态：**OBSERVATION_PIPELINE_REPRODUCED_CALIBRATION_UNQUALIFIED**。带噪缺帧观测→原 `DeckMotionEstimator`→6DoF 预测→独立解析评价已实际执行，开发/校准/测试数据身份分离；仿真统计校准尚未通过，不提供真实安全概率或 guard 消费资格。

[理论/I/O/验收](../reference/SYNTHETIC_OBSERVATION_PREDICTION.md)、[空目录复现命令](../guides/SYNTHETIC_OBSERVATION_PREDICTION_BUILD.md)。小证据 `build/synthetic_observation_prediction_20261012` 保存配置/build/CTest argv、环境、退出码和日志、源码快照、597 个编译依赖 SHA、JSON 和两个目录独立数据比较。raw 在 `/var/tmp/synthetic_observation_prediction_20261012` 与 `/var/tmp/synthetic_observation_prediction_release_20261012`，归档路径/SHA 见 RUN 的 archive_manifest.json。没有修改 estimator、guard、冻结基线、在线节点、任何旧结果或 FAIL；没有 stage/commit/push、SITL、在线接管、正式采集或实机运行。

两轮空目录 Release 各 2/2 CTest 通过，其中原 estimator 11/11 GTest；首轮因原 synthetic trajectory validator 的链接依赖未列全而 build exit2，日志保留。补齐原数学 source 的链接后实际 build/测试 exit0；没有修改数学实现。

每轮实际生成五运动×三个 split×八个 replicate，共 120 episode、36,120 origin。每 episode 15 s，带冻结独立有界位姿噪声、周期性双帧缺失、短失效和超过原 reinitialize gap 的长失效。原预测结果保存 689,808 个有效未来点，另保留 3,272 个未初始化/超过最大时域 origin；没有替换缺帧输入或删去失效。

独立 Python 只用解析 world 参数标注未来 GT，不调用 tested estimator/model 函数。它验证传感器噪声上界、完整 origin/21-point 时域覆盖、冻结 UAV origin、四元数与 NED 空间角速度关系、未来预测传播、所有四渠道残差。有限差分空间角速误差最大 `1.1893e-12`；未来传播最大位置/速度/姿态/角速差分别 `8.8818e-15 / 2.2204e-15 / 5.6864e-17 / 5.5511e-17`，低于原 `1e-10` 检查。

只读 observations 再次 replay 的 prediction CSV 字节相同；改变 cutoff 之后的观测，cutoff 之前全部预测不变。NaN 输入在建输出前退出2，未生成预测文件。三 split 的 episode、seed 及每 episode 原始观测身份 SHA 无交集；历史真实/Marine held-out 未被读取。两个空目录的 observations、predictions、residual_samples、episodes、config、经验界和 test coverage 七项 SHA 完全相同。

统计界只由 calibration 的每 episode 最大残差构成，每 scene/horizon/channel 有八个独立 calibration episode。先保存并冻结界文件 SHA，再从此文件评价八个独立 test episode，不据 test 调整界。development 未参与界计算。各 motion/horizon/channel 独立 test episode coverage 为 `0.375–1.0`；420 行中 282 行低于 95%。八个 calibration episode 的有限经验最大值无法给出 95% 分布无关保证，undercoverage 全量保留。软件数学重放通过不代表统计校准通过；`real_H_s=0`、runtime=false、joint_scope=NOT_QUALIFIED。

完整观测、预测、逐点 residual CSV、calibration 界、test coverage/width/P50/P90/P95/P99/worst episode 均已交付。接入一般窗口前仍需独立的仿真不确定性表示/可信时域资格，以及 whole-trajectory 联合覆盖与执行残差；不能把这些经验界标为 `kKnownSyntheticDeterministic`。原 estimator legacy trusted flag 只作原算法输出保存，不能冒充校准结论。本结果不包含图像渲染/ArUco 检测、GNSS 全任务、接触/冲击/反弹/settle 或任何着陆成功声明。

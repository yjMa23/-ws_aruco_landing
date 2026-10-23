# 六通道连续联合包络离线验证

2026-10-19。仅同一 development 的六通道联合外集合→连续参考转换，不是实际可达窗口或完整源资格。旧模型/观测/球/失败/5mm/Tc/50ms/30s/39/42与baseline保持，H=0、landing_success=null；未生成新calibration/test或控制器测试，未运行新controller/plant/全仓build/test。

原20快照的所有35523保留叶cap/频率域与全部消费字段已独立对回完整父源。复用已验原生值/一阶/二阶支持与Hermite/Bernstein，输出4000闭5ms cell、4020同曲线节点和一般yaw四足整个cell预算。无额外LP/GT输入。独立Fraction重建权重/导数cap/四球，80位区间重算整cell三角几何及全部节点R/ω/α；20/4000/4020通过，名义18字段最大误差2.263438e−14。父820694证书复用，不假称本模块重新证明。

原30s内3000cell有1297个理想脚点预算<5mm，static/constant/heave/rollpitch/combined分别71/400/312/277/237；分场景最小3.705777/1.146464/2.164135/2.549114/.577291mm。去除开始时刻<50ms的必要过滤后为63/380/295/257/218。完整连续机会见ideal_intervals.json，未计tick600的任务外区间；这些不含实际机体状态/执行误差、可达性和全部39/42约束。

数学PASS后GT独立评价8020个节点/内部点：18通道区间、四球、理想脚点预算以及被接受cell的实际理想gap均0违反。采样只作回归，不承担连续证明。评价器组合场景曾覆盖掉z线性漂移：新增不变性用例实际复现exit1，再把覆盖改为相加；原失败源码/命令/log/exit保留，预测器和冻结模型未改。最终10单元通过，旧连续12与父局部13回归通过。

原20/数学/GT实际耗时12.524889/28.789391/9.634818s，均exit0。146成员16109496B已字面封存并实际写出/fsync/重读，原archive SHA见original_actual_restore.json。恢复源码无原PYTHONPATH运行10单元、空目录冷20、全4000数学和8020 GT均exit0；20xz/非时间索引、数学report/progress、GTreport/errors.csv.xz分别字节相同。冷20/数学/GT为12.510235/28.844094/9.738681s。原/冷全部作业终态，不重启旧PID。

162个原始耗时样本与账本保留。原每例输入载入→构造→压缩/fsync mean/P95/P99/max=.616868/.691909/.979722/1.051675s，20/20超50ms；构造本身mean=.491532s。through_payload不含最后SHA/index/stdout；另记整个子进程。原有并发父恢复数学，冷批独立运行，均不称WCET。计时不含父频率/LP源、像素/对齐、窗口、NMPC、采用、plant与完整任务记录。单LP的毫秒成本不能补足此门。

复现入口见[重放说明](../guides/CONTACT_JOINT_CONTINUOUS_ENVELOPE_REPLAY.md)，所有命令/退出码/日志、冻结SHA、实际输入、GT原样本、冷热计时、失败和恢复凭证见[证据索引](CONTACT_JOINT_CONTINUOUS_ENVELOPE_EVIDENCE_INDEX.json)。后续metadata/最终收据actual restore以该索引为准。完整离线Goal仍ACTIVE。

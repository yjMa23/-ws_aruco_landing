# 六通道原生连续包络验证

2026-10-19。复用父Hermite/Bernstein和区间算术，将六通道三导数、200闭区间与四个保守球作为原生算子实现；输入是已独立核验的同20 development快照，未改变锚点、噪声、先验、网格、原球或任何捕获/控制约束。H0，不注册生产proof；不输出实际无人机状态/命令/plant或新cal/test。

6项C++及5项Python通过；20快照/4000 cell/72000个通道导数区间由独立Fraction Hermite线性系统及Bernstein配点重算，全数保守，最大额外端点2.731733e-14、球2.736700e-14，均远小于事前1e-9门。独立重新核40个父payload，锚点/导数界/角速率字段逐项一致。原连续10项回归、gap 7项、旧uncertainty C++及NumPy全39/42参考通过。

原生完整200 cell热计算mean/P95/P99/max为0.572636/0.581638/0.711216/0.743611ms；每例重新构造权重加首次计算mean8.257862/max9.130004ms。读取、构造、两次完整计算与全部结果序列化/flush合计mean11.289263/max12.353214ms，原20均无50ms miss。冷结果及全部mean/P95/P99/max见完整计时账本。该范围不含父源频率树/LP更新、名义201节点/geometry、像素/观测、一般窗口、NMPC、实际采用、plant或完整记录；不能把父Python全功能.616s直接作为同工作量speedup基准。

176成员14125093B已全部实际写出/fsync/重读，恢复源空目录重新构建6 C++/5 Python及完整20/4000数学核验通过；原/冷全部20非时间数据、数学报告和输入fixture字节同一，实际编译export二进制SHA也相同。完整冷日志、原始时钟和最后metadata/收据按[证据索引](CONTACT_NATIVE_CONTINUOUS_ENVELOPE_EVIDENCE_INDEX.json)及[重放说明](../guides/CONTACT_NATIVE_CONTINUOUS_ENVELOPE_REPLAY.md)交付。

第一次构建exit2是同一行两个GTest EXPECT_THROW标签冲突，原失败源码/日志保留，仅拆行修正。直接重跑父CTest触发其独占Python输出FileExistsError/exit8，未覆盖该证据；随后对父二进制与NumPy读者指定新输出路径，全部通过。重跑更新的CTest/GTest临时日志不作为父模块冻结证据，父原始payload/archives/源码不改。

仅回收207个已完成交付的自身package_build中的.o/.a可重建缓存，逐文件hash/大小/路径及446891520B回收凭证留存；全部源码、输入、原始输出/FAIL、可执行程序、shared library和archive保留。保护6文件、HEAD及空暂存区核验通过，无stage/commit/push。

完整离线Goal仍ACTIVE。完整因果增量源更新、状态相关误差类型化消费/实际窗口、观测至owner/NMPC/独立plant接触驻留、未见控制测试/非对齐失配、共同公平实验与全仓最终构建测试仍待验收；原混合支持批7/40>50ms、旧球失败与全部历史FAIL保持。

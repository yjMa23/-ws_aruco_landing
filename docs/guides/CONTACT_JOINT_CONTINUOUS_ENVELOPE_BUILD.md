# 六通道连续联合包络构建

复用现有Python3.10.12/NumPy1.21.5/SciPy1.8.0/mpmath1.3.0及已验Fraction/Interval，不装库。只新增test/contact_joint_continuous_offline与新RUN，不修改旧连续或局部系数源；先冻结理论/本说明/父源实现与原输出/完整数学/GT门，再实现紧凑快照抽取/独立字段核对、连续算子和全20驱动。

复用旧continuous_envelope.error_cell、cell_grid及square_root_up/outward；新一般yaw脚点只按理论解析公式。新源码单元/异常/几何通过后冻结，再抽原20快照并独立逐叶核所有消费字段，封存快照后顺序单进程生成全20。OMP/OPENBLAS各1，PYTHONDONTWRITEBYTECODE=1，TMPDIR=RUN/tmp。所有命令/argv/env/exit/log/构造与输出压缩fsync时间保留；计算不并行作候选计时，仍记录与既有冷重放的资源重叠。

先全部数学，PASS才单独GT，GT errors用csv.xz保留全部原样本节省空间，不回灌选择。报告全4k/4020/8020、原30s理想cell分场景、全trace mean/P95/P99/max/50ms miss且明确不含父全频率识别/像素/窗口/求解/采用/plant。全父输入可由已交付前模块大档案恢复；新模块实际冷重放从独立核过的紧凑输入及冻结源码开始，不能复制旧payload充新输出。模块原始数据/源/资格收据/独立/GT/成本literal归档并逐成员实际写出/fsync/重读，文档同步；不启动新cal/test/controller/plant、SITL或stage/commit/push。

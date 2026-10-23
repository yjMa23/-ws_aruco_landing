# 固定半空间缓存基：证书通过，紧致性失败

2026-10-19，仅开发数据/既有40矩阵、固定6个已验dual种子。原模型/输入/球/所有FAIL/5mm/Tc/50ms/30s/39/42及baseline不变；缓存不修改实际状态，不读GT/cal/test。H=0，完整源与闭环未通过。

C++17实现持有原A/b副本，数值基只选候选乘子，每次用原行和unitbox残差向外认证。普通C++7、独立读者5、原native7均通过。全部201×双号×40=16080稀疏证书及40严格有理可行点精确核验通过；21×双号×40=1680个同方向固定HPIPM对照全部status0，完整dual也精确通过，最大稀疏Interval冗余1.239351e−12。没有将数值逆或primal当证明。

但固定基不能代替支持面重优化：1680对照中128条宽化>1mm，差值P95/P99/max=5.021168/31.468982/73.761995m。matrix27的.05/.25/1s缓存分别.005991889/.008078875/.009271863m，接近原LP；同矩阵.85s却73.770438m、原LP仅.008442518m，证明只验锚点不足。它是有效但过宽的上界，不是实际物理不可行反例。固定种子/算法不再调参，失败原始记录在fixed_basis_tightness_failure.json和完整raw journal，不能用于通过5mm源门。

原cache prepare mean/P95/P99/max=.961921/2.007515/2.055146/2.075999ms（40），query 4.737982/8.344/10.862420/51.255μs（16080），无50ms超期；同进程reference整调用mean .729223ms（1680）。原整个子进程2.112323s、冷2.130528s；所有原始阶段在49044行complete_timing_samples.csv与账本。固定矩阵且与LP对照交错，不含完整源识别/像素/对齐/窗口/NMPC/采用/plant/全任务记录，非完整实时证明。

原全201密LP对照发生存储失败，保留原冻结协议/源码/53252096B部分literal日志与实际exit1。日志正文未完整落盘，依据HOME=0及进程等待状态诊断空间耗尽；只终止本批native解除互锁。失败记录绝不算PASS。新执行前冻结[修订](../reference/CONTACT_CACHED_BASIS_STORAGE_BOUNDARY.md)：16080缓存不变，reference固定50ms网格1680点，修复输出异常后的子进程终止；无物理标准/算法参数更改。实际注入ENOSPC后19.451ms内native -15/线程结束，预期wrapper断言被接收，日志中另有已记录BrokenPipe关闭异常，不影响已核退出。首次构建漏重新配置目标exit2也保留，重新配置后成功。

264成员26615944B literal实际写出/fsync/重读；源码/实际5MB紧凑输入/固定backend一起恢复到独立目录，干净编译、7+7 C++/5读者、全冷16080及1680对照、完整独立读者通过。16120非时间记录（含每个稀疏索引/权重、完整reference primal/dual/status）逐项相同；独立非时间报告和质量CSV相同。所有原/冷作业终态，不重启旧PID。后续metadata与最终凭证actual restore见[索引](CONTACT_CACHED_BASIS_SUPPORT_EVIDENCE_INDEX.json)。

实际路径、依赖、重放命令、退出码/日志、档案和外置失败literal SHA见[重放说明](../guides/CONTACT_CACHED_BASIS_SUPPORT_REPLAY.md)。仅交付支持算子数学性质和有限紧致性失败，不是窗口/实际控制/新独立测试或全仓构建验收。完整离线Goal ACTIVE，未stage/commit/push。

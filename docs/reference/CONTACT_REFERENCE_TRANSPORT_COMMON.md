# 相邻参考重表达后的共同实际执行验收

2026-10-15，实验前I/O、假设与验收合同。完整目标及所有运行禁令保持，仅离线。沿用[相邻预留理论](CONTACT_ADJACENT_RESERVATION.md)及SYSTEM14.52当前源码，不新增控制算法/参数/门限。

输入为已资格的共同约束FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY成本库、原六known-synthetic场景、每场景一次生成的600包/20端点原source、原8方法、原5m初态/actual previous和相同独立plant/owner模型。开发回归不叫未见controller测试；GT仅显式离线输入/传感器仿真/独立评价，不进入真实控制器。

本合同首轮正常三成本源码为0470862a7acb53a871fa5fc30738e7164a1301513c35f31a7bdbfb9b35e1bd8f，无CONTACT_ADJACENT_RESERVATION_TEST_CONTROL。首轮后新增原失败与作用域修正按[后续理论/I/O](CONTACT_COLD_SEED_FLOOR_SCOPE.md)及[阶段记录](../results/CONTACT_REFERENCE_TRANSPORT_COMMON_VALIDATION.md)分别验收，不能把不同源码的三组拼成最终144任务。原raw gap/39/42、KKT/动力学、误差球、物理参数、20端点/两次预算及50ms均不改。每成本完整48任务，累计144；不以原donor专项或所有权移动前中间矩阵替代。正常每任务独立创建controller/owner/plant，不能事后换input、重选失败机会或删失败样本。

输出包括全部原始执行steps/native、窗口/四态/owner/adoption、原request/actual previous、每attempt/失败诊断、完整39/42与误差/控制、source SHA、任务结果、controller/window/solver/backend/attempt及post-task export耗时样本。逐字节核各原51 baseline输出和共同3600source；完整controller周期必须包含结束调用。分清actual controller边界与未接入上游/plant/导出，mean/P95/P99/max/deadline不外推WCET。所有未触地、PRECONTACT/RECOVER/BUDGET及负约束样本保持原分类，不把接触前terminal叫着陆成功。

实际C++全矩阵后，独立重算实际采用命令/刚体状态/plant/39/42/owner边界及所有采用witness的名义轨迹/actual lower；保留完整4N与scalar-only的真实不同scope，不声称所有witness KKT/连续coverage独立证明。原四失败在新正常矩阵出现相同request时核SHA和history，正常新history若已变化则明确区别；不能以新正常轨迹代替上一轮原donor资格。每个新FAIL冻结实际输入、prefix和所有耗时，不能重跑覆盖。

相关回归为capture/period/search、原9个恢复/连续接管场景。恢复完整dataset约1.10GB；若存储要求逐既有独立GTest运行，则每项仍从相同原初态独立创建实际controller/owner，运行同一最终binary/flags，保存每项完整命令/周期和原请求；合并前核重复共同source逐字节同，保留逐进程冷启动差异及全部FAIL。不得在运行中的controller旁压缩、构建或跑其它实验。

数据封存可复用逐成员SHA一致的父完整档案，与本轮delta及完整logical manifest组成完整数据集。每逻辑成员必须实际写出/fsync/重读核SHA后才回收自身成功副本；原FAIL、原请求/历史、冻结baseline和档案保留。缓存缺失不等于实验数据缺失，按具体archive/member恢复。当前观测/长失效粗恢复/未见测试/非对齐时延与上游计时/真实采用命令到first-touch/rebound/finite-settle仍另待完整验收，GOAL ACTIVE。

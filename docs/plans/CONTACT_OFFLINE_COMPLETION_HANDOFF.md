# 完整离线链路续接 GOAL

新对话使用以下目标。实现事实以[系统总览 §14.43](../reference/SYSTEM_OVERVIEW.md#1443-保持预测冷预留共同任务)、[最新验证报告](../results/CONTACT_HELD_PREDICTION_COLD_RESERVATION_VALIDATION.md)和[证据索引](../results/CONTACT_OFFLINE_HANDOFF_EVIDENCE_INDEX.json)为准；本文件只规定待完成工作。

```text
/goal 项目：/home/j/ws_aruco_landing

总目标保持：实现“预测不确定性感知的接触可行窗口 + 接触点相对状态冲击约束终端NMPC”全链路，离线、SITL、实机分别验收。当前仅完成第一阶段：可复现代码与完整离线仿真实验数据。完整离线尚未ACHIEVED；SITL、在线接管、真实动态接触、正式采集和实机禁令保持。

先读取AGENTS.md、docs/plans/FINAL_THESIS_RESEARCH_TARGET.md、docs/reference/SYSTEM_OVERVIEW.md、docs/plans/NEXT_DEVELOPMENT_PLAN.md、docs/results/CONTACT_VALIDATED_REFINEMENT_VALIDATION.md，以及docs/results/CONTACT_HELD_PREDICTION_COLD_RESERVATION_VALIDATION.md、docs/results/CONTACT_OFFLINE_HANDOFF_EVIDENCE_INDEX.json。检查Git和实际源码，按索引核对封存、命令、日志、退出码、SHA和实际恢复凭证；不能以旧聊天或报告代替源码证据。

持续完成，不把目标缩小为候选单测或重复诊断：
1. 优先修复当前IMPACT A-PRED COMBINED tick272、1013.6s确认周期54.448765ms超时。冻结request/result/common source在build/contact_held_prediction_cold_reservation_20261015/remaining_deadline_impact；实际donor/控制历史在同RUN的IMPACT标准档案。该调用有3次真实求解，raw0数学候选不代表完整周期合格；不得用已通过的首tick271替代失败输入。
2. 处理TRACKING四个Center N1和A-ATT ROLL N6的5个原raw4，以及21个raw0后被原门拒绝的记录：18 terminal硬约束、1原始负gap、2预留下界。输入在同RUN/remaining_numerical_failures冻结且与前轮字节相同；带原actual previous/donor history验证，不以恢复退出或再次搜索称失败输入已修复。原6超时、42恢复推力增量违规及所有历史FAIL保持。
3. 闭合模拟观测→6DoF估计预测→不确定性/可信时域→一般窗口生成选择→WAIT/COMMIT/RECOVER/ABORT→NMPC→独立实际执行评价。补长视觉失效后的粗传感器恢复、重新捕获与连续控制；现有观测任务在缓存耗尽后ABORT，终端未激活。不得延长可信时域、缩小误差球或用GT填失效区间。
4. 分离开发、校准、未见独立测试数据。现有三臂144组共同实验属于已见开发回归，独立数学重放不等于未见controller测试，仿真校准不得冒充真实安全概率。补新独立controller cohort、非对齐时延、执行时间/状态残差资格，以及包含上游观测估计预测的完整耗时。
5. 将真正采用的仿真控制命令连续接至first-touch、rebound、finite-settle离线surrogate，预先固定接触时窗和残差预算；禁止事后延长Tc、投影/reset状态或注入GT终点。接触前terminal不得称着陆成功。完成共同输入/执行模型下冻结基线、三组权重与必要消融，输出完整轨迹、误差、约束、失败分类和全部耗时样本及mean/P95/P99/max/deadline。

复用已验证模块，保护其余dirty文件、已暂存高速匀速基准计划、冻结baseline和所有FAIL。本次交接的本地提交是一次明确授权；新对话除非再次明确要求，不stage/commit/push。GT仅用于传感器仿真、显式离线输入及独立评价。不放宽39/42、KKT/动力学/严格正gap、50ms、物理参数或安全门，不替换失败输入，不以长期WAIT制造PASS。

每模块先明确I/O、假设和验收，完成理论与构建文档后，再实现→实际测试→独立重放→相关回归→文档同步。保存命令、配置、环境、退出码、日志和SHA；封存后实际恢复核验，确认可恢复后才回收自身重复输出。build/和/var/tmp的大数据不在Git中，不得删除或假设已随代码提交。

每轮简报进展、测试、阻塞和下一动作，最后输出GOAL状态。只有完整离线阶段逐项验收完成才报告阶段ACHIEVED；不以编译成功、C++通过、已见域零违规或单次计时合格代替交付。
```

当前RUN为`build/contact_held_prediction_cold_reservation_20261015`，物理目录`/var/tmp/contact_held_prediction_cold_reservation_run_20261015`。六个当前档案的绝对路径、SHA、实际恢复凭证以及剩余失败入口均已列入证据索引；大档案逐文件有界恢复，最终metadata完整同时恢复。观测恢复、原统计artifact及postcapture评价器的位置，按系统总览和下一步计划定位；不得将独立构造轨迹的评价器测试称为控制闭环已交付。

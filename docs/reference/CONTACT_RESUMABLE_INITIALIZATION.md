# 原因果森林的可续初始化合同

2026-10-24，5b1d61b之后、代码之前。原因果193有290次后端且完整初始化超过2s；仅日志/冷支持核不能解决源门。本模块先移除初始化“必须在一个观测周期做完整棵树”的阻塞，不改原任何节点算法/顺序/P/噪声/频率/先验/查询/停止门，不重启K6、均值或冷670配置。

初始化输入是构造时已接纳的因果历史快照S=(axis,generation,latest_observed,history)。原solve_axis的DFS工作栈、bounds、retained、best/chosen和计数变为Builder私有拥有状态。step最多处理一个原完整节点，或一次最终summary/nominal；不在节点内部截断LP，不换配置、不跳失败、不预知后续观测。所有原有phase、系数支持、分裂/排除、18次保留叶支持、名义拟合及向外认证保持逐位顺序。result在终态前禁止消费；异常锁存失败，不能重复step重跑失败节点。

Axis可显式defer初始化，默认仍阻塞直至相同结果。Builder callback仍按原顺序构建持久叶/prime22槽。树完成后逐叶执行原初始化contract，每step至多一个叶；原summary/initialized事件顺序保持。initialized=false时predict必须H0/NOT_INITIALIZED，append拒绝且不改历史；初始化期间新观测只由上层有界队列保存，不能把旧快照点/旧P当当前资格。最后完成的是snapshot初始化，不是当前预测源ready，所有RHS/追加/严格见证仍须按最新观测重新核验。

公开step本身不声称硬抢占或WCET。开发驱动原194观测按真实20Hz单调墙钟交付，从100帧原快照开始轮流执行全部六轴，保持原轴/节点顺序。每周期软工作预算35ms，绝不在35ms后开启新step；当前step可结束。所有快照构造、步骤、回调证据编码/实际输出、输入编码/传输/解析及父接收均保留。C/Python统一CLOCK_MONOTONIC，source_slice_latency=父完整frame接收−发送开始，保留每个起始/接收/发布时刻与全部超时。节点不可抢占造成超50ms即FAIL，不删慢帧/重试/调软预算。

必要开发门（只初始化原语）：新旧单元/异常、默认194全部物理与请求/版本/失败非计算字段逐字面一致，原完整数学读者通过；新可续run所有初始化事件与同一100快照的旧事件逐值同一，只原冻结计算耗时字段可异，不能屏蔽物理时间/版本/H。原544节点/275叶/1088 phase与全部prime/contract原义务完整；原194输入SHA保持。可续run在193及之前完成六轴snapshot初始化；所有194次观测发送/接收/发布有序、输入到完整frame接收≤50ms，初始化及全部慢样本保留。任何数学/身份/次数/50ms或193完成门FAIL停止该固定35ms调度，不调预算/顺序或接更大源/caltest。全parent含startup、paced输入等待、编码/输出/fsync/退出另报，不与sum active步骤或单LP耗时混用。

独立读者不运行solver：逐原物理字段/完整有序事件及真实CLOCK_MONOTONIC时钟核验；数学继承同快照完整原读者，只对完整字面一致事件成立，未继承未来版本/当前严格点。异常覆盖未完成result/predict/append、step完成幂等、callback失败锁存、非法时钟/非有限输入/销毁，不发布半初始化对象。

本模块没有实现积压观测追平、当前全P再认证、全5500/连续窗口或完整50ms预测源。开发帧始终H0、snapshot_stale且无可采用命令；不能把等待分步称降落成功，也不能仅凭本门通过扩大cal/test/controller。下一联合事务必须把真实积压观测/当前版本/全部支持/包络/必要输出计费并改善原193连续窗及采用后Tc100/当前可达。原约5m/30s/5mm/Tc100/39或42/NMPC门、GT只传感器/评价和全部旧FAIL/离线禁令保持。

驱动编码前时钟补充：观测物理格(id×50ms)映射到同一CLOCK_MONOTONIC起点，scheduled_ns是观测到达周期，send_start_ns单独记录发布/编码起点。实际50ms门同时核父完整frame接收−scheduled_ns及−send_start_ns；不能以发送时钟重置忽略feeder延迟。native_completed只是最终frame编码前工作结束，父完整frame接收才涵盖最终编码/flush/传输。全部paced等待计入完整parent；这仍只是snapshot初始化阶段，不是当前预测源/控制链资格。

完整frame父接收端另外保留raw_receive_ns；门使用received_complete_ns，取原完整frame写入日志并JSON解码之后，故不免费略去父端帧解码。raw fsync/进程退出计入full_parent，clock/report元数据回执自身写入在测量之后单列。

地址生命周期补充（真实运行前）：Axis的可续回调捕获this，因此对象禁止copy/move，仅移动其unique_ptr。已搜索全部调用者，现有stack/unique_ptr用法不变；类型trait用例先证实旧隐式move会允许错误迁移，再显式删除移动操作。Builder本身同样不可复制/移动。

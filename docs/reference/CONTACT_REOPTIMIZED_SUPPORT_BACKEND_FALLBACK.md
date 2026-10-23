# 固定对偶重优化与已认证后端的数值回退

2026-10-19，回退实现前。最大违反规则保留原100预算/1e−9容差后，16080稀疏证书全精确通过、15115数值收敛/965数值停止、无预算停止、最多41替换；1680对照仍66条>1μm，最差13.872541mm，全部66条均数值停止。不是噪声/物理不可行，也不需要继续搜索定价、种子或放宽门。原初始/最大违反的源码、实际binary、原始输出/成本/独立数学/失败与协议全部保留。

最小补全是在数值停止（NUMERICAL/CYCLE/BUDGET）后，只调用已交付native_support::solve(problem,q,false)一次。仍用同一原Au≤b/unitbox、同一固定HPIPM ROBUST/100次/四1e−9容差与向外完整dual残差证书，不改profile/缩尺度/挑阈值，不按参考值或GT决定回退。不另启多次求解/参数试探。ZERO/NUMERIC_OPTIMUM不调后端。数值停止状态保留，回退attempt/status/iterations/valid/完整primal/dual及所有耗时显式输出，不冒称迭代收敛。

支持输出必须区分原稀疏证书和最终选择。稀疏Bound的size≤7不可截断dense后端dual。新增最终bound与used_backend标记，保留完整native Result：若后端status0且valid，最终值=min(稀疏界,后端向外界)，否则仍为原稀疏界；绝不消费NaN/无效后端，不把failure当空集。任一候选都是同一集合的支持上界，取最小有效上界仍有效。独立读者分别用原A/b核所有16k稀疏证书、每个有效后端完整dual及最终选择；参考1680仍复用原完整数学值。任何有限门未过仍FAIL，不新增solverprofile/预算/定价候选。

固定物理/数据/全部16080方向不变，质量有限门仍≤1μm。额外普通测试核空集合时后端失效保留原有效稀疏证书，完整development覆盖有效后端路径。需记录回退原始完整duals、所有原LP阶段和调用总成本；耗时不是只报成功快速路径。完整源/相对状态/执行/可信域/连续窗口与50ms闭环仍待验收，H0。

记录方式只作存储修复：固定已知输入/输出用subprocess.communicate内存管道，child结束后写压缩数据，避免磁盘错误留下stdin/child互锁。raw_storage目录可为显式外置链接，写出/fsync后建立原RUN/native_raw.jsonl.xz相对链接；实际位置/SHA纳入索引，literal归档dereference收齐，不隐含丢弃任何失败或原输入。冷重放使用恢复目录自身raw_storage，不依赖原缓存/外置文件。

# 冻结终端约束一致性与原门拒绝修复合同

2026-10-15，编码前I/O、假设及验收。当前只读诊断，不预设第27行差异来自容差、生成模型、下界或缓存；完整离线GOAL保持，不放宽任一原门，不替换原失败输入/actual previous/donor，不使用失败iterate作初值。

输入：前轮封存的原121 TRACKING请求、有序实际输出中20个raw0拒绝、各次真实submitted_runtime_parameters、原实际终端z/control memory、原39/42 lower及原生成库/源码。GT不新增，仍为明确known offline用途。

先分别评价：独立Python物理42行、实际已加载生成库h_e_fun42行、运行时lh/uh及其mask、acados缓存/最终状态；比较必须使用同一个z_N、terminal memory、p_N与variant flags。参数布局固定deck19+physical33+flags2，不能取固定数组最后一槽替代active N。输出逐行差异、缓存残差与输入/库SHA，只用于诊断，不能成为candidate/命令。

判定：若生成值与物理一致，继续核实际提交bound及缓存来源；若值不同，先复现实际生成函数与canonical源的差异，再修共享根因。任何修复前先以原失败请求形成实际FAIL；模型/数学变更须补完整推导、适用范围及构建方法后才编码。只修改被证明的根因，不事先选择调容差、删除约束、换库或再次搜索。

最小修复验收：原20请求/actual previous与有序历史不变，通过原KKT/动力学/39/42/严格正gap/coverage/50ms；若确有物理必要排除须独立证明，不能将inner矛盾当原物理不可行。保留全部before FAIL。再重放原121、原N1/276及N6必要排除、原IMPACT确认周期、相关回归和完整三目标共同矩阵；单项不能代替全链路/未见controller或着陆。

构建：沿用C++17/GCC11、原acados v0.4.0 commit43354449192aa51557abda37d1bc17d907077354、原三目标库、Python/NumPy。只读生成函数探针使用标准ctypes，先从生成C声明核casadi_int/输入输出/work维度；不得凭经验猜ABI，不重新codegen或改物理。独立比较复用现有Python几何，不调用被测solver。后续C++测试复用frozen-history Release入口，使用新空构建/输出目录；完整argv/env/退出码/日志/SHA专属RUN保存，理论→实现→实际→独立→回归→文档同步→持久封存并实际恢复。当前空间紧张，优先回收已持久封存且实际恢复验证的自身副本；原输入、baseline和FAIL字节保护，不动旧档案。

## 实际判定

原20项的差异来自已明示的inner约束消融：原TRACKING terminal24..41为常数1，cache与生成约束一致；物理外42拒绝正确。没有证明生成/缓存bug，故不修改旧实验。独立新增共同约束成本对照见TERMINAL_COMMON_CONSTRAINT_OBJECTIVES及其验证报告，旧FAIL继续保持。

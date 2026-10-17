# 原N9/N8跨步slew必要捕获验收

2026-10-15，HEAD 80afcbc47f4ecd9c800cdb5285de90874e32ef41及既存dirty。完整离线GOAL ACTIVE，未触地；所有SITL/在线/真实动态接触/正式采集/实机禁令保持。

## 原失败与根因

共享HPIPM修复后的原NoAtt ROLL N9/N8各两次cold raw4，第一SQP线性子问题HPIPM min-step；raw不能证明原物理不可行。先保留全部原失败，追加必须必要排除的验收断言，在旧core实际完整121队列复现退出码8。已有逐步必要LP丢弃跨步推力slew，允许过早减推力后过快增推力，不能充分收紧末速度和位置的同时捕获要求。

新界保留原每步3N/步slew，以末速度非负乘子形成位置对偶；正负推力系数按已有差分不等式配对，剩余用原box界。只计算有效必要上界，不解新QP，不产生控制初值，不修改候选或执行门。原scaled幅值/增量及memory容差显式外扩；推导/I/O/适用域和数值预算见[理论](../reference/CONTACT_SLEW_COUPLED_CAPTURE.md)。只修改共享screen_vertical、必要注释/实际输入导出及独立读者，无新配置或依赖。

## 原输入实际验收

共同约束cost-only TRACKING库/原121顺序/request/actual previous保持，实际有序history自然执行。117 Bound、4 NecessaryUnreachable、0数值/coverage失败。N9/N8在原有序位置分别以16.816641826mm/80.802070103mm必要正分离，0backend/0witness/0命令/0plant；N7/N6加强为128.688846365mm/164.460099911mm。必要排除不是可行轨迹、控制采用或着陆成功。

全121完整candidate API mean/P95/P99/max=9.797249/21.311859/22.965063/24.204385ms，0个>50ms；N9/N8完整调用.252939/.091619ms。这不是含上游的完整周期或WCET。全部原117 witness的candidate、initial、最终primal/dual、提交lower、初始化/重置来源与前轮持久档案逐项完全相同（计时不作逐位同一比较）。原旧inner消融20项full42拒绝保持，不覆盖或改称PASS；新共同约束原20输入17 Bound/3必要排除，另原N6必要排除。

## 独立证明及回归

70位Decimal由原请求/actual previous和实际guard准备的误差球重建65个适用界、全部121行；对偶系数非负组合逐项核验，243个两推力有理数精确顶点比较通过，未调用被测solver。最终四项分离与原ordered evaluation逐位相同。首版直接数学探针使用手工.0001末态球，仍为独立诊断而不冒充实际guard输入；最终新增guard输入导出和独立验证，保留所有早先探针版本。

117条完整轨迹/39/42/strict gap/lower/13200 coverage cells独立重放通过，最大误差1.2529667077097392e-10；18个完整4N谱事件最大误差2.842170943040401e-14，另756成功标量事件。原无donor/原previous及17个新共同约束正例不由fresh cold替换。

9 targets/201 GTest通过，3 Python最终通过，另原四排除+球单调2 GTest和实际guard导出1 GTest通过。首轮CTest退出8仅因独立读者仍按旧较松上界断言；已同步current reader至新对偶并仅重跑该Python通过，原FAIL保留。旧stagewise专用CLI保留旧数学/旧档案口径；当前数据用test_coupled_reference.py，不把它们混用。首次NumPy int64诊断JSON序列化失败、旧reader失败均保留。

当前源码另复核原IMPACT完整确认任务：600源/120600点从旧持久档案实际恢复后字节相同，原tick272 request含actual previous字节同。tick272完整周期22.619018ms，297周期mean/P95/P99/max=.666295/3.876831/12.219910/47.581085ms，0miss。18 terminal/5 recovery实际消费、3079小步独立重放、恢复路径违规0，正常native10个负样本保持。止于RECOVERED_NO_TOUCHDOWN；未测反弹/驻留，不含上游/plant/任务后导出，不外推完整144矩阵。

## 封存、复现与剩余目标

RUN build/contact_slew_coupled_capture_20261015。原断言失败、当前121、相关回归、原IMPACT任务、最终guard输入/二进制分别封存，最终metadata含源码/完整argv/env/cwd、退出码/log/SHA及恢复索引。持久HOME档案逐SHA核验后实际逐成员写出/fsync/重读，相关回归与mission的大成员在RAM有界恢复，明确区分持久档案与临时恢复落点，不称全数据同时恢复。

相关档案本身完整/fsync成功；首次HOME恢复空间不足，进程工具返回120，stdout及exit JSON均未能写入。该空原件和现场保持；8,798,208字节部分成员已与持久档案成员前缀逐SHA一致并从完整档案实际恢复核SHA，才回收自身重复占用，另有完整独立恢复凭证。没有补造丢失异常日志。自身旧成功导出与相同编译缓存仅在持久档案/先前实际恢复及当前SHA核验后去重；原数据、FAIL、baseline、dirty、sole staged计划不变，未stage/commit/push。

详细archive/member、SHA、恢复落点/回收映射见[当前索引](CONTACT_SLEW_COUPLED_CAPTURE_EVIDENCE_INDEX.json)及[构建](../guides/CONTACT_SLEW_COUPLED_CAPTURE_BUILD.md)。当前冻结输入问题已逐项定位/修复或必要排除；当前共同输入/执行模型下三组成本完整144矩阵、必要消融、长视觉失效粗传感器恢复/连续续接、未见controller、非对齐时延/含上游全耗时及实际采用命令first-touch/rebound/finite-settle仍未完成。仿真校准非真实安全概率，GT边界与运行禁令保持，完整离线未ACHIEVED。

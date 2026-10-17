# 冻结正定QP互补循环与原N10有序修复验收

## 范围与结论

2026-10-15，基于HEAD 80afcbc47f4ecd9c800cdb5285de90874e32ef41的既有dirty工作树。完整目标仍ACTIVE。仅离线；SITL、在线接管、真实动态接触、正式采集、实机禁令不变。

本模块在原共同约束cost-only TRACKING/NoAtt ROLL有序121请求上，将N10 tick276 attempt0原929.915134/1031.066421ms、raw2，修为Bound/raw0，完整API 10.414933ms。原116 Bound全保留，新计117 Bound、N9/N8两项raw4、N6/N7两项独立必要排除。未以原inner消融20项raw0的外门拒绝作数值bug；旧FAIL仍是正确负对照。新共同约束donor由原协议自然形成，不能称其数值与旧inner模型donor逐位相同。

## 根因、最小改动与边界

先用原已封存binary执行全部原121顺序，仅在真实N10失败返回后只读捕获实际full/partial-condensed QP、真实选项、输出、统计。包装器只调用原solver一次，原始status不改；采集计时不作deadline验收。m均0，40维切空间H最小特征值.005613749174347，条件数约13794；full/condensed H映射最大差8.9e-15。原QP stationarity约3.4e-13、互补.06863619332691528，独立正定QP求解和KKT说明该QP数值可行，不是物理不可行证明。workspace残差未填零值不作PASS证据。

修正后的冻结QP精确数学重建逐数组核H/g/DCt/BAbt/b/d/m/mask。原cond_pred_corr=1仍100次status1/互补.06863619332691528；仅cond_pred_corr=0以8次status0/互补9.091329e-11，独立投影stationarity2.02e-15、动力学1.39e-17。plain/split隔离比较未采用。pinned HPIPM条件predictor-corrector在该冻结QP切换centering-only方向导致循环；不声称普通Mehrotra全域收敛。

生产改动仅共享configure_problem通过固定版本typed HPIPM接口将该选项置0，并在每次attempt读回实际值、同步JSON和必要回归断言。不新增搜索/重试/种子，不将独立QP解或失败iterate喂controller；原初值、actual previous、39/42/严格gap、KKT/动力学、误差球、物理/成本、100次上限和50ms门不改。所有prior成功与两次完整原队列attempt实际选项均为0。原generated manifest默认值与运行时选项分列。

首版冻结QP重建工具把梯度/动态常数转置写反，独立KKT发现后撤回其资格，首版源码/二进制/FAIL和纠正记录保留。最终资格只用checked_frozen_qp_*与independent_qp_audit_v4。最终NLP审计首版未扣同请求refine实际正lower，产生工具FAIL；保留该版本，v2计入真实constraint_lower_bounds后通过，不放宽门限。

## 原有序输入实际验收与独立重放

两次串行Release真实执行均无LD_PRELOAD采集器。第二次仅补N10完整4N曲率矩阵导出，core/模型库未变，不算新的未见数据，不择快计时。

| 数据 | mean / P95 / P99 / max (ms) | >50ms | N10完整API (ms) |
|---|---|---:|---:|
| 首次原121完整顺序 |10.098205 /21.883892 /23.180123 /24.735391|0|10.414933|
| 同队列完整矩阵保留重放 |9.944526 /21.430862 /22.848358 /23.418443|0|10.272180|

N10使用原既有nominal+validated same-request refine两backend，4+3 SQP、33+24 QP，raw0，KKT 9.311136899122969e-11。独立轨迹/严格gap/lower/coverage13200 cells，最大误差1.2529667077097392e-10；22次完整4N矩阵事件最大误差2.842170943040401e-14，另756次成功标量事件。全部121原请求字节一致，N6/N7必要排除保留。独立零求解NLP KKT由实际最终z/u/pi/lam/runtime p、symbolic成本/约束/动态Jacobian和每次实际lower计算：nominal stationarity5.50e-14/comp4.60e-13，refine1.84e-12/9.31e-11；含初始14状态/control-memory双边约束dual，不凭backend cache代替独立证明。

## 相关回归与完整任务

首次12项相关CTest中，10项通过，ContactTerminalCandidate的3用例遇到临时存储写满、证据导出iostream异常；依赖Python未运行。原日志/退出码8/中间文件完整封存并实际有界恢复。在保留原目录/FAIL后，新目录candidate_retry_actual的23用例与独立Python通过；结合原已通过项，共9 targets/201 GTest、3 Python通过，原退出码8不覆盖。这里只重跑受影响项，不反复择快。

本批候选API耗时不包含上游观测、估计、预测，也不等同完整controller周期。未完成新三目标完整144共同矩阵、独立未见controller cohort、非对齐时延、视觉长失效粗传感器恢复与连续续接、实际采用命令的first-touch/rebound/finite-settle闭环。接触前terminal不称着陆成功。仿真校准不是真实安全概率。

## 复现、封存与保护

I/O/假设/验收和数学/构建合同见../reference/CONTACT_QP_COMPLEMENTARITY.md。RUN为build/contact_qp_complementarity_20261015，原数据/配置/源码快照、命令/env、退出码、日志、SHA、恢复凭证由CONTACT_QP_COMPLEMENTARITY_EVIDENCE_INDEX.json逐项索引。采集、首次验收、完整矩阵重放、相关回归分别封存；大数据逐成员实际写盘/fsync/重读核SHA，不能称全数据同时恢复。回收仅自身已验证档案的相同成功导出/历史编译缓存，所有原输入、FAIL、冻结baseline和原dirty/sole staged计划受保护。未stage/commit/push。

## 原IMPACT完整确认任务复核

共享数值策略下新空Release构建，单项原A-PRED COMBINED完整任务实际通过。原600源文件/120600点从前轮持久aabcda…runtime逐成员实际恢复、fsync/重读SHA后与新数据逐字节一致；原tick272 request含actual previous仍逐字节同，完整有序history自然执行，一次backend raw0、实际cond_pred_corr=0。最初尝试直接读取前轮RAM活目录时发现文件此前已归档，改从原持久档案核验，未替换输入。

297完整CONTROL_PERIOD mean/P95/P99/max=0.694107/3.715950/12.557072/49.022466ms，0miss；原tick272完整周期54.448765→22.961482ms（前轮22.825613ms归前轮源码/实测）。21 window/20 solver/20 backend样本分别完整保留，其mean/P95/P99/max由独立trace读者输出，不以candidate API充当完整周期。一次任务范围不等于完整144矩阵、WCET或含上游全链路。

18 terminal命令、5 recovery实际采用，3079连续小步独立重放，恢复路径违规0，正常native原10个负样本保持；止于RECOVERED_NO_TOUCHDOWN、最小实际足gap约2.630mm，没有触地/反弹/驻留成功。独立plant最大误差2.08e-15，metrics4.55e-13。

最终runtime 18,738,340字节、SHA1029b3e25666e09a1ee11ef89b9effe03dc8c9aa9d0c780857a7555a0cdab8db，2984 regular/713 symlinks逐成员实际恢复；原只读采集、首次未观察验收、矩阵重放及首轮含ENOSPC回归的四个先行档案分别保留完整版本。当前77对象/799依赖/11库SHA另记。最终metadata/源码快照与Git保护核对见索引；不宣称原低层22、整包33/571/604或新三臂144全部重跑。

# 共同约束三组成本完整离线任务验证

2026-10-15。HEAD保持80afcbc47f4ecd9c800cdb5285de90874e32ef41；不stage/commit/push。**GOAL ACTIVE，完整离线未ACHIEVED，未触地。** 用户已确认“共同约束三组权重＋保留旧消融”，旧inner约束消融及全部历史FAIL不覆盖。

## 协议与实际数据

沿[理论/I/O](../reference/CONTACT_COMMON_WEIGHT_MATRIX.md)和[隔离构建/恢复指南](../guides/CONTACT_COMMON_WEIGHT_MATRIX_BUILD.md)，FULL/TRACKING_ONLY/IMPACT_CAPTURE_ONLY使用相同path39/terminal42和原四variant映射，仅既有成本分量变化。绑定实际库SHA及原72点preflight；原6场景×8方法×3组=144实际任务，3600共同源/723600点三组逐字节一致，每组51份冻结baseline实际输出逐字节同原。输入是显式known-synthetic离线域，未变成观测控制或未见controller测试。

共529996实际小步、1325次终端命令采用、1479份实际solver请求；全部轨迹、实际previous、有序请求/搜索/owner记录、初末primal/dual、参数/lower、原残差和耗时已导出。metrics_all_144.csv汇总144任务误差/足端速度/姿态率/冲击proxy/约束/状态/耗时；timing_samples_all_144.csv及三份*_period_samples.json保存全部period/window/solver/backend/每attempt原样本。所有原始物理轨迹与候选在各臂持久runtime档案，索引见[最终证据](CONTACT_COMMON_WEIGHT_MATRIX_EVIDENCE_INDEX.json)。

| 权重组 | 实际步 | 终端采用 | 完整周期 | mean / P95 / P99 / max（ms） | >50ms |
|---|---:|---:|---:|---|---:|
| FULL | 176646 | 443 | 17052 | 0.299931 / 0.194974 / 9.048557 / 33.235533 | 0 |
| TRACKING_ONLY | 176594 | 432 | 17047 | 0.282436 / 0.196854 / 9.490210 / 24.854847 | 0 |
| IMPACT_CAPTURE_ONLY | 176756 | 450 | 17063 | 0.308150 / 0.196457 / 7.922652 / 45.866353 | 0 |

合计51162周期：mean/P95/P99/max=0.296842/0.196033/8.734829/45.866353ms，0miss。周期覆盖controller入口至唯一采用/拒绝出口，仍不含上游模拟观测/估计预测、独立plant或末尾导出，不是WCET证书。三组各只实际运行一次完整矩阵，没有从重复运行择快。

## 原门失败与物理分类

| 权重组 | 任务 | tick | N | raw | 原拒绝原因 |
|---|---|---:|---:|---:|---|
| FULL | method_6_scene_3 | 289 | 2 | 4 | actual solve rejected: acados returned non-success status; no infeasibility claim is inferred from raw status |
| FULL | method_6_scene_4 | 286 | 5 | 0 | actual solve rejected: candidate contains raw negative support gap |
| TRACKING_ONLY | method_6_scene_3 | 289 | 2 | 4 | actual solve rejected: acados returned non-success status; no infeasibility claim is inferred from raw status |
| TRACKING_ONLY | method_6_scene_4 | 275 | 16 | 0 | actual solve rejected: candidate contains raw negative support gap |

四项原始请求已分别冻结到RUN/frozen_failures_*；*_failures_and_exclusions.json给出完整request/result SHA、真实previous、有序原请求前缀和owner/search历史成员。它们仍是FAIL，不能用恢复退出、首请求通过、再次搜索或另一权重结果替代。1479最终诊断中1477 raw0、2 raw4；所有2511 attempt含7个raw4，含IMPACT成功前的一次早期失败，均完整保留。

任务结束分类为47 PRECONTACT_MODEL_LIMIT、73 RECOVERED_NO_TOUCHDOWN、24 BUDGET_EXPIRED。47次未采用的边界trial不计触地。529996实际步中149670个原生接近/冻结baseline路径负样本保持；实际TERMINAL的14142步在原独立预算下及原始符号上均无path负值。恢复3718步在原独立1e-8数值比较预算下违规0，但仍保存20个最小-2.220446049250313e-16的原始负浮点余量，不裁剪、不改原门。所有实际采用步的足端gap均正；不计算着陆成功率、false-safe率或真实安全概率。

## 导出、原优先输入与独立资格

默认OFF的test-only COMPACT_SUCCESS_EXPORT仅在任务退出后裁剪已显式Bound且raw0成功副本的重复cached/曲率大矩阵。失败任务、外门拒绝、任一早期非零attempt、首trace及指定原tick均完整保留；initial/final轨迹、dual、参数、lower、统计和控制不裁剪。pending/receipt的保守false资格只禁止裁剪，不能据此分类控制失败；失败分类取实际PLAN/SEARCH/owner。

首次dense对照tick271采用50.335110ms、完整周期50.628258ms失败，原文件/二进制保留。根因范围内移除测试器采用前对已独占诊断的额外复制，转移所有权后，完整/compact对照600源、38份请求与所有非计时字段、实际steps/native均同；dense完整周期max49.127028ms、compact47.483517ms。此余量仍窄，不能外推硬实时保证。该修改不写solver/witness/输入/plant。

本次IMPACT原tick272实际request SHA为2fe74504d01f38a1c35889dc42ec52372199c640356e630630cd3fc3aa39c4b1，直接读取原失败文件逐字节核同；当前完整周期24.083808ms（原54.448765ms）。从前轮持久档案实际写出/fsync/重读603成员，600源、完整steps/native及该请求与当前完整任务完全同一。297周期0miss，仍为接触前恢复结果。

三组独立执行重放覆盖2170800源点读取、529996步、真实命令/误差/39/42/native/owner/全部周期。额外独立重算1325 adopted witness的12668名义控制节点、增广RK4及真实lower39/42：最大闭合差1.6020099136149213e-10；所有2511真实attempt读回cond_pred_corr=0。默认无显式lower按源码每次清零，不继承旧lower；保持既有1e-8独立比较预算。名义节点检查不等于所有witness KKT或鲁棒连续单元独立证明。

394个保留的完整4N导出事件独立重建，最大矩阵差1.1368683772161603e-13；15643个精简成功事件只检查保留的谱/rho等标量。数量包含重复witness导出，不冒充不同实际callback数量。原完整失败矩阵和既有资格档案都保留。

## 相关回归、存储与失败证据

当前capture2＋period3＋search3＋恢复9个C++测试及对应独立读者通过。恢复五场景各两Tc及四故障用同二进制在新目录实际执行：29326步、85 dispatch/receipt、247 terminal、13 recovery ack、2827周期0miss，最大36.834649ms，恢复与Tc违规0；仍为显式known域、50ms对齐延迟。独立读者新增默认false的从首次搜索即bounded协议，必须绑定实际CMakeCache=ON；旧默认及其原断言保持，错cache实际拒绝。

首次恢复9场景因RAM写满为6/9、CTest8；原零/部分文件在failed_recommit_v2档案全部4611成员实际恢复核验后才回收RAM副本。新旧1800源和436份已完成请求逐字节同；6份完整执行的steps/native同，scene2未flush的流为新完整文件精确字节前缀。原截断archive、退出120空log、0字节工具、8192字节部分文档、错误SHA/读者假设等工具FAIL均保留，修正说明单独保存，不伪造原异常日志。

隔离Release包重建完成，33个GTest目标/571 cases与colcon汇总604 tests均0错误/失败/跳过；只执行aruco_precision_landing_cpp的C++ _test$，未重跑其它workspace包或全部Python CTest。所有配置/命令/env/cwd、退出码和日志及actual binary/object/dependency/library SHA都入索引。末尾导出不计作控制周期，数据完整性PASS不等于任务控制成功。

持久运行档案逐成员真实写出/fsync/重读SHA后，才回收自身已核成功导出、大steps及派生缓存副本；全部FAIL保留在持久完整快照。三臂源硬链接去重发生在三组实际运行和资格结束后，仅内容相同的不可修改输入，路径/SHA不变。所有完整轨迹与原候选可依payload manifest从独立档案恢复；RAM不能作唯一证据。恢复顺序/库与旧缓存映射见最终索引，metadata/source与自身seal/index日志分开保存以免循环hash。

该交付仅完成当前共同权重开发矩阵及相关离线回归；完整目标仍ACTIVE。未验收项目与新四原失败的修复顺序统一见[NEXT §10](../plans/NEXT_DEVELOPMENT_PLAN.md#10-当前授权下一任务)。SITL、在线接管、真实动态接触、正式采集与实机禁令、GT边界保持。

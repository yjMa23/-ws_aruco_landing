# 保持预测冷预留：完整共同执行离线验证

2026-10-15。GOAL ACTIVE，完整离线阶段未ACHIEVED。当前结果为已见开发回归域的接触前模型捕获与恢复，actual_touchdown=false、landing_success_rate=null、real_H_s=0、runtime=false。三臂144组实际执行及动力学/约束和调度独立重放完成；完整周期仍有1次超过50ms，5个raw非零最终诊断保持。没有将接触前terminal采用称为着陆成功。

## 原问题、I/O与修改范围

原[有限调度共同实验](CONTACT_BOUNDED_COMMON_SEARCH_VALIDATION.md)的IMPACT A-PRED ROLL/COMBINED首N20在单端点内真实求解3次，留下2个完整周期超时。首次只扩原cold-gap公式到保持预测导致新HEAVE/COMBINED raw4；独立证明所构造terminal双边gap区间为空，原before实际有合格witness，不能据此判原物理不可行。仅path试验仍使ROLL候选56.7107ms失败；按mean法向平移选择terminal后又引入TRACKING HEAVE回归。全部版本、输入、实际迭代、初值、源码和FAIL保留。

当前规则仅在显式离线flag中复用原helper：以原held法向计算mean平移M、原球/caps计算每脚D。Center沿原式；保持预测M≤D沿原式，M>D且有超过声明误差球的mean角速度时仅path，否则该脚初始lower为0。全零时使用原solve入口，保持原冷初始化/制动重试语义。helper校验新用到的角速度及误差。规则不读取场景标签、GT、旧成功轨迹或失败末态，无新阈值。它只选择非certifying首次初值，不是误差界或可行证书；同请求后续lower仍非减。

原raw/KKT/动力学/严格正gap、39/42硬约束、连续coverage、50ms、33物理及误差球均不改。Full/NoAtt/offset1/未预留显式seed仍拒绝且不调用backend。默认flag关闭，common只把原显式method5选择扩至method6；20端点、两次软尝试、WAIT/COMMIT/RECOVER/ABORT与owner不改。详见[合同](../reference/CONTACT_HELD_PREDICTION_COLD_RESERVATION.md)、[复现](../guides/CONTACT_HELD_PREDICTION_COLD_RESERVATION_BUILD.md)。

## 实际候选试验及独立重放

五场景×Center/A-PRED/NoAtt的15个原首请求，三种原生成目标库分离空Release构建；输入逐SHA恢复且请求字节一致。最终三库45请求独立重放，A-PRED 15/15 Bound；TRACKING原两个NoAtt硬约束拒绝仍保留。独立重建seed误差0，最大候选/coverage参考误差1.3381751e−11。每组16个实际GTest包括无backend负例。下表Bound为真实完整原门后的状态，候选最大耗时不是完整控制周期：

| 试验 | 全部Bound | A-PRED Bound | A-PRED最大候选ms |
|---|---:|---:|---:|
| before_export_impact | 15/15 | 5/5 | 51.392361 |
| after_impact | 13/15 | 3/5 | 33.404955 |
| path_seed_impact | 15/15 | 5/5 | 56.710706 |
| normal_motion_impact | 15/15 | 5/5 | 46.980675 |
| normal_motion_full | 15/15 | 5/5 | 31.664447 |
| normal_motion_tracking_only | 12/15 | 4/5 | 26.221898 |
| translation_fallback_v2_tracking_only | 13/15 | 5/5 | 24.661995 |
| translation_fallback_v2_impact | 15/15 | 5/5 | 45.571331 |
| translation_fallback_v2_full | 15/15 | 5/5 | 32.235289 |

最终IMPACT两个原首请求候选31.802998/45.571331ms、1/2次真实求解，原为3/3次；验收继续以完整共同周期为准。本轮唯一完整周期超时在IMPACT A-PRED COMBINED tick272、1013.6s的下一确认调用：54.448765ms；原首tick271已通过，不能因此称整个确认路径修复。该新失败request/result及对应common source按档案SHA另存remaining_deadline_impact，实际donor/完整执行历史仍在原标准档案。首次before wrapper在编译期间被编辑、缺字段导致独立reader失败，其精确源码关联不采用；另用固定export源码从新空build实际before_export及独立重放通过。数组API误用的编译FAIL与相关构建列表误把CTest名当目标的命令FAIL均保存，修正未更改实验输入、控制算法或门限。

## 共同输入、执行和失败

三种权重各48实际任务、共529777执行步，terminal采用1289、恢复采用391、恢复步3775、恢复路径违规0。正常native的149670个原负样本保留。独立重放检查实际输入、命令采用/真正消耗、RK4连续状态、四脚几何、误差及原约束；调度读者另检查20端点、两次预算、轮转、pending/锁定Tc和自然过期。

3600源文件/723600点跨三臂字节一致、75首请求字节同原；每臂51份冻结baseline实际输出字节同原。三种实际链接库各54生成文件不变。结果分布：{"PRECONTACT_MODEL_LIMIT": 45, "RECOVERED_NO_TOUCHDOWN": 74, "BUDGET_EXPIRED": 24, "COMPLETE_API_DEADLINE_REJECTED": 1}。所有完整轨迹、诊断/失败迭代、约束、命令边界、全部端点及耗时保存在三标准档案；RUN的metrics_all_144.csv、complete_period_samples.csv、planning_solver_backend_samples.csv、opportunity_accounting_all.csv为汇总，未试端点可行性保持未知，不计算missed/false-safe率。

full：{}
tracking_only：{"reserved solve rejected: acados returned non-success status; no infeasibility claim is inferred from raw status": 4, "reserved solve rejected: candidate contains raw negative support gap": 1, "actual solve rejected: candidate terminal margin violates scaled hard constraint": 18, "necessary vertical capture reachability excluded": 5, "actual solve rejected: acados returned non-success status; no infeasibility claim is inferred from raw status": 1, "reserved solve rejected: candidate violates reserved constraint lower bounds": 2}
impact_capture_only：{}

5个raw非零原失败输入另存remaining_numerical_failures并核SHA与前轮一致。raw0但被原硬约束/负gap/预留下界拒绝的记录仍是失败，不以raw0当物理PASS，也不把raw4称不可行。全部原6超时、42恢复推力增量违规及后续历史FAIL保持；本轮结果不覆盖历史测量。

## 完整耗时

完整周期51142个，mean/P95/P99/max=0.318697/0.196901/9.843579/54.448765ms，1 miss。包含原controller边界的结束调用/owner检查；不含上游观测估计预测生成、plant计算、末尾大轨迹序列化和文件写入，不是WCET或实机保证。计时实际执行时没有并行编译/压缩/其它实验；后续独立数学重放可与纯回归检查并行，不改变已记录计时。

| 权重 | 周期数 | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|---:|
| full | 17059 | 0.331552 | 0.196844 | 10.560766 | 32.306410 | 0 |
| tracking_only | 17044 | 0.313591 | 0.200555 | 10.589695 | 29.513289 | 0 |
| impact_capture_only | 17039 | 0.310935 | 0.190639 | 7.728384 | 54.448765 | 1 |

| 子边界 | 样本数 | mean ms | P95 ms | P99 ms | max ms | >50ms |
|---|---:|---:|---:|---:|---:|---:|
| window_api_s | 1524 | 8.809963 | 26.531679 | 35.462134 | 53.883089 | 1 |
| solver_api_s | 1463 | 6.928338 | 22.606045 | 30.622603 | 46.763304 | 0 |
| backend_s | 1463 | 6.466841 | 21.916846 | 29.982171 | 45.590371 | 0 |

全部子样本从确切持久档案重读，与逐臂原独立统计核同；完整周期另计，不用子调用替代。

## 回归、封存与验收限制

新12项guard/coverage/rollout/Candidate/window/owner及3个独立参考全部通过，三臂period回归通过。新隔离安全包33纯C++目标、571 GTest、604汇总零失败；不运行Python/launch/flight集成或ROS节点。当前对象/依赖/库SHA分别记录在各compiled_runtime、related_compiled_graph及package_current_objects_dependencies；本轮未宣称重跑原完整低层22项。源代码固定snapshot、命令、配置、环境、退出码、日志SHA及全部FAIL随元数据保存。

| 档案 | 文件数 | 压缩字节 | SHA256 |
|---|---:|---:|---|
| full | 6936 | 301793484 | `749a71dacd5daeab8c5886ee76bab4c98ef6f3348e9142ff91d11fb0843bb07f` |
| tracking_only | 5958 | 231034540 | `76a5709574101dab25596e6abea268251ac20088f5b360d0c73506ac320b21f8` |
| impact_capture_only | 6010 | 250663160 | `5a06d47cb4aafb2d068bbd0bf59b5eb986c57f45dc175f0b120af96d91a113fb` |
| study | 3602 | 269454024 | `c13be8bcdb93b634eeb870aadfec94e944aee3a7d8ee81b69e1f5b471473a90c` |
| package | 1012 | 9137520 | `f887daded8e39f233057674c5a88a2f600d05d7ba24f5a6d879645bd0dcd35ab` |

每个档案的每个成员均实际写入、fsync、重新读取核SHA后才回收自身生成重复输出。大数据采用逐文件有界恢复，未声称全数据同时落盘。最终文档及metadata另完整恢复，收据见`build/contact_held_prediction_cold_reservation_20261015/seal_complete.json`。HEAD/index与前轮收据保持，不stage/commit/push；不动冻结baseline或其他dirty文件。

这些已见场景用作开发/回归；独立数学重放不等于未见controller测试。仿真校准仍只具原Synthetic/有限网格资格，不能称真实安全概率。尚需处理剩余数值失败和原门拒绝、观测长视觉失效的粗传感器连续恢复、未见controller cohort、非对齐时延及完整上游计时，并把真实采用的仿真控制命令接至明确first-touch/finite-settle surrogate。不能事后延长Tc、投影/reset状态或注入GT终点。SITL、在线接管、真实动态接触、正式采集、实机禁令保持。GOAL ACTIVE，完整离线未ACHIEVED。

# 冻结QP互补循环离线构建与验收

仅ROS-free离线。先读[理论与I/O合同](../reference/CONTACT_QP_COMPLEMENTARITY.md)、[验证限制](../results/CONTACT_QP_COMPLEMENTARITY_VALIDATION.md)和[证据索引](../results/CONTACT_QP_COMPLEMENTARITY_EVIDENCE_INDEX.json)。当前HEAD 80afcbc47f4ecd9c800cdb5285de90874e32ef41，工作树有受保护的既存dirty和唯一已暂存计划；不stage/commit/push。SITL/在线/实机/真实动态接触/正式采集不在授权内。

## 固定依赖与输入

GCC11/C++17，acados 43354449192aa51557abda37d1bc17d907077354，原HPIPM/BLASFEO共享库和已资格化共同约束TRACKING库。生成器默认inner ablation不变，新cost-only显式common-terminal-constraints选项与72点资格必须同库SHA。原frozen_v2/tracking_only121请求、原actual previous、完整原顺序不能替换，使用空目录运行；原旧20FAIL不是新共同约束模型的数值基准。

RUN build/contact_qp_complementarity_20261015。所有真实argv/env/cwd和退出码位于对应*.command.json/*.exit.json及*.log；run.py拒绝覆盖同label。tmp可放/dev/shm，但先检查空间，不能依赖RAM跨重启。新目录可按fixed_configure_args.json中的实际参数重新指定-B，再构建contact_common_objective_test；CMake校验common资格/库SHA，emit_failure_stems.py读取原失败SHA，而不是按scene猜选20项。原bin/依赖库/输入SHA先记后执行。无LD_PRELOAD执行ordered队列，确认所有actual qp_conditional_prediction_correction为0、原100次上限不变。三组其他输入和完整上游控制周期需另验，不由该API计时代替。

## 证据顺序

1. 原binary只读实际采集：capture_qp.cpp、capture_build_actual、capture_ordered_actual，输出实际full/condensed QP和options/stats。只读包装不用于deadline资格，不写原库/输入/输出，不重求解。
2. 修正后materialize_replay.py、replay_condensed.cpp构造后逐数组roundtrip；checked_frozen_qp_original/unconditional/其他隔离比较和independent_qp_audit_v4_actual（具体label由索引枚举）。首版错误转置及工具FAIL保留，不引用其PASS。
3. 共享core固定一个HPIPM选项、trace实际读回值；fixed_configure/build/ordered_actual为首次未观察完整有序验收，retained_build/ordered_actual仅增加N10全曲率矩阵导出。两次结果和全部样本分别保留，不择快。
4. retained_independent_trajectories_actual重建真实39/42/strict gap、非减lower、coverage、完整轨迹和4N谱；independent_final_nlp_kkt_v2_actual从actual final primal/dual/runtime参数及每次实际lower独立重算KKT，不调用solver、不作为controller初值。首版missing-lower工具FAIL保留。
5. related_build/regressions_actual及candidate_retry_actual/independent_actual完成相关target/window/owner/reset与Python；首次ENOSPC失败目录不覆盖。原IMPACT完整确认任务使用单独新构建/新目录，其全部CONTROL_PERIOD另用独立读者审计，不能将首tick271代替tick272。
6. 每组runtime/最终metadata在持久HOME保存、fsync后，逐文件实际写盘/fsync/重读核SHA。仅完成该步骤后回收自身同SHA成功导出/历史编译缓存；所有原FAIL字节/原始档案/输入/baseline保持。重新恢复时按索引archive/member及原SHA，不能假设live路径还含已归档重复数据；有界恢复不是全数据同时落盘。

## 尚待完成

原N9/N8 raw4、当前三目标完整共同144矩阵、视觉长失效粗传感器恢复、连续续接、新未见controller集、非对齐时延和含上游完整耗时、真正采用命令的首次接触/反弹/有限驻留仍须独立完成。当前不允许以接触前terminal或仿真校准宣称真实着陆/安全概率，完整离线GOAL ACTIVE。

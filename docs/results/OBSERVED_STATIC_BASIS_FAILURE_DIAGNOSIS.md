# STATIC 第131帧基重优化失败的局部定位

2026-10-30。本轮只取得 LOCAL_REPLAY、逐pivot根因和临时修复探针；没有完成共享修复，不授予Source/功能/strict资格。

## 授权与实际停止点

用户明确覆盖旧“不得第4次”限制：原3次FAIL及同一账本保留，累计完整任务上限4、当前已用3、尚余1；禁止第5次。新资源预检与写入/fsync/回读通过，开始UTC2026-10-30T02:02:26.958948，局部数值截止04:02:26.958948，总预算截止08:02:26.958948（北京时间10:02:26、12:02:26、16:02:26）。

恢复执行后，宿主与时钟工具均读到UTC12:38以后，已经超过登记期限；并行代理多次返回“Selected model is at capacity”。容量中断不自动顺延真实墙钟期限。本轮没有在剩余条件未满足时消耗第4次；封口时没有本轮计算进程在运行。当前停止原因是新预算到期，不能沿用“3/3次数耗尽”。不把服务中断时间、文档或局部探针当成6小时持续计算成果。

## 已完成的实际证据

- 第3次保存的真实body/观测顺序0—131，保持同一个Source对象、原Sensor、原query-slot持久状态，只运行一次Source-only序列；132次观测与原值逐位及类型一致。20个ready为100—119，首fail131；不推进plant、不请求NMPC、不登记完整任务。
- 失败group全部非时间字段与原记录逐位一致，89个proof/families/visits/counters保留。U=.003248931735995642、L=.0032489282267396174，gap=126434273/36028797018963968=3.509256024658569e-9>原1e-9。完整input只含6个实测耗时不同，其余逐位一致。
- 逐pivot入口与8条7维紧凑反例均复现原始重优化NUMERICAL。释放行172时，候选行200的A与仍保留行0完全相同，b更松3/2^53；理论方向导数0被算成+1.1368683772161603e-13，浮点slack=0使其以零比率进入。下一基同时含两条相同法向，rank降至6。
- “候选基准备失败”已区分：Cache::support返回size0，后续prepare根本未被调用。dual权重选出的候选顶点真实不可行（全P最大违反约27457、含负lambda），double/LU/QR/long-double一致；该候选链是现有启发式合法失败，不能称求逆精度缺陷。
- 临时同A排除版本令紧凑反例及保存完整P单例转绿，原14例加新反例共15项GTest通过；旧库新反例明确RED。临时版本保存在证据目录，未覆盖共享源码或旧库。该探针只比较A；最终建议更窄地要求同A且候选b>=保留基行b，保留更强同A行的原处理。最窄版尚未实现/测试。

以上只证明已定位原始重优化的直接缺陷，以及宽版探针的局部效果；不能据此声称最终Source紧度修复、全前缀数学通过或所有后续查询通过。

## 第4次前仍缺失

1. 将同A且b不更强的最窄保护和8行反例落地共享kernel；验证原阈值、HPIPM、100pivot预算不变，更强同A与近似同A不被误跳过。
2. 同一Source对象从0重放至131，实际通过114/131；对绿色保存前缀运行完整独立数学读者与受影响测试。当前没有绿色Source序列或该独立数学结果。
3. 完整独立评价、observed续控数学域扩展、从原初态到尾球的连续包含证明、真实strict执行器仍未实现。已有精确[理论方案](../reference/OBSERVED_STATIC_FUNCTIONAL_ACCEPTANCE_DESIGN.md)及[实施计划](../plans/OBSERVED_STATIC_FUNCTIONAL_ACCEPTANCE_IMPLEMENTATION.md)，均为设计而非通过证据。不能人工归零预测、复用局部±2e-9球冒充全程证明或修改固定false授资格。
4. runner尚未实现新授权的4次入口；须按同一账本及新凭证实施第4次前置/拒绝第5次的边界测试，旧凭证上限保持。有效新预算及全部前置证明齐备后，才能使用同一账本唯一剩余第4次。若功能通过，冻结同一完整控制/数值版本并真实运行strict；strict完成与实时通过分开判断。当前Goal及full_offline_goal_pass均未通过。

## 保存位置

统一run-root为build/contact_observed_static_20261028，本轮子目录source_numerical_recovery_20261030，账本仍为原attempts.jsonl。

| 证据 | 本轮子目录位置 |
| --- | --- |
| 新授权/资源/2h与6h期限 | preflight.json |
| 132次真实Source-only重放、逐项对比和731成员身份 | replay/source_ordered_131_red_001/RESULT.md、red_evidence_checks.json、evidence_manifest.json |
| 原Session/slot精确状态 | kernel/session_entry_model192.json、session_entry_131.jsonl、slot_entry_131.jsonl |
| 逐pivot与候选基根因 | kernel/root_cause_red_report.json、session_trace_red.jsonl、basis_diagnostic.json |
| 8行反例与原库RED | kernel/duplicate_normal_compact.json、regression_red.log |
| 临时宽版补丁/测试及真实GREEN日志 | kernel/proposed_kernel.patch、proposed_check_receipts.json、suite_green.stdout、session_green.stdout |
| 本轮封口与剩余条件 | stop_receipt.json |

原日志、原库、全部FAIL、dirty和未跟踪原型不删除、不覆盖。存储预算门仍保留，未修改任何生产数值/物理门、误差集合、seed、初态、丢帧或30s模型预算。

关键原件与候选源码/测试身份见[局部证据索引](OBSERVED_STATIC_BASIS_FAILURE_EVIDENCE.json)；临时宽版与最终最窄设计的未完成边界明确分别记录。

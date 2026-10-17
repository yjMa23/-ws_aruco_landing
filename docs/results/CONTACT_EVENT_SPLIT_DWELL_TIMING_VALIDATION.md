# 首触分段驻留计时修复验证

2026-10-16，GOAL ACTIVE。修复的是采样计时器，原Tc外接触/82ms驻留FAIL保持；没有声称接触/连续驻留资格通过。[合同](../reference/CONTACT_EVENT_SPLIT_DWELL_TIMING.md)、[构建](../guides/CONTACT_EVENT_SPLIT_DWELL_TIMING_BUILD.md)、[索引](CONTACT_EVENT_SPLIT_DWELL_TIMING_EVIDENCE_INDEX.json)。

父108档案、1347源/808编译依赖及原FAIL/Git保护在改动前重新逐SHA核验。先封存七份原源码并逐成员实际恢复，再冻结原静态/FULL实际首触记录及100个原步长。若只为隔离计时令quiet=true，旧规则累计100.0000000000227ms，而实际首触后仅99.339496629351ms；这是真实时间输入的clock-only反例，不是原物理轨迹满足quiet的证据。

共享ContactPostcaptureEvaluator::sampled_contact_duration_s只在合法成功分段返回dt−pre_dt，未触0、首触只计事件后、已触后计完整dt，非法/失败/矛盾标志无值。原fixture、实际Trace、固定采用schedule三个C++调用者统一使用；两个Python main按相同字段关系独立校验和计算。原C++物理函数源码字节同一、Python非main数学函数AST同一，无控制/参数/门限修改。

4项时间边界/完整序列GTest、原3项力/动量/非法输入数学、原5项POSITION/反馈边界通过。原完整15550步C++与独立Python六列时间/quiet/旧新累计逐项浮点同一。首次采样quiet片段从23ms修正为22.339496629353ms，最后最长81.999999999994ms不变，仍小于原100ms。第二空目录按完整固定-D配方实际构建，同12项检查通过；15550行clock CSV字节同一，SHA585e4ff15a3b77498195582e41bfeed32c61b0aa8a487247ea9fa74c96e9ae50。

新测试首次NAN类型推导编译FAIL及原失败源码保留。大原始physical member由父完整canonical提供；提取的clock输入、完整CSV、实际二进制、编译依赖/配置、命令/日志/退出与新源码封存后实际恢复核验，不以RAM当持久档案。原parent自身732430字节重复metadata只在完整恢复/核SHA后改为同SHA缓存别名，恢复plan随新索引，未删canonical或FAIL。

限制：quiet仍由宏步末端状态判断，尚无步内全部条件的连续证明。原27轨迹fixture已补充实际积分并按下段留证；原完整静态/FULL controller的后续实际回归见下段，不能把这一known-synthetic单例外推到其它运动/观测/未见调用链；持久存储恢复见CONTACT_EVIDENCE_STORAGE_RECOVERY_VALIDATION。真实首触窗口、连续驻留、观测一般窗口/owner/NMPC、未见/非对齐/完整上游和共同公平比较仍待验收。GT边界、SITL/在线/真实动态接触/正式采集/实机禁令与不stage/commit/push保持。


补充原27 fixture回归：原validation九fixture头文件从原canonical完整读取并核SHA；当前测试源码只在隔离副本增加按名称选择及恰好选中一项断言。九次CPP实际运行各含原h/h2/h4，全部退出0；84份输入/steps/summary/甲板外失败trial与原validation逐SHA同一，并从原archive逐完整成员写出/fsync/重读后才回收本次重复输出。再加本轮原数学golden同一，共85份必要数字文件同原完整独立物理资格数据；原独立物理按精确文件身份复用，不冒称重新执行全数学。原模型/fixture/控制/窗口/步长/门不改，没有新增controller cohort或完整mission重跑。另独立流式重算全部56085原宏步、40548触后步、18事件的采样计时；27条原settled布尔与时间戳均不变。说明旧fixture首触步没有产生提前达标，但不消除新构造时间边界反例。完整controller、连续条件和原窗口/82ms任务FAIL仍未闭合。补充命令/环境/cwd/源码patch/编译/退出/逐文件恢复证据在fixture_regression_metadata.tar.xz。

空间恢复后的完整原controller回归：使用原空目录复现中已封存的同一binary，从原5m起实际执行273次native、18次NMPC、20次续控及15550个物理小步。原Tc1014.55、first-touch1015.3136605033707、反弹及未驻留结论不变，主GTest仍exit1。681文件（含600 source、完整native/actual/contact steps及contact summary）逐SHA同原；39份solver/summary仅elapsed_s、backend_elapsed_s、cumulative_request_elapsed_s、post_task_export_s四项耗时键不同，其它字段全同。新case726文件的全部base/delta先有界逐字节实际恢复，再在新目录完整同时恢复；当前独立Python重新执行15550步和237触后步，state/force/integral/event/energy最大差1.6505e−13/1.4109e−11/4.8258e−14/1.7408e−13/4.1850e−12，原预算全部保持，非复用旧math摘要。原path154、terminal15109个负样本和最长82ms采样FAIL保留，未声明连续证书。

新312周期API mean/P95/P99/max为0.654364/3.423761/13.923932/29.717856ms，含实际plant末尾为6.765077/10.312251/19.904874/35.290356ms，两者50ms miss均0。耗时仍不含像素/真实上游，并非WCET。完整原静态controller的clock回归已闭合；原窗口/连续驻留及完整离线目标仍未完成。新原始文件、身份/数学读者、全部命令/环境/退出码/日志、binary与恢复凭证按controller_recheck_manifest.json、controller_recheck_actual_restore_verified.json及本模块最新索引读取。

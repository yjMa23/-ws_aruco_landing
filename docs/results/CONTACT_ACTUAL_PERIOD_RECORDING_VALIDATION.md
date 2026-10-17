# 实际完整周期同步记录验证

2026-10-16最新离线：同步记录优化后，预先固定的4次原5m完整任务共1248周期均≤50ms，含新增成本记录max29.398109ms；原轨迹/历史同一、62200步恢复后独立物理重放通过。原3超时FAIL及旧Tc拒绝保留，唯一历史停顿原因未证明；完整观测链/未见域仍待验收，GOAL ACTIVE。

HEAD 80afcbc47f4ecd9c800cdb5285de90874e32ef41；父索引 e6c9fd99c1be79fdaccc6a7f313c949e0ea81f11af14372452d941444e30ebcf。当前只离线，原所有禁令/GT/dirty/sole staged/冻结baseline和FAIL保护。

原旧3完整周期超时保持：cycle240=210.708249ms、261=52.294275ms、272=52.119831ms。不同于历史IMPACT 54.448765ms。一次旧ELF strace诊断最长write124µs、未重现超时，不能作为根因或时限资格；没有旧CPU/调度数据，不倒推磁盘/调度为唯一原因。

实现只改offline共享同步数组记录（fixed4096/to_chars general17+原路径回退）和周期资源观测；原數值、record时点/原wall门、control/solver/plant/RHS不变。新增覆盖资源记录wall，最后自身标量和换行在其采样后。原common CPP SHA0bcdd227cadc11a3e371ffabcb011814929ee84eef89ddc7a9f6beee5b637479、production ccd767877babb645720b46a8c08c709d0dd64ab0467e05fcf7a5255ac64c3d7a保持。

| 固定完整任务 | API max ms | 原wall max ms | 含新增记录wall max ms | miss/312 |
|---|---:|---:|---:|---:|
| legacy_primary | 25.331899 | 27.565297 | 27.570301 | 0 |
| normal_primary | 24.582323 | 26.786214 | 26.790828 | 0 |
| legacy_reproduced | 24.682467 | 26.880295 | 26.884416 | 0 |
| normal_reproduced | 27.143634 | 29.394352 | 29.398109 | 0 |

全部all/pre-continuation/continuation/postcontact的样本数、mean/P95/P99/max、CPU、带符号wall−CPU和资源计数见timing_verified.json及4份independent_cost结果/原11列CSV；完整binary/外层进程、原post-task export及未分配余量见process_costs_verified.json。原600源准备和OCP deferred export不在原周期，未分配余量含setup/finish/采样尾部，未分别测量；不能称完整像素/估计预测上游资格。

两空目录各10格式/资源测试通过（原15943 finite语料、100000 finite bits、边界/回退/I/O错误），两套5重复微基准每份330110字节同一，微基准不计controller资格。成本读者6项含损坏反例与deadline miss保存检查通过。

4次完整任务全部旧Tc主GTest exit1，但确实跑完原15550步/311ADOPT和Tc+1；不是截断/恢复退出。每case682文件原字节同一，39文件只四原成本字段不同，另6为进程/GTest/events/CSV。所有600源、全部request、状态/命令/previous、完整有序实际采用/历史和events除成本保持；legacy原三失败周期各50实际子步原输入/控制同一。全部实际采用历史+原请求/结果共同核验，不用fresh cold或首请求代替。

5个727成员case（含诊断）完整literal base+delta/逐成员fsync重读；4个最终case再全部同时恢复后62200步原13D物理、命令身份、首触/反弹/采样驻留和成本独立重算通过。两套相关回归各17控制+3原数学+10clock及14 Python，golden/原15550 clock字节同一。原能量7 GTest及7精确场景/6损坏/零开方重算同原。比较脚本曾错误要求重算耗时也相同，exit1/原脚本/日志保留；仅排除7个independent_seconds后所有精确结果相同，未增加controller重跑。父隔离三包791测试通过，prefix复用而非新空目录package。

原两个normal局部连续ODE证书只在原模型/±2e−9条件成立，数值轨迹相同故复用；未验证完整5m/观测初值球/模型失配。原旧Tc和全部物理FAIL保持，landing_success=null。

只回收6个逐727完整核验的重复restore payload缓存共1102535883字节；canonical/所有archives/全部FAIL/原restore_receipts不动。restore_cache_recovery_plan.json+restore_reclaimed_cache.py可按精确cache basename重建；一整727 case已实际恢复/fsync/重读核原receipt后再次回收验证。依赖旧cache的父review先恢复，不把历史receipt当当前完整payload。新4最终完整恢复仍保留。

![原失败与固定4次完整任务周期](../../build/contact_actual_period_recording_20261016/actual_period_recording.png)

所有命令/配置/环境/退出码/日志/源/依赖/ELF/完整数据与恢复SHA按同名EVIDENCE_INDEX；旧FAIL不覆盖。该固定已见输入回归未证明WCET/唯一历史停顿原因，也未完成完整观测一般窗口/owner/NMPC、未见/非对齐/完整上游、全程误差/失配或公平contact矩阵。GOAL ACTIVE，完整离线未ACHIEVED。

# 恢复后原冷QP失败的同输入修复与完整执行

2026-10-14，状态 SAME_REQUEST_COLD_QP_FAILURES_REPAIRED_AND_EXECUTION_REPLAYED。仅explicit known-synthetic离线，GOAL ACTIVE、离线未ACHIEVED；无着陆成功或真实概率资格。[合同](../reference/CONTACT_RECOMMIT_COLD_INITIALIZATION.md)/[构建](../guides/CONTACT_RECOMMIT_COLD_INITIALIZATION_BUILD.md)。

## 修复与同请求证据

原validation19 raw4和原bounded HEAVE N18共20份实际request/result从789155档案逐SHA恢复。初始40次FIXED/MERIT完整重放都在首QP、alpha0失败；原actual x0/previous等于真正提交的initial，说明改线搜索不足。只修改terminal_nmpc_solver.cpp及公开说明：已有显式fixed nominal在cold QP failure时，完整reset后有界一次由同请求生成控制box/slew内的端点制动冷rollout。不接收外部primal、不读失败末态；默认MERIT、single-call诊断、N1和同请求已验证收紧的策略不变。无预测消融只读取原initial节点，future节点改动不能影响新seed。原OCP/100迭代/39/42/KKT/动态/50ms/1s累计development门不改。

新20实际低层求解全部raw0/ValidatedCandidate，原first raw4 attempt保留，默认MERIT20仍raw4。独立323 initial states及323实际解状态、原参数/零dual/控制投影/离散端点等式/原39/42通过；seed差7.105427e−15、candidate exact-ZOH差7.767191e−11≤原1e−8。完整solver mean/P95/P99/max=17.542250/24.502092/25.967514/26.333869ms，0miss。nominal下界接近0，本项本身不作为完整采用证书。

再将同20原request送原Candidate/guard/reserve/完整Coverage：19保留原source_time和offset1（没有把future now冒充source origin），执行球按原held控制/.05s网格/外向递推传播；bounded保留offset0四球.0001。20全部Bound/真正witness/完整candidate API≤50ms。独立3230连续cells和323候选状态、原source/时间/39/42通过，连续下界差2.825518e−14；complete candidate mean/P95/P99/max=26.869262/34.693265/37.639072/38.375524ms，0miss。此同输入probe零command/plant，实际执行另见下节。

## 原共同输入下实际两次恢复与再提交

原3000 source字节/SHA完全相同；原五运动与四fault、5m初态/33物理/native/.05ZOH/.005评价/30s/20endpoint/WAIT.5/RECOVER.8/原delay-prefix/receipt等不改。实际9 GTest与完整独立重放退出0。五正例均两次actual终端采用、两预先锁定Tc及两恢复checkpoint/ack；四故障保留NO_SECOND_OPPORTUNITY、MISSING_FEEDBACK_ABORT、RECOVERY_TIMEOUT_ABORT、MANUAL_AFTER_ACK_ABORT。

|运动|第一次Tc|第二次Tc|实际步|
|---|---:|---:|---:|
|STATIC|1014.55|1015.85|3351|
|TRANS|1014.65|1015.95|3372|
|HEAVE|1014.60|1015.90|3361|
|ROLL|1014.55|1015.85|3351|
|COMBINED|1014.55|1015.85|3351|

总29326 actual步、247 terminal采用、81 recovery采用、13 ack、85 dispatch/receipt和3069独立候选状态。原正常native90个path负样本保留；recovery和固定Tc终端原门违规0。实际全部正足隙，actual_touchdown=false/landing_success=null。新轨迹由新实际控制产生，未替换或回写旧失败轨迹；第二Tc与旧组不同，均在各次首次采用前固定，不是事后改原失败Tc。

独立max source2.220446e−16/plant4.773959e−15/metrics4.805045e−13/body8.881784e−16/native1.490116e−8/reference2.220446e−16/candidate1.259812e−10/prefix2.220446e−16/prefix outward4.618528e−14，均通过原门。

|完整wall边界|count|mean ms|P95 ms|P99 ms|max ms|>50ms|
|---|---:|---:|---:|---:|---:|---:|
|完整controller周期含9结束出口|2827|.891050|6.685573|20.890013|37.267194|0|
|window|304|7.753623|23.247121|27.834359|36.890186|0|
|solver累计API|275|6.207128|18.874799|24.707868|32.594587|0|
|backend累计|275|5.762297|18.367015|23.910574|31.723177|0|

每个失败attempt计入累计时间，deep-copy/pending/owner/native/小记录均在原完整边界；大型退出导出另存。仅本机/Release/tmpfs/已列known输入，不包含观测生成/估计/统计域完整接管，不声称WCET或以本组0miss替代原六次及后续所有超时。

## 边界、回归和FAIL保留

新2边界GTest检查single-call/非法输入清history/N1与no-future seed；窗口/owner/protocol/guard/point/Coverage/rollout/candidate等13入口实际通过。独立全新低层terminal22首次18pass/4启动FAIL，原因漏原acados运行库环境；完整原env后只重测四项pass，首次exit8/日志/XML保留。固定ROLL/冻结HEAVE实际新replay与preflight通过，仍只同原输入。安全colcon全新build/test/results33cpp/571GTest/604报告，0errors/failures/skip；原warning保留，不运行Python/launch/flight/ROS节点。原冻结baseline安全FAIL不因新回归绿而撤销。

fixture首次emit漏旧bounded schema的optional lower字段、外层fixture namespace编译失败、外层首轮用request now重造source导致identity拒绝，全部源码/退出/日志/输出保持；只改新测试接线以保留原source时间与传播球。未改任何旧输入或断言，原20/40 raw4始终保存。原19问题此范围通过，但其他消融raw2/旧完整deadline、观测长失效、物理first-touch/postcapture及公平全任务仍未完成。

## 封存

RUN `build/contact_recommit_cold_initialization_20261014` 保存实际argv/env/exit/log、Source前后SHA、对象依赖、运行库、全部原/新FAIL与输入、nominal/outer/actual/独立/完整时间。129实际对象和860编译依赖最终逐SHA复核通过，诊断脚本首次解析错误及修正后退出0也留档。

持久目录 `/var/tmp/contact_recommit_cold_initialization_evidence_20261014`：

|档案|字节|SHA256|实际恢复验收|
|---|---:|---|---|
|raw_delta_evidence.tar.xz|151658352|2260457e94969b6dc63b05eebbf1bc7cc6d1defcb935c91c799aafff4deece7f|12316逻辑文件全部实际写入/fsync/重读SHA|
|package_evidence.tar.xz|8195844|95ee54231bf38ce6dc3fb21f29e2dd793750dc7e4481651b6a436130a4409333|1112文件全部实际写入/fsync/重读SHA|
|failed_initial_pack_partial.tar.xz|181264384|836e18db5c01ec721da131e9214d60665c2d9f4cc3e0bbde82baabab56db13dc|先前ENOSPC/exit1的不完整压缩件，原字节持久保存；不能当完整档案|

主差异档案保留原完整manifest的2732988621逻辑字节：5344实际payload、3801精确内部别名、3171精确旧成员引用，没有省略科学输出或用别的输入替换FAIL。外部依赖为 `/var/tmp/contact_simulation_joint_consumption_20261013_raw_evidence.tar.xz`，SHA `93638d518db2e258f15cf641cb2103b0ecac8c47e6e7ce4007e8cbde34fe6db6`；实际恢复时再次核对原档案SHA及每个引用成员。package逻辑70399368字节。两个恢复验收都逐文件完成，**没有同时保留全数据目录**；最大主档案单文件26354926字节，恢复/退出/log和`delta_archive_restore_verified.json`保留。完整保留式恢复命令见构建说明，保留分支本次未作全量同时恢复测试。

原3000相同来源在新目录用精确hardlink去重，路径/字节/SHA不变。空间不足时先逐SHA实际恢复核对，仅回收已验证持久archive的自身RAM重复副本及旧variant任务270372189字节的输出重复副本；源代码和冻结输入未动。旧输出的完整原FAIL仍在不可变 `contact_variant_reservation_archive_20261012.tar.gz`，SHA `1f61ed2f1880070ff285469a4d1f49a7d6a8146f7faff7f51c4696bb7e2bc238`，回收前后归档SHA相同，两个清单记录每个可恢复路径/原字节SHA。首次标准封存ENOSPC的日志、退出、partial和全部科学数据均持久保留；本模块存储完整性通过，控制任务与GOAL资格按前述范围单独判定。

开发请求复用不构成新独立controller test/校准，GT只进显式known输入/独立评价，realH0/runtime/execution confidence未增加。SITL/在线接管/动态真实接触/正式采集/实机禁令保持。GOAL ACTIVE，离线阶段未ACHIEVED。

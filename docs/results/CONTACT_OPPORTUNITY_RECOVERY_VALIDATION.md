# 延迟采用、多机会连续恢复与原输入数值策略验证

本轮状态：**CONTACT_DELAYED_MULTI_OPPORTUNITY_PRECONTACT_VERIFIED**。GOAL仍未完成。完整权限生效，所有仓库写入/构建/离线验证均直接执行，没有新审批请求；未stage/commit/push，未SITL/在线接管/动态下降/接触/采集/实机。

## 实现和验收边界

复用原task/owner/point/predictor guard/coverage/prefix/binder/native/continuous plant，新增独立ROS-free完整实验和Python参考。候选是明确给定的synthetic I1=[1000.95,1001.00]、I2=[1001.90,1001.95]，仅枚举原源的未来coarse端点，原实际binder/球/可达性/终端门选择T；这些带不是已资格化在线机会生成器，也不构成missed-feasible或真实安全概率统计。

新增默认false的use_delayed_validated_history，只在offset1+显式reservation有效。它保留实际通过原validation的相邻history，由原warm_eligible验证seq/time/N/epoch/physical/provenance和previous实际u0；N改变时原capsule重建、控制移位并从当前请求x0重新积分。显式同请求收紧采用FIXED_STEP alpha=1，clean dual；每次有效backend调用将其他模式恢复MERIT，防止泄漏。原EXACT/curvature guard、codegen库、模型、阈值、max100和默认cold/offset0不改。全步并非收敛证明；每次仍需要raw0/KKT≤1e-7、原39/42和严格球覆盖/50ms原门，失败清history且零新命令/零直接plant推进。

理论和构建说明先于对应代码/策略记录，见[合同](../reference/CONTACT_OPPORTUNITY_RECOVERY.md)、[指南§27](../guides/TERMINAL_NMPC_OFFLINE_BUILD.md)。公开field/接口、调用方、独立fixture和测试均已接通；生成库/冻结Rule/Relative/PIRMPC及运行入口未修改。

## 完整物理时间轴

原五scene从原初态、source/error/physical启动，首次COMMIT选中1000.95。首命令在1000.15独立软件采用，1000.20 receipt故意source_sequence错误，清history/RECOVER且无新命令。只有独立执行模型在用户已授权20ms空窗重放1000.15实际采用缓存；请求1000.202、请求后POSITION反馈1000.210、native首次采用1000.220。原-.38m恢复目标/native默认YAML/29.43合成尺度不改，COM→B杆臂p/v/a转换保持；desired reference不覆盖actual姿态。Task owner门沿原合成尺度30，native物理映射沿原29.43，两者均是显式fixture而非真实统一推力辨识；首命令软件连续性不构成PX4 normalized接口资格。

实际恢复满足上升≥.05m和vz<0、路径/区间有效，在1000.900完成、1000.949 ACK。1000.950新源中当前端点不提交，1001.000=Ta无正控制段由原task排除；原机会未顺延。第二机会1001.900由实际solve和两次确认选中；本地请求接受与独立BODY_RATE反馈分开，到Ta才能消费private pending。各scene终端采用17条（1首次+16重采用）、native17条，50ms tail仅使用最后已采用且hold_end=T的缓存证书，到T RECOVER。每场景397个实际小区间，完整1.9s；合计1,985区间、85 terminal采用和85 native采用。不是3周期smoke。

五场景接触前协议完成5/5；实际碰撞/触地均未发生，landing_success=null，不能报着陆成功率、触地误差或反弹稳定性。下表均是T处实际独立plant的接触前指标。

|场景|实际几何区间最小mm|实际42门最小|e_p^D mm|相对速度范数m/s|姿态误差rad|相对角速rad/s|冲量代理Ns|路径违反|
|---|---:|---:|---|---:|---:|---:|---:|---:|
|STATIC|9.652996|0.027799281|-0.318252,-0.159122,9.720796|0.000211414|0.000007109|0.000238263|0.000332087|0|
|TRANSLATION|0.518119|0.002934705|-91.743645,-25.417466,5.164425|0.036181846|0.031353130|0.028932245|0.000727532|0|
|HEAVE|9.653262|0.027718737|-0.355356,-0.177663,9.721663|0.000220726|0.000006727|0.000267126|0.000343001|0|
|ROLLPITCH|5.008232|0.025374947|-4.598978,1.419556,7.404622|0.008486822|0.013326107|0.010396813|0.000276509|0|
|COMBINED|2.909417|0.014885491|-55.375357,-11.891944,6.356550|0.022920833|0.026570926|0.020609280|0.000248511|0|

完整normal/tangent足端速度、4个foot gaps、e_p/e_v、姿态/角速、J/E/separation和各步39/42/20向量保存在independent_release.json及raw steps，不删不利指标。TRANSLATION最小实际foot gap约.586941mm且为正；全局路径最小.000666767667，数值几何区间全部>0。J/E是原代理，不是实测冲击、反弹或settle。

负例实际时段：不给I2，1001.450按原.5s WAIT预算RECOVER、304步/0重采用；恢复后的1001.200 receipt人工中止，252步后ABORT/不采用新命令；缺POSITION反馈时只执行获准20ms空窗，physical止于1000.220/48步/native0，不ACK，随后仅软件时钟1001.001触发原.8s超时ABORT。后者不声称继续飞行.8s。非法T=Tc依旧原preflight RECOVER、零solve/command/plant，新增枚举过滤和拒绝回归。

## 真实构建、测试和独立参考

最终空/tmp/contact_opportunity_recovery_release_20261012按指南配置，12/12 GTest、2/2 CTest exit0。Python未调用被测二进制/native库，独立重放时间/cache/采用身份、RK4/exact、所有路径/终端/区间、原201源/21输入、候选动力学与门、杆臂及float32 native内核。最大plant/metric/source差1.94404492504e-11≤原1e-10，最大杆臂5.551e-17≤1e-12，native float最大7.451e-9≤原5e-5。五cold失败请求完整future JSON逐值相同，实际本实例donor后原N15 Bound；初值逐个u=donor.u[1:]、原x0 RK4/clean dual独立核对。reset后和失败后仍原cold raw4/无candidate，实际失败history不使用。原HEAVE29同future request实际Bound；全步实际statistics alpha=1核对。

相关回归：原默认50ms协议11/2、prefix10/2、zero五场景8/2、reservation19/2、窗口12入口/200 GTest通过。zero五场景trajectory/native10个文件逐字节同上一封存RUN。原NMPC22/22、预检6/6、固定ROLLPITCH/冻结HEAVE原输入replay、六场景/消融、warm/cold/reset/失败清history通过；原预期A-CP失败仍在。AGENTS隔离colcon --symlink-install/compile_commands和经审计33个纯C++入口完成，571 GTest/33、raw604，build/test/results均exit0；既有unused-parameter warning保留。

完整原链21入口仍18PASS/2FAIL/1NotRun/exit8：名义恢复无重新COMMIT和native double原23条rate超5e-5/max.000231411533失败不删除，依赖参考不运行保留。原TRANSLATION26 cold、bridge reset/fresh1.029e-6>1e-9、历史deadline FAIL不撤销；本轮没有声称这些问题已修复。

## 完整计时和失败留存

规划148次最大35.197807ms/P95 21.746564ms，receipt99次最大0.974004ms，配对规划+receipt99次最大27.073813ms，均0次50ms超时。solver全部JSON记录最大28.849194ms，明确含audit/重复snapshot而非独立调用样本数；每记录聚合所有refinement/backend attempt。原window最大47.090953ms/miss0、protocol最大50.058960ms/miss1。原新域71.93218ms失败、四旧warm超时及所有历史超时保留，WCET=false。source/snapshot/log写入在Task API计时之外；physical synthetic时钟与host耗时不同，不能宣称完整进程/执行端50ms或真实实时性。

本轮首轮枚举T=Tc造成2/8pass、6fail，原非法列表拒绝不改；修正caller且新增原非法列表拒绝用例。随后cold五原continuation失败raw4，原请求/source/退出8保存，显式相邻真实history只在新域验证。相邻策略四全场景通过但HEAVE refinement raw2/100SQP拒绝；fresh-capsule实验没有改善，原source/失败保存，最终移除无效新增选项。MERIT statistics alpha=.057648/残差停滞构成全步策略证据，固定原门和同输入独立验证后才通过。

新fixture首轮std::array/Eigen比较编译exit2，改逐分量检查；测试最终warm_start_accepted是最后refinement元数据，正确检查实际first attempt/初值，不改变acceptance gate。独立检查器先把浮点尾小区间从证书中排除，再错误用Tc+.05重造wire，两个失败报告保留；最终使用原retained_until和原node1/canonical网格精确身份，原数值门不改。最终空目录首build在configure结束前启动、cache尚不存在exit1，待configure退出0后成功；无历史目录覆盖。

## 可复现证据及未完成工作

RUN：build/contact_opportunity_recovery_20261012。所有wrapper argv/env/exit/log、CMake/源码快照、failed/request/source/原始结果、compiled dependency、review.patch、qualification与SHA清单随RUN封存。raw归档位于/var/tmp/contact_opportunity_recovery_evidence_20261012/raw_evidence.tar.gz，archive_manifest.json列出归档SHA和每个成员；解包至新空目录，FROZEN_OPPORTUNITY_CASES指向解包后的frozen_cases，然后按指南另选空build/cases/output复现。frozen_input_manifest记录70个原文件复制来源和SHA，不重新生成失败数据。默认四delay原失败输入沿原归档单独重放。

保护79,027历史记录及scope外已有dirty/历史证据、index/HEAD/PX4/原库/ROLL/HEAVE，未stage/commit/push；实际保护和最终清单以protection_final及manifest_verification为准。历史compiled源码版本按对应failed/phase快照解释，最终release及相关回归依赖单独核对当前字节，不能把当前源码SHA冒充早期failed binary编译输入。

仍欠公平冻结基线完整任务/必要消融、一般机会生成/更多故障组合、非对齐/多周期和实际lag/异步采用、全域50ms/WCET、真实接口/执行资格、独立校准和真实接触/正式评价。U_terminal^qual=EMPTY、真实H=0、运行禁令保持；本轮不能完成最终GOAL。

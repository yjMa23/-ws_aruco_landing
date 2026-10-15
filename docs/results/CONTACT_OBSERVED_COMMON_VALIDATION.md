# 封存观测源共同执行的负结果

日期：2026-10-13。仅离线模拟域。新RUN为build/contact_observed_common_20261013；raw在/dev/shm/contact_observed_common_20261013。原观测/资格/continuous derived proof不改，source archive仍f7ad505a1449e5dfbf49862d135cf26bf589412b50605990e25d73d5f6a0b0da，derived proof仍bdc45f9d80fe44b5e58535c9caeeaf497b9c97cd941c02d4c63b1ce511cde67b。

## 实际结果与独立检查

原五固定test身份×3冻结baseline+P-FULL，共20实际任务，均同COM初态(.04,−.025,−5)、原小姿态、14.715N hover、600tick/30s。执行器只从封存estimated mean构造feedback/forecast，新trajectory明确known_synthetic=false和独立simulation purpose，epoch使用source真实1..5；GT仅独立plant/evaluation。原baseline实现/参数、noise、样本、33physical参数及原门均不改。observed-only尾hook保持旧默认purpose/epoch/feedback/reentry调用含义。

actual退出0，20组都完整执行30s并得到BUDGET_EXPIRED，全部budget失败保留；这不是window/NMPC链路已实际通过。五P-FULL真实Track→Wait→Descend；首次原窗口打开在1.3–2.55s，因原噪声/丢帧/相对速度及运动场景xy门频繁重置1s连续窗口，窗口仅89–108/600tick打开。最终高度参考仍2.33–2.80m，未达到原TestHeight=.5m：所有20组window planning=0、terminal adoption=0、recovery adoption=0。不得将分开的source/core fixture称为这些20组已运行terminal；无着陆/触地成功。

真正独立全量重放exit0：123,840实际细分步、12,000native采用、12,000当前观测源身份。独立plant最大差4.42313e−13、39/42约束/误差/冲击metrics差4.54747e−13、COM→B差8.88178e−16、nativefloat差8.77082e−7。完整12000控制周期mean=.0862318ms、P95=.2113515ms、P99=.2460578ms、max=.971754ms，50ms超时0。只表示本次approach执行耗时，不证明未调用的window/SQP耗时或WCET/硬件资格。

所有实际状态/旧cache/新采用/native setpoint、四脚gap/normal/tangent、接触点ep/ev/eR/ew、impact指标、39路径/42终端约束和完整耗时均逐步保存。独立核验保留6952个路径约束违规样本、123840个终端约束拒绝样本；没有通过删除失败得到PASS。independent.json的pass仅轨迹/数值/身份完整性，failure_class=MISSION_BUDGET_BEFORE_TEST_HEIGHT，GOAL_achieved=false。constraint_failures.json按39/42分量保留每组分类。

有效mean最大倾角分别.543/.684/1.061/2.670/2.042deg均小于原5deg进入门，没有甲板法向恒反或adapter恒拒绝。视觉不可用142–145/599周期、无效估计54–55、观测/姿态年龄门约97–99；有效姿态的倾角小，invalid/stale触发的tilt_or_attitude_age不能误称物理倾角超界。approach_diagnostic.json覆盖所有20组原window谓词和state dwell，注明独立重建而非新增C++诊断。

## Source接口与保留的FAIL

source实际4/4GTest、独立I/O exit0：3005原身份、273invalid、2005continuous accepted、403005dense和60100原endpoint完整。442个valid非零观测龄，当前mean已传播origin，CV state_age=0只避免重复传播，原.1s additional lead仍保留；visual freshness/quality age未抹去，invalid清estimate/prediction。零cov仅原有限性占位，不是KF covariance或统计资格。当前feedback独立重算CV差0。

新source unit最初三次3/4FAIL均原样保留在source_checks、source_checks_reason、source_checks_correct_expectation。第一类错误期待把fixed UAV状态用于整段运动deck仍假定initial path全合法；实际534个固定状态bbox拒绝，独立39重算误差2.22045e−16，负index12计228、index2计306。原5m高度本身没有终端path上界。另纯centered I/O fixture不注入20实际任务，2005合格源中1989有20精确eligible端点、16只19：原绝对时间减法造成1s尾点略超H1，严格原门保留，不能延长H纳入。原来源20endpoint每origin始终保留。

真正actual编译前记录11个新模块/共享runner源码snapshot及803编译依赖SHA；随后逐SHA复制126个实际项目依赖源码，包含新guard/window/trajectory/candidate全实现。新core statistical domain只对应原canonical模拟分布、exact image-time odometry；真实H0、runtime=false、execution residual qualified=false。source continuous集合成立不等于执行概率或真实安全概率。

## 未完成验收

该模块交付同观测源共同有限执行与完整负结果数据，但从5m原approach到观测source terminal阶段仍未实际运行。后续只能在development/I/O证据明确后修真实映射缺陷，或制定新的前置冻结实验合同；不得根据已看test改变门/noise/样本或重置actual状态来制造terminal进入。整体离线GOAL保持ACTIVE。

相关回归追加：guard25/25、旧common capture1/1通过。按原CMake suite分开新空目录后，frozen bridge7/8、vertical7/8，两个实际旧原逻辑FAIL保留：warm reset first-control差1.02916e−6超原1e−9；locked Wait后原已初始化descent仍下降至h=.671而测试要求≥2。冻结源/参数/门不改，不能称全部相关回归已通过。首次未沿CMake suite的13/16还有两finite数据集同目录造成controls.csv拒覆盖，之后仅修命令/目录，原FAIL原字节保留。shell未quote过滤glob的拒执行也记录。

6952个路径负样本全在原native approach控制增量(39向量28..33)：推力正/负增量分量2603/2639，roll增减494/438，pitch增减541/511；分量事件可重叠，不能与6952并集样本相加。四足gap/bbox、绝对控制界、姿态及qnorm无路径负样本。本20组recovery=0，因此这些不是原42恢复推力违规回归；原baseline路径约束负结果全部保留。

最终持久档案/复原：/var/tmp/contact_observed_common_evidence_20261013/raw_evidence.tar.xz，标准tar.xz/preset6，81,556,452B，SHA=da47eddd28484188d968d01f32ed6ceb7e4fa6a9a3ba0c4d8fbdaa12f6489f1c。370逻辑成员/532,988,064B逐member实际落盘、fsync、重读SHA全部一致；普通tar hardlink保留全部逻辑路径。原Source数据不重复拷贝，按原f7ad505…tar.gz+source_archive_reference.json完整引用/复原。

第一次RAM整目录restore因ENOSPC退出1，压缩流此前已经完全结束。43个实际partial/full缓存路径全部exact prefix/full SHA核对并保存原FAIL恢复映射与原exit/log；持久failure_metadata.tar.xz SHA=97afb659a1e75ad105050928685bbd738eab13387c34b43320db2b5e77c01777，不伪修partial。持久完整验证后，只回收自己owned科学raw/build的RAM重复缓存；原观测Source/其他旧证据不动。小完整结果摘录在RUN/raw_summary_excerpts，完整源码/actual/raw/失败路径随档案恢复。整体GOAL仍ACTIVE。

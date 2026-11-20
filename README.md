# ws_aruco_landing

## 当前研究与执行入口（2026-11-18）

毕设主线为**预测不确定性感知的 6DoF 动态着陆窗口 + 面向接触点相对状态的冲击约束终端 NMPC**。目标链为甲板估计与预测 → 动态窗口 → WAIT/COMMIT/RECOVER/ABORT → Terminal NMPC → PX4/Plant 执行 → 安全接触 → 驻留或恢复。Rule-based、Relative MPC、PIRMPC 为冻结对照。RL、完整 CFD 和真实海船试验为独立扩展。

最新正式完整试验为第 11 次 ROS-free 观测 STATIC diagnostic。已发生两次 Bound、COMMIT 和 10 条 TERMINAL 命令采用，随后于模型 25.02 秒因续控可达候选耗尽而停止。独立功能验收已封口为 FAIL，首触与驻留未到达，同版实际 50 ms 资格为 NOT_RUN。参见[系统现状与证据](docs/reference/SYSTEM_OVERVIEW.md)。

唯一下一阶段是复用现有 plant、Source/窗口与独立评价器，复现并修复捕获后的首个续控拒绝，完成一个观测驱动 STATIC 的安全首触和连续驻留。验证顺序、量化验收与执行边界见[下一步计划](docs/plans/NEXT_DEVELOPMENT_PLAN.md)和[操作入口](docs/guides/OPERATIONS.md)。

## 历史执行快照

以下记录保留原日期、版本与证据。各节内的运行中及执行权限均指记录当时。

当前执行更新（北京时间11月11日07:59）：原359帧参考点质量恢复及同序0—410完整Source数学核验已通过；第11次真实运行也已独立即时核验Source至499。实际489/490两次终端Bound、COMMIT及10条TERMINAL命令采用已经发生；原运行在捕获后的模型25.02秒因NO_EXPLICIT_REACHABLE_WINDOW停止，未到达实际首触或驻留。原独立完整评价仍在原冻结版本运行，4594成员刚重新逐SHA核同，最终报告尚未封口。当前隔离修复包括完整不等式QP恢复、推力交接及接近参考、测得模型退出后的有限阻尼、终端JSON双分区布局及末50ms已采用缓存保持；后者显式不刷新采用时间、不扩展Source域。最终隔离版623项Python、18项normal C++、21对象/2归档的编译链接及分项独审已通过；局部反事实后缀到Tc+1不能替代真实降落。持久检查服务已实际启动等待旧评价自然封口，然后才核原冻结、集成及执行当前主线全套检查；当前尚未集成或登记第12次。新完整运行还须实际双FS、完整功能/strict/评价/视频预算与原起点192h时钟准入。完整功能、原50ms严格运行和最终视频均未完成；原初态、seed、30秒、Source1e-9、39/42及全部物理门保持。以下旧记录按原时间与版本保留。


## 当前实际结果与执行范围（2026-11-09）

第9次完整功能FAIL及账本9条保留。认证预测消费者现保留原证书时刻、全部节点及原H，首次实际终端采用后固定第二次fresh确认证书；新增实际用证书审计及入口精确时钟配对。组件回归和534项Python检查通过，新消费者ELF已构建，Source库未变。新0—410帧生产器自然0，但独立读者因存储检查异常被中止，数学前缀尚未通过；两次独立读者均被存储监督中止，尚无新数学PASS；原失败保留，未来视频预算已归入实际EXT分区；新的独立读者已于2026-11-09 09:27 UTC从零启动，按359/400/410三个完整前缀顺序核验，本次0—359阶段已独立核验通过，360观测/187发布/51425完整当前P/205700端点证书/37400连续cell；该进程随后于12:23 UTC因HOME完整未来预算加scratch余量不足被中止，400未完成，无数学拒绝，359回执保留。显式EXT实际scratch布局已通过556项Python和六文件独审，原全部门与完整未来预算保持；第四次独立读者于13:21 UTC实际启动，随后执行会话失效且主机已无该进程，没有退出或数学封口记录，记为UNKNOWN_EXIT基础设施中断。第五次独立读者已于北京时间11月9日22:55由用户级持久服务实际启动，本次同序0—410已真实独立严格通过（411观测/234发布/64350完整P/257400端点/46800cell，另117784物理bin与1446320严格upper），读者自然退出0，同一服务真实OS退出证明及逐字节回执别名已封存；完整准入实测因原72h剩余时间不足而阻塞，墙钟与实际存储正在依据完整实测预算修复；旧359真实通过仍保留，完整降落未完成。运行器另修复旧48h常数拒绝已哈希72h授权时钟的问题，34项runner和当前538项Python实际通过，独立复审与准入候选代码检查已通过；完整准入仍待本次真实Source回执与实际资源预检。完整降落、同版50ms资格及最终真实状态视频均未完成。详见[SYSTEM当前事实](docs/reference/SYSTEM_OVERVIEW.md)及[NEXT剩余工作](docs/plans/NEXT_DEVELOPMENT_PLAN.md)。

以下完整保留先前文档及历史快照；其中旧的“当前”、运行中、预算、次数或暂停状态只适用记录当时，不覆盖本节。


## 当前进度：391前缀数学已封口，第9次STATIC运行中（2026-11-08）

完整620约束的359反例已先RED后GREEN，独立Fraction确认恢复后gap为 `1.939073901446875e-13`。velocity版保存输入0—359现已由Source生产端、完整独立reader、worker及外层实际自然exit0封口，核验360观测、187发布、51425完整当前P、205700端点证书及37400连续cell；原layout失败保留。87项C++、346项Python及三包791项属于第8次实际版本的既有验证，保留第8次原验证身份；本轮新版本自己的fresh结果另列。

第8次真实新轨迹中359也已通过完整receipt；随后390在完整664行原P上因严格POINT的原全局gap `1.0924334249706735e-9` 超门而停止。尚未进入ENTRY、终端NMPC或接触；原独立评价现已自然exit0并明确完整功能FAIL；root外层session55882也已实际自然EXIT1（tool chunk e33adb），不是仍在运行。Source390、proposed和upstream为FAIL；物理记录局部重算PASS但sampled contract为false，最小足端净空 `0.3393734999798726m`，终端NMPC命令0，捕获/首触/驻留未到达，strict为NOT_RUN。一次q-ray修正v2此前在build目录完成44项公有/旧C++及6项补充内部测试、完整P/Fraction和114/131/148/262/359/390回归；POINT v2及112GiB路由v2现已由root主线整合，22个预期成员SHA全部匹配；本轮NewP fresh构建、局部检查、Python及工作区四流程现已实际自然exit0（root sessions86098/75366/17317/95956）。当前87项observed C++全部无failure/error/skipped/disabled；7项数学CTest全0，其中44项demand C++、本次实际10条point与6条recovery记录的Fraction均通过。whole Python实际370项用时57.095秒、OK，actual PROPOSED reference另exit0；三包791项（47+711+33）错误/失败/跳过均0。本轮actual CodeReview现已PASS/findings[]（SHA `76fda3c4ef1049228fc88c3e23d64c42c594980d00f09309ef76a75fc4fb8cb8`，root实核152个已封成员一致）；代码与已封成员现冻结。修复版0—390（391观测）Source已由producer、完整独立reader及worker/supervisor自然0封口，root也已实际观察工具session61868自然EXIT0并封存observer。reader实际10122.189秒，独立核验391观测、216发布、59400完整当前P、237600端点证书及43200连续cell；receipt SHA `86871ad62f9a9a1b1167b58608d9f6b0c5df2893dafd85679d7da085ebcf9f61`，observer SHA `aecbe148e7d519f51b5a8f8ad87b05c7e5fc857a6f863eee611f3f01152f9b49`。这只授新Source前缀的数学结论，不替代完整任务或50ms资格。新preflight及assembly已实际通过，唯一Full9已在原账本登记第9次并真实运行（root工具session96539）。截至2026-11-08 17:25:25 UTC的只读快照，接近已实际ADOPT/commit至tick305/模型15.25秒，Source记录到tick307；ENTRY、PLAN及终端ADOPT均0。完整功能仍在运行且未经最终独立验收，strict及本次视频尚未执行。局部通过不替代新的完整任务、同版strict或实际视频。

本请求已授权必要的ROS-free离线修复和有依据重试；原七条账本及后续失败均保留，每份新预检仅授一次完整diagnostic，同版完整功能PASS后才可登记唯一strict。第8次实际scope仍为96GiB；第9次新112GiB反向路由已由实际哈希预检及assembly准入，预检SHA `a4c89ebe627314f0320ecb456f08acc41b9aaf3171ee615d84df3593d4d58012`，新48h截止为2026-11-10 15:44:06.365226 UTC。本次哈希预检授权112GiB，主监督及Source/receipt使用授权的112GiB配置；harness另有逐周期storage_budget.py CLI检查，仍采用默认96GiB，当前已见检查均PASS且未触限。因此不能称全链所有guard均为112GiB；当前96GiB检查未构成实际容量阻塞，112GiB准入与该额外门的差异保持记录。完整容量规划为EXT上的prefix7GiB、R上的full32GiB与build/report0.5GiB、EXT上的complete strict32292975200B、R上的视频/QA2GiB；原scratch及各FS free floor均2GiB，96MiB inflight/16MiB seal另计。以上是依据新391前缀实测重算的规划估计，不是未来字节上界；完整strict尚未准入，现有预算不能替代实际strict预检。原初态、seed、30s、baseline、观测/缺失及1e-9/50ms/39/42/物理门保持。 事实与SHA索引见[当前系统状态](docs/reference/SYSTEM_OVERVIEW.md)。

以下保留原历史记录；其中预算、次数上限与“当前”仅适用记录当时。

## 当前结果：第7次在359帧数值认证停止（2026-11-07）

第359帧失败机制已按原620约束精确复核：row382的候选越界约3.96e-18，但同帧既有参考点余量仅1.54e-16，导致MIX退缩2.83%。沿同一参考点即使精确计算，目标损失仍约7.62e-7，超过1e-9；旧262的残差紧化不能单独解决本例。原生单见证回放与独立Fraction核算一致；仅分析，未修改算法或新增闭环。详见[失败机制复核](docs/results/STORAGE_EXPANDED_STATIC_RUN.md#第359帧失败机制复核2026-11-07)。

用户明确要求扩大证据预算并重跑。新预检持久64GiB、scratch2GiB/free2GiB，固定24h截止北京时间11月8日11:24:59；原6条记录保留，账本7/7；本次在tick359/模型17.95秒因GLOBAL_ENDPOINT_NOT_TIGHT自然停止，独立评价已于北京时间15:56:10自然封口。按600候选/双倍帧大小及2GiB评价额外空间估算总62.69GiB；固定seed候选362时约44.95GiB。新完整隔离构建、67项C++、214项离线Python、三包791项和独立代码审查通过，完整数学证据经身份复核绑定到当前ELF，冻结版本ad3853ab。独立评价确认源/上游FAIL，17950步实际命令驱动物理回放PASS仅说明记录可重算；终端NMPC命令0、捕获/接触/驻留未到达，最终支脚离板2.952m。功能false、strict NOT_RUN；24.87秒新轨迹视频经关键帧、全段解码和数据SHA核验完成，4547冻结成员及原6条账本身份不变；原1e-9/50ms/物理门保持。详见[本次运行与视频](docs/results/STORAGE_EXPANDED_STATIC_RUN.md)，下方为历史记录。

## 当前结果：修复版第6次 STATIC 因存储预算停止（2026-11-07）

修复版已越过旧tick262故障，但本次在tick356、模型17.80秒触发16GiB总证据预算而自然停止（BLOCKED_STORAGE）。357次请求、183次发布经即时独立核验、356条native接近命令，终端NMPC命令0；最终支脚离板2.955m，捕获/首触/驻留未到达。完整独立评价在identity阶段被相同预算门阻塞，未执行物理重放；功能false、strict NOT_RUN。原五条FAIL保留、账本6/6，4,547冻结依赖身份不变；未追加运行。新24.7秒轨迹视频及全段解码/来源SHA检查完成，详见[本次结果与视频](docs/results/REPAIRED_STATIC_RUN.md)。67项C++、207项离线Python及三包791项检查通过。完整降落和真实50ms资格仍未验证；下方为历史记录。

## 当前入口更新（2026-11-06）

第262帧见证残差局部修复已通过固定完整P和独立Fraction核验，原1e-9门保持；实际Source前缀0—262同序重放已通过263观测/96发布，完整独立数学核验也已通过26400个当前P、246580份支持证书及19200个连续cell。相关回归及三包791项测试通过；原第5次功能FAIL及旧证据保持，第6次完整STATIC与actual-strict均未启动，尚不能确认完整降落。本轮授权为新预检起3小时、总证据12GiB，截止北京时间2026-11-06 21:01:18。详见[局部修复与证据](docs/results/OBSERVED_STATIC_WITNESS_REPAIR.md)。下方均为历史记录，后续范围以NEXT顶部为准。

## 上一轮入口记录（2026-11-05）

用户已明确批准追加唯一第5次完整STATIC，以及功能通过后的同版本actual-strict。新12GiB预检通过，截止北京时间2026-11-05 06:56:52；原账本已登记5/5，旧四次FAIL保留。提交2cfc575的准入门、149帧完整数学证据、新47+156 Python/63 C++及三包791测试、独立审查和完整版本封存均通过；第5次已在262帧按原1e-9门失败（竖直位置未来0.16秒端点差1.5714773171984775e-9），未到达终端控制/捕获/接触/驻留；原独立完整评价已自然封口，诊断complete=true、功能false、strict NOT_RUN；原始case和4,543冻结依赖身份一致，未触发时间/存储门。本轮按失败停止，不追加第6次或自动修复。见[本次验收记录](docs/results/OBSERVED_STATIC_FIFTH_ACCEPTANCE.md)，原数值/物理门保持，失败即停。

## 上一轮入口记录（2026-11-04）

本轮继续请求已落实为第148帧数值根因修复：精确中点冗余面不再误入基，原1e-9门及全部物理合同保持。旧输入0—148回放149请求、38ready、无失败，相关隔离测试和三个ROS包791项通过；完整前缀独立数学复核已通过149观测/38发布，新完整程序构建及32项局部集成测试通过，详见[本轮证据](docs/results/OBSERVED_STATIC_MIDPOINT_REPAIR.md)。完整任务账本仍4/4，未执行第5次或actual-strict，完整Goal未完成；新完整运行须明确追加尝试及重新起算预算。下方为保留的历史执行记录。

## 上一轮入口记录（2026-10-31）

第4次已实际执行，原账本现4/4，全部旧FAIL保留。新case的114/131独立通过，但148帧在原1e-9门下GLOBAL_ENDPOINT_NOT_TIGHT自然停止，未进入终端控制/接触；功能失败，actual-strict未准入。独立评价已自然封口，确认功能false、诊断complete=true；本轮按失败停止，不第5次、不自动修复重试。12GiB/6h授权未改变其它验收门，阶段Goal未完成。执行以 [NEXT](docs/plans/NEXT_DEVELOPMENT_PLAN.md) 顶部为准。

## 当前执行入口（2026-10-26 有界候选停止）

按[下一步计划的“有界的观测驱动离线闭环”](docs/plans/NEXT_DEVELOPMENT_PLAN.md)执行：复用既有控制/接触模块，最多两个完整算法候选，同时验收因果来源50 ms、真实消费窗口、当前状态可达性与命令实际采用；无有效机制或两轮失败即明确BLOCKED，不继续自动扩展局部审计。完整Goal仍未通过。新完整源报告全部native并保留原数值门，旧静态native60等实验门及其STOP只保留在原作用域，不再等待该口径确认。

当前状态为 **BLOCKED_ALGORITHM_DECISION / [[GOAL:BLOCKED]]**：已按原记录复核并停止工作集候选，剩余1个候选尚未准入，详见SYSTEM当前事实与NEXT剩余工作。恢复须先登记一个不同且完整收益可说明的机制，不自动重跑旧路线；已保存原型、CSV和失败证据。名义模块通过不能代替完整观测闭环。

以下段落保留历史事实；其中“最新/唯一当前入口/下一任务”均指记录当时，不得覆盖上面的当前入口。

2026-10-25最新：同次所属叶四行集位置核已执行并STOP直接发布。原275P/1100实际非负证书合法，但仅12/24组紧致、完整200cell窗口0ms；升沉最大间隙92.977mm，最小理想脚点预算65.395mm，原5mm门不改。三重轴乐观联合工作减少88.90/88.25/92.11%不能弥补窗口失败，不接源或补LP救门。两报告2011851B同SHA3bb3d7e6…089435，数学C++仅一次；两空树各9GTest/8Python、各734旧Python和原包791通过，20203B真实夹具/首次读者顺序错误/全部输入失败保留。见SYSTEM §14.187及[验证与证据](docs/results/CONTACT_OWNED_ROWSET_ENDPOINT_VALIDATION.md)。用户已明确新完整源按原求解器数值门和完整50ms验收、报告全部native，旧静态native60及STOP不改。唯一当前入口NEXT：推进不依赖失败行集直接发布的完整因果算法；source/adoptable/fullgoal=false，真实命令接触驻留恢复仍未验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：当前四系数收缩完整审计完成。原275目标/105486保留行、272完整pre/post P及1088返回全部核同；992公共owner返回逐非计时位型一致，补齐96次真实另流返回且不拼时钟。全部证书在收紧后的当前P仍有效，原574缓存/125native/1012pivot完整计入；三重轴必要认证下界537/732/442未超15%联合预算，只能UNKNOWN，不能称性能通过。两报告6177012B同SHAf425cca8…ead566，两复制各12新/722旧Python及原三包791全过；105275B真实完整夹具及全部失败保留，无新LP/producer/controller。见SYSTEM §14.186及[验证与证据](docs/results/CONTACT_CURRENT_CONTRACTION_SUPPORT_AUDIT_VALIDATION.md)。唯一当前入口NEXT：基于本次真实四行集核新的联合算法，不漏真实contract/native/逐pivot/P-RHS/初始化输出；完整源计数域澄清尚待答复，原门不改。原160ms理想窗、假定50ms后110ms和成本STOP不变，source/adoptable/fullgoal=false。完整50ms源及真实命令接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：完整查询/端点共同参考有限核验完成。原275P/105486行/1100+1088证明及全部时钟STOP重核；1100端点证书常数平移有效、C++与独立读者参考系数逐位同。原参考baseline/物理窗110/160ms，新共同参考95/160ms，假定50ms后仍110ms，没有再延长原160ms；仅换参考不减少q/族投影，完整性能路线STOP。两报告1973688B同SHA63f1b79b…9dfd1e，两空树各11GTest/17Python、各705旧回归及原三包791全过；15544B完整heave P/证明/边界夹具与全部错误保留，无新LP/完整producer/controller。原core85.295005/owner62.462777ms失败不变，source/adoptable/fullgoal=false。见SYSTEM §14.185及[验证与证据](docs/results/CONTACT_CAUSAL_QUERY_REFERENCE_PREFLIGHT_VALIDATION.md)。唯一当前任务见NEXT：先冻同时减少真实收缩与全局位置发现的完整原因果算法，不能省略cap/逐pivot/初始化/输出或把名义中心当实际状态。完整50ms源及真实命令接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：同方向已付证书生命周期审计完成并STOP。原12owner/251frame/47657记录、1929初始化step及全部286次owner超50ms保留；1088个过去返回在当前完整P证书有效，但123叶收缩提案弱化、149叶中性，不能推广缓存。两最终报告12125528B同SHA5f022e8b…6d28d、各18新Python及687旧回归、原三包791全过；44668B真实原P/过去证书反例及全部失败保留，无新LP/producer/controller。原160ms理想窗/假定50ms后110ms与core85.295005/owner62.462777ms STOP不变，真实源/交接/采用钟null，source/adoptable/fullgoal=false。见SYSTEM §14.184及[验证与证据](docs/results/CONTACT_CAUSAL_CERTIFICATE_LIFECYCLE_PREFLIGHT_VALIDATION.md)。唯一当前任务见NEXT：先写不预付旧current支持/参考的完整原因果查询与共同参考理论/构建合同，不继续复用变体或以局部机会拼源资格；完整真实命令接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：证书覆盖/收缩中性有限只读审计完成。固定最后位置族在全部272叶削弱乘积提案（80叶也削弱幅值），路线STOP；原已付严格L/族的合法先覆盖安排因缺拒绝证书和refresh账本为UNKNOWN。物理函数全span支配保留全部275模型/证明，完整200cell精确相等，三重轴构建+评估993/913/951过原25%工作门，仍为160ms理想窗/假定50ms后110ms，不能当实测速度或采用窗。两读者4439783B同SHA7c1e485e…9ab03a、各26新Python及661旧回归、原三包791全过；45416B真实原P反例和全部失败保留，无新LP/producer/controller。原core85.295005/owner62.462777ms成本STOP不变，source/adoptable/fullgoal=false。见SYSTEM §14.183及[验证与证据](docs/results/CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT_VALIDATION.md)。唯一当前任务见NEXT：核同方向已付证书的因果生命周期，先校行/坐标/版本/代次，不用归档λ预付新源或单块机会推广。完整50ms原因果源、真实命令可达可采用窗及接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：全轴位置唯一完整193事务已STOP。24组/1100端点/1088系数全部完成，原完整连续理想窗110→160ms、假定50ms后110ms；23native含12phase。数学通过但core85.295005ms/最长原owner62.462777ms未过25/10.290698，完整父334.442459ms。两独立报告同SHA8ddbc0a8…39ed9；两树38CTest/379GTest、交付23新Python/638旧回归及原791通过，25404B实际P成本FAIL夹具/全部原流输入失败基线保留。源/交接/采用钟null，原任务实际状态可达性未绑定，source/adoptable/fullgoal=false。见SYSTEM §14.182及[验证与证据](docs/results/CONTACT_GLOBAL_POSITION_PUBLICATION_VALIDATION.md)。唯一当前入口NEXT：先做已冻结证书覆盖/因果收缩中性/物理函数支配有限只读前置门，不重跑已STOP候选或盲接源/cal/controller；完整实际命令接触驻留恢复仍待验收。以下日期段均为历史索引。

2026-10-25历史：全局必要性/物理函数只读前置门完成。原275P/105486行不变，两个局部失败均被其它原owner严格L支配，24全局位置支持过原1e−9；本次完整200cell理想窗从110增至160ms，假定50ms后110ms。两报告463537B/同SHA4f07e46b…724685，原局部STOP及全部失败/输入/基线保留。两树各26新Python、42旧联合需求和570旧证书/源安全回归、原三包791通过；25324B真实P反例保留，无新LP/producer/controller。原193传感器里程计身份已核，但来自预设coasting，命令驱动原任务状态/可达性仍unknown；源/交接/采用钟null，source/adoptable/fullgoal=false。见SYSTEM §14.181及[验证与证据](docs/results/CONTACT_GLOBAL_PHYSICAL_PUBLICATION_PREFLIGHT_VALIDATION.md)。唯一当前任务见NEXT：执行已先冻全轴位置发布完整必要事务；完整因果50ms与真实命令接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：联合需求发布固定193事务已唯一执行并STOP。两个局部支持间隙未过原1e−9门；3566已记录证书有效，但仅844/1088系数，完整新200cell/窗口未执行。已执行失败前缀core58.507653ms/最长owner54.175026ms超25/10.290698，父315.730592ms；实际58native含33phase，完整协议native门仍null。两树36CTest/365GTest、最终42Python、各570旧回归及全仓791通过，24556B真实原P反例和所有原始流/失败/基线保留，CLI锁定不重跑。见SYSTEM §14.180及[验证与证据](docs/results/CONTACT_DEMAND_PUBLICATION_TRANSACTION_VALIDATION.md)。唯一当前任务NEXT：先做全局必要性/物理函数发布有限只读前置门；完整源50ms、可达可采用窗和实际命令接触驻留恢复仍未验收。

2026-10-25历史：联合需求发布的Frame::proposal无发现入口与原193 owner身份前置验收完成。原QR/完整负项展开/full rhs/box残差认证复用，族不足真实box回退；不调用LP/下界、不授tight/非空、不恢复失效，旧solve默认保持。275模型按原12分区元数据绑定，全部原流/输入散列核过。两树各35CTest/352GTest、15新Python、570旧证书/源安全回归及全仓791通过，旧默认合成对照全部非计时位型同。固定193完整窗口/成本事务尚未实现或运行；唯一当前任务见NEXT，源50ms、可达可采用窗与实际命令接触驻留恢复均未验收。见SYSTEM §14.179与[验证及证据](docs/results/CONTACT_DEMAND_PUBLICATION_PRIMITIVE_VALIDATION.md)。

2026-10-25历史：函数型支持前置门完成，原24组/617负项证明逐条核过，两报告同SHA48fe3adc…853d7。单独预计算C已有槽逆/QR缓存，不能再计准备收益；正部截取566项超原紧致性门、最大z 1.071m/roll 1.221rad。保留实际native业务时，即使其它支持免费，同次最乐观账本仍72.317491ms>50（非新运行/下界）。独立C/表示路线停止，未运行LP/源或昂贵原型。两树19新/48旧Python及全仓791通过，25456B真实反例/全部原输入失败基线与外置证据保留。见SYSTEM §14.178及[验证与证据](docs/results/CONTACT_FUNCTIONAL_SUPPORT_PREFLIGHT_VALIDATION.md)。唯一下一入口NEXT：直接实施已先冻联合需求发布完整窗口必要事务，改变实际发现/系数提案业务，尚未代码/实测；完整源50ms、及时可达可采用窗、真实命令接触驻留恢复仍未验收。

2026-10-25历史：36个支持界变宽的只读审计完成，原275P/105486行与截断基线不变，两独立目录报告逐字节同。36项均从旧稀疏证书转为完整后端证书，rhs贡献92.88%～99.90%；即使候选residual/padding免费，36项仍超原质量门。旧证书基27项严格KKT，9项不严格可行（最大系数空间违反3043.82），不能把请求numeric stop当作该证书最终基/可行点；所有上界仍有效，不推物理不可行。两树19新Python/23旧读者及全仓791通过，未启动LP/源；48788B三原P反例和所有失败/基线/原始输入/外置证据保留。见SYSTEM §14.177及[验证与证据](docs/results/CONTACT_SUPPORT_WIDENING_AUDIT_VALIDATION.md)。候选STOP不变，唯一下一入口NEXT：先完成面向完整时间窗的函数型非负支持证书理论/构建及完整工作量门，不再调旧warm/舍入或盲接源。完整源50ms、及时可达可采用窗口和真实命令接触驻留恢复仍未验收。

2026-10-25历史：当前P复验可行基回退唯一成对原语已STOP。候选2738查询/513native、完整649.204558ms>25；默认冷槽原CPU1s终止，2472完整记录后截断、完整总数/钟null。共同前缀36个新U超原1e−9质量门，全部5210完整记录的原行证书有效仍不能称成功。两树35CTest/340GTest、14新Python、24旧模块各570项及全仓791通过；16384B实际原P反例与全部截断/失败/输入/旧baseline/外置证据保留，默认false/原solver/物理/GT边界保持。见SYSTEM §14.176及[验证与证据](docs/results/CONTACT_FEASIBLE_BASIS_PRIMAL_FALLBACK_VALIDATION.md)。唯一后续入口NEXT：先做已冻支持界变宽有限只读根因审计，禁止重跑或调该候选。完整源50ms、及时可达可采用连续窗和真实命令接触驻留恢复的完整目标仍未验收。

2026-10-25历史：有限原因果成本诊断完成，原251/47657数值事件/275P同一，两报告逐字节同；当前1650查询/165native、系数1088/125native已分清。插桩关键分区support52.792770ms本身>50，日志与后续传输全免费仍60.764018ms，停止日志/表示/准备分配微优化；原源与诊断CLI继续STOP，不拿本次92.502072ms对旧95.515614ms推加速。两树21CTest/206GTest、最终24Python、旧9模块与全仓791通过，所有初始化/慢帧/失败/输入/证据保留。见SYSTEM §14.175及[验证与证据](docs/results/CONTACT_CAUSAL_COST_DIAGNOSTIC_VALIDATION.md)。唯一下一入口NEXT：实施先冻的当前P复验可行基原始回退必要原语；原Session已有warm，只有经完整P核验后才选既有primal接口，尚未代码/实测。完整源50ms、新可达采用连续窗、实际命令接触驻留恢复及完整目标未验收。

2026-10-25历史：原因果工作只读审计完成，47657记录/275P/3012分区帧及全部1929初始化步骤闭合，两报告逐字节同。原193最后roll分区95.515614ms>50，新方向未请求；精确支持义务为1650当前+1088系数=2738，96次系数无cap变化，aggregate native分项仍未知，不能把差值当热点或拼接另一事务。两树20Python、13旧读者/11旧源安全门及全仓791通过，未改共享C++或启动源/solver；历史2个附属文件身份缺口及读者首轮schema失败完整留证。见SYSTEM §14.174及[验证与证据](docs/results/CONTACT_CAUSAL_WORK_REQUIREMENT_AUDIT_VALIDATION.md)。性能推广仍STOP，唯一下一入口NEXT：实施已先冻的一次有界成本诊断，分离支持/构造/同步输出，尚未实现/执行；完整源50ms、新可达采用窗、实际命令接触驻留恢复及总目标仍未验收。

2026-10-25历史：原支持工作区复用唯一完整core25.346905ms>25失败并STOP/CLI锁定，726非计时字段/类型/binary64及24/1100/550、617负项证明、upper77/native26保持。原残差堆分配确已消除，但不能据此授成本资格；不调容量/容器/Eigen/线程/门或重跑。两树34CTest/332GTest、新47Python、13旧读者/11旧源安全门及全仓791零错误失败跳过，446个C++/CMake实际后全部同，2764B失败夹具和全部证据保留。见SYSTEM §14.173及[验证与证据](docs/results/CONTACT_SUPPORT_WORKSPACE_EXECUTION_VALIDATION.md)。唯一下一入口NEXT：直接实施已先冻原因果必要工作只读审计，停止这条微优化路线；尚未实现/执行，不拼接不同实际时钟、不盲接完整源/cal/controller。原源50ms/新及时可达采用窗/真实命令接触驻留恢复与完整goal仍未验收。

2026-10-25历史：零邻点异常状态等价候选唯一完整core27.268933ms>25失败，固定候选STOP/CLI锁定；原726非计时字段/类型/binary64及24/1100/550、617负项证明、upper77/native26保持。两树34CTest/327GTest、新47Python、13旧读者/11旧源安全门及全仓791零错误失败跳过通过。失败原语仅本实验根显式编译启用，默认neighbor汇编及原owned probe整个ELF与3848039相同，未推广到默认路径、未重跑实际挑样本。见SYSTEM §14.172及[验证与证据](docs/results/CONTACT_ZERO_NEIGHBOR_EXECUTION_VALIDATION.md)。唯一下一入口NEXT：实施已先冻的原支持临时工作区复用合同，保留所有数学次序和缓存独立所有权，尚未代码/实测；分配请求计数不是耗时或25ms承诺。原完整源50ms/新可达采用窗/真实命令接触驻留恢复及完整goal未验收，全部失败/输入/基线/外置证据保留。

2026-10-25历史：const拥有快照/原200cell参考重叠唯一执行已完成，726非计时字段/类型/binary64全同，原24/1100/550、617负项证明及upper77/native26保持；完整core36.843101→26.455644ms仍>25，固定组合STOP/CLI锁定，不调共享/安排/线程/精度重测。两树33CTest/324GTest、新42Python、12旧读者/11旧源及全仓791零跳过通过，默认副本隔离、强拥有/错对象/空控制块拒绝与失败前缀保持，生产不改。见SYSTEM §14.171及[验证与证据](docs/results/CONTACT_OWNED_OVERLAP_EXECUTION_VALIDATION.md)。下一只NEXT直接实施已冻结零邻点异常状态等价原语合同，尚未代码/实测，不用操作计数授成本通过。原完整源50ms/新可达采用窗/真实命令接触驻留恢复及完整goal未验收，全部失败/输入/基线/外置证据保留。

2026-10-25历史：原族子矩阵只读审计确认每owner内7530个可能矩阵全部逐位不同，恰等于原实际分解数，精确复用上限0，冻结必要门失败，方向STOP/CLI锁定，不实现/调QR缓存。两复制独立reader同一报告；两树43新/39旧Python、32CTest/311GTest及全仓791零跳过通过，C++/生产未改，原输入/失败/证据全保留。见SYSTEM §14.170及[结果与证据](docs/results/CONTACT_FACTOR_GEOMETRY_AUDIT_VALIDATION.md)。下一只NEXT：实施已冻结的const拥有快照/独立原200cell参考重叠有限合同，再按原完整25/450门和726非计时逐位同验收；当前尚未实施或实测，原core仍36.843101ms>25，不能用机会账本报通过。完整源50ms/及时可达采用窗/真实命令接触驻留恢复与完整goal未验收。

2026-10-25历史：原行证书的逐位等价执行已完成，726记录全部非计时字段/类型/binary64位型与c5e6a33一致，保留617负项证明、upper77/native26及同cell4.992745mm。完整core44.690140→36.843101ms仍>25，固定组合STOP/CLI锁定，不调实现/参数重测或接完整源/cal/controller；全输入/失败/证据保留。两树32CTest/311GTest、新39Python、旧10读者/11模块及全仓791零跳过通过，Backend/solver/生产保持。见SYSTEM §14.169及[结果与证据](docs/results/CONTACT_EQUIVALENT_EXECUTION_VALIDATION.md)。唯一下一入口NEXT：依据完整成本账本先核不可变P拥有/复制、原分解与必要日志的工作图和可消除义务，冻结有足够完整成本空间的下一合同后才实现；不缩误差球/借档案/省必要输出。新完整窗/原因果源50ms/真实命令接触驻留恢复及完整goal未验收。

2026-10-25历史：原行族非负展开617个最终证明有效，upper173→77/native40→26，原24/1100/550和同cell4.992745mm过门，但完整core44.690140ms>25，固定执行STOP/入口锁定，不调数学参数重测或接完整源/cal/controller。两树31CTest/307GTest、新27Python、旧9读者/11模块及全仓791零跳过通过，默认旧门/Backend/solver/生产保持。见SYSTEM §14.168及[结果与证据](docs/results/CONTACT_COMPLETED_ORIGINAL_FAMILY_VALIDATION.md)。唯一下一入口NEXT为保持数值与原证明义务的执行成本合同，不能缩误差球/借档案/省必要输出；全部证据与原物理GT及离线门保持，新完整窗/原因果源50ms/真实命令接触驻留恢复及完整goal未验收。

2026-10-24历史：原275模型的六轴物理插值必要试验完成，24组/1100端点/550连续证明经两复制独立读者核验；同参考本cell预算5.896604→4.992745mm，通过原5mm必要几何门。但完整事务64.759ms>25ms、全部线程收齐50.393ms，固定候选按成本STOP，不重跑或搜索并发参数。两树24CTest/233GTest、新20/旧读者27Python、旧11模块及全仓791通过，原始流/迟到夹具/全部证据保留。见SYSTEM §14.160及[结果与证据](docs/results/CONTACT_PHYSICAL_INTERPOLATION_VALIDATION.md)；唯一下一入口NEXT，先解决完整数值事务重复计算。新完整窗口、50ms因果源与真实命令接触驻留/恢复仍未验收，完整离线目标ACTIVE。

2026-10-24历史：原193完整94个z叶的固定联合未来原行弦证书已完成一次实际试验。376端点/188连续证明经两复制独立读者核验正确，但连续间隙53.80/10.14µm、六轴本cell预算5.0393mm、临界算子50.647ms未过预冻50µm/5mm/25ms门，固定候选STOP；完整外层140.204ms仅局部记录，不是源50ms资格。两树23CTest/221GTest/新27Python、旧11模块及全仓791通过，原始流/失败夹具/全部证据保留，重跑入口锁定。见SYSTEM §14.159及[结果与证据](docs/results/CONTACT_CONTINUOUS_ROW_CHORD_VALIDATION.md)。只读归因证明固定其余五轴旧盒时预算线性下限5.009716mm，Frame事务29.589ms已超25ms；下一只从NEXT制定同时改善其余轴联合包络和全事务成本的合同；新完整窗/实际采用/命令接触驻留及完整离线目标仍未完成。

2026-10-24历史：共享严格见证选择已修正，原单叶新冷pair完整证书gap1.44e−11，内部2.18ms/完整外层33.20ms通过根因子事务门；不等于完整源50ms。只读原z94叶/564证书及200cell进一步证明固定当前边际Taylor/旧参考的乐观窗口上限仅140ms<160，后续须保留联合未来相关性。两树22CTest/213GTest/新21Python、旧源安全回归及全仓791通过；旧FAIL/全部证据保持，新pair锁定不重测。见SYSTEM §14.158及[结果与证据](docs/results/CONTACT_CURRENT_WITNESS_CHOICE_VALIDATION.md)；唯一下一入口NEXT，完整离线接触驻留目标仍ACTIVE。

2026-10-24历史：原193完整275模型的固定整类当前查询完成32/36组、1294/1650义务；独立Fraction与整数证书核验通过，pitch正p组紧致性失败后STOP。已定位本次已付native严格点被较差数值提案遮蔽，后置诊断不改原FAIL。z单轴66.22ms已超25ms门，父汇总TypeError及缺失实际交付时钟保持；仅修合成父路径，不重跑原输入。旧200cell仍110ms，没有候选完整新窗/源或命令接触成功。两树21CTest/204GTest/新20Python、旧安全回归及全仓791通过，证据全部保留。见SYSTEM §14.157及[结果与证据](docs/results/CONTACT_CURRENT_COHORT_SUPPORT_VALIDATION.md)；唯一下一入口NEXT，先修已定位见证选择，完整离线目标仍ACTIVE。

2026-10-24历史：原193六状态筛选模型/132真实请求的有限原生审计完成；准备1.549169ms，仅占原生47.236370ms的3.2796%，未过预冻20%优先门，停止allocation-only推广，未增加缓存或重跑source。132全原行证书/原严格点经Fraction与独立整数有理算术通过；对固定L的1e−9检查94/132，不能称新紧窗。两树原native7 GTest/新16 Python及全仓791通过，原C++/约束/profile不改。完整源、可采用可达窗与命令接触驻留仍未完成。见SYSTEM §14.156及[结果与证据](docs/results/CONTACT_NATIVE_RESOURCE_AUDIT_VALIDATION.md)。唯一下一入口NEXT；全部旧输入/失败/冻结基准/原始流及离线禁令保持。

历史证据（2026-10-23）：固定连续原始支持候选因独立紧致性117/120停止，三个真实回退反例保留；完整源50ms和观测命令驱动接触驻留仍未通过。当前任务只从NEXT开头进入，事实见SYSTEM §14.132及[验证与停止原因](docs/results/CONTACT_CAUSAL_JOINT_SUPPORT_VALIDATION.md)。以下为历史证据。

2026-10-19当前：原193联合Bernstein诊断的完整独立数学、后置1203行GT及隔离冷重放通过，33 C++/15 Python通过；但窗口改善失败，交集仍110ms、旧源延迟286.453596ms后剩余0。固定原型按预定规则停止，不搜索阶数/分段。真实新方向的当前稀疏基乘子失去非负性是一个已定位原因，并非物理不兼容证明。见[负结果与证据](docs/results/CONTACT_BERNSTEIN_DEVELOPMENT_PROBE_VALIDATION.md)及对应REPLAY。H0/源与完整离线门仍FAIL，完整控制/接触、未见controller、完整50ms和公平矩阵待验收；无stage/commit/push。

2026-10-19最新：固定坐标追加基础3005帧/27384面/2160支持独立通过；29 C++/4 Python、原16080非时间同一、全冷重放通过。354 base含vendor与metadata实际恢复按CONTACT_INCREMENTAL_HALFSPACE_SOURCE_EVIDENCE_INDEX；全部作业终态。根叶最小z宽146.727mm，未达可用窗口，H0；下一步完整频率森林/局部收紧及实际窗口/控制接触，Goal ACTIVE，无stage/commit/push。

2026-10-19最新：原生连续误差包络20原/冷、4000 cell/72000区间独立通过；6 C++/5 Python及相关回归通过，完整200区间热mean .573ms、首次含构造max9.130ms。176 base与metadata实际恢复按CONTACT_NATIVE_CONTINUOUS_ENVELOPE_EVIDENCE_INDEX；原/冷作业均终态。仅数学算子，H0，完整增量源/实际窗口与观测控制接触、未见/公平/完整时限仍待验收，Goal ACTIVE。仅207个可重建.o/.a缓存回收，原输入/FAIL/可执行/档案保持；无stage/commit/push。

2026-10-19当前：状态相关原生gap收紧原/冷8060构造姿态、32240足区间80位及完整39/42独立验证通过；未改分量逐值同一。7新C++/5Python及原回归通过，构造对齐全约束可行3835→4101，20增高状态仍拒绝。不是实际窗口/执行轨迹；source批7/40>50ms保持，增量源/联合消费接线/完整闭环仍H0，Goal ACTIVE。见[验证](docs/results/CONTACT_NATIVE_GAP_TIGHTENING_VALIDATION.md)。

2026-10-19极值诊断：40精确可行外点均违反原频率乘积关系，对应原谐波候选均不满足原观测噪声；严格混合最多影响未来值28nm。6单元/父19、恢复源40与独立重放通过，支持下一步数据认证的局部系数收紧。见[验证](docs/results/CONTACT_HARMONIC_SUPPORT_REALIZABILITY_VALIDATION.md)。当前仍无完整源/窗口/执行资格，Goal ACTIVE/H0。

2026-10-18策略审计：五条原30s恢复任务的3000周期已从档案恢复核验，原下降内核10个case/2492行独立通过，11项相关测试通过。续接原4.79–5.08m参考即使连续允许下降仍需12.05–12.65s，均晚于下一实际恢复；旧harness无窗口/NMPC调用。此为旧策略局限，非物理不可能；新联合集合与可达proposed接近仍待完成，Goal ACTIVE。见[验证](docs/results/CONTACT_MISSION_POLICY_AUDIT_VALIDATION.md)。

2026-10-18最新：因果6DoF相对谐波候选完成10项C++/15项Python、相关5+4、3005帧独立数学及冷重放；局部有效预测mean7.173ms/max12.532ms，但原5mm捕获开发门FAIL。全部2426个origin的精确定义proxy及54966导出点已有独立必要排除，这不是观测物理不可能；H0，未开新cal/test/controller/plant。见[验证](docs/results/CONTACT_CAUSAL_HARMONIC_RELATIVE_VALIDATION.md)，完整Goal ACTIVE。

2026-10-18最新：条件谐波连续0..1s包络原20例已独立通过4,000cell/4,020字段/8,020GT；恢复源码空目录重建20个payload均逐字节同一。构造20/20超50ms，原20前缀在30s内static/heave仍无理想预算cell，H0、无实际窗口/控制资格。见[当前验证](docs/results/CONTACT_HARMONIC_CONTINUOUS_ENVELOPE_VALIDATION.md)，完整Goal ACTIVE。

2026-10-18当前：原旋转cube状态相关集合20例/60预测已独立通过，仍有50个导出位置球×姿态球必然无法满足原脚点gap约束。此为表示损失证据，未证明观测物理不可能；集合更新20/20超50ms，H0，无实际窗口或闭环资格。见[当前验证](docs/results/CONTACT_STATE_DEPENDENT_ROTATION_ENCLOSURE_VALIDATION.md)及[必要排除](docs/results/CONTACT_PRODUCT_BALL_CAPTURE_OBSTRUCTION_VALIDATION.md)，完整Goal ACTIVE。

2026-10-18离线续接：原20例58,304节点/精确支持/70位与新中心60项GT已独立通过，五scene三时域开发门通过，static50ms球4.627mm；旧5.547mm FAIL保持。长提前量/姿态联合预算、连续源与实时仍未验收，H0，无窗口或闭环资格；原集合计算数十至数百秒，50ms未过。见[当前记录](docs/results/CONTACT_HARMONIC_CAPTURE_CENTER_VALIDATION.md)，完整目标保持ACTIVE。

2026-10-18恢复离线开发：原20个LP数值失败已逐例复现、保存矩阵并在同模型下修复，独立有理数/70位核验通过。原强制深度枚举另有确定预算障碍（静态需65535节点>8191），实际原输入仍BUDGET_EXHAUSTED，5mm与完整闭环尚未验收。下一步改进保留全频率覆盖的集合求界；旧失败/球/门保持，GOAL ACTIVE。见[数值资格报告](docs/results/CONTACT_HARMONIC_NUMERICAL_QUALIFICATION_VALIDATION.md)。

2026-10-18最新：新g=.005派生源已通过离线条件H1资格接线；原Producer仍H0。两构建完整3005开发帧/恢复独立重放、相关105项及全新工作区791项通过。Runtime/执行资格和完整接触链仍为空，原5mm/全部FAIL不变，GOAL ACTIVE。见[报告](docs/results/CONTACT_SELECTED_SOURCE_QUALIFICATION_VALIDATION.md)。
2026-10-18最新：新g=.005的495cal+500test及独立raw审计全完成，五scene均100/100覆盖/支持通过；完整两构建1195990帧成本账本已实际恢复核验。仍H0/未登记，原5mm与完整窗口/NMPC/接触链未闭合。GOAL ACTIVE。见[报告](docs/results/CONTACT_SOURCE_TIMING_LEDGER_VALIDATION.md)。
2026-10-18最新离线：新g=.005连续条件包络完成两构建、完整3005开发帧及封存后独立重放；H0/未登记，固定500测试仍在4路并行。新球仍大于原5mm必要半径，完整窗口/NMPC/接触及未见/非对齐/完整上游未完成，GOAL ACTIVE。见[报告](docs/results/CONTACT_PROCESS_NOISE_CONTINUOUS_ENVELOPE_VALIDATION.md)。
2026-10-16最新：冻结Singer完成全新495cal，封存artifact后才生成500独立test，五场景均100/100 joint inside；995轨迹两实际构建、完整literal封存/实际恢复/独立重放通过。位置球future最小49.23mm，仍超过原5mm必要半径门，源未登记/H0，未见controller及完整链路未完成。所有FAIL/门/禁令保持，GOAL ACTIVE。见[报告](docs/results/CONTACT_SINGER_JOINT_CALIBRATION_VALIDATION.md)。

2026-10-16最新：只消费对齐观测的Singer生产者及201连续均值完成两最终8项测试/同原3005帧与独立恢复重放；57267粗点同冻结模型、548127密点独立差≤2.23e−16，输出溢出固定反例已修复并保留FAIL。新cal/test协议和controller保留seed冻结，尚未生成，H0/条件数学，未接控制。原球/FAIL/禁令保持，GOAL ACTIVE。见[报告](docs/results/CONTACT_SINGER_PREDICTION_SOURCE_VALIDATION.md)。

2026-10-16最新：原五development/原接纳下六个因果平移KF对照完成两隔离构建和独立完整恢复重放；纯CA拒绝，Singer按事前四通道门及排序锁T=.25s，50ms/1s位置max21.72/65.71mm（原28.06/239.58）。仅均值开发通过，H0/NOT_CALIBRATED，未启动新cal/test或控制；原球/全部FAIL/禁令保持，GOAL ACTIVE。见[验证报告](docs/results/CONTACT_SINGER_TRANSLATION_MODEL_VALIDATION.md)。

2026-10-16最新离线：相同KF位置历史、仅改截距的单因素对照完成两套3005开发帧/完整恢复独立重算，原v/a/姿态保持，但50ms/1s位置max32.016/243.852mm均劣于原28.056/239.576mm，按事前门拒绝。原模型/球/控制/全部FAIL保持，候选H0，GOAL ACTIVE。见[报告](docs/results/CONTACT_FILTERED_INTERCEPT_ABLATION_VALIDATION.md)。

2026-10-16最新离线：独立物理接触合同已事前冻结并从原5m完整重跑；新窗内首触仍反弹，连续驻留上限72.3ms<100ms，仍FAIL。新旧完整独立重积分、两套边界/数学回归与隔离3包791 tests通过；新视频回放该失败。旧捕获门/全部FAIL不变；续控修复及连续正证书仍待完成，GOAL ACTIVE。见[报告](docs/results/CONTACT_PHYSICAL_CONTACT_CONTRACT_VALIDATION.md)。

2026-10-16最新离线：原实际轨迹新增独立逐内部点驻留否定，上限81.395ms<100ms；原接触/反弹/82ms FAIL保持。原27 fixture完整实际/独立重放和两套边界回归通过，隔离3包791 tests通过。用户已批准保留旧捕获门、另建物理接触合同；新阶段及连续正资格待实现。GOAL ACTIVE，禁令保持。见[报告](docs/results/CONTACT_CONTINUOUS_DWELL_EXCLUSION_VALIDATION.md)。

2026-10-16最新离线：首触所在宏步的驻留累计已扣除接触前时长；三个C++调用者与两Python读者统一。4项时间+原3数学+原5控制边界及15550原步独立/空目录复现留证；原82ms驻留FAIL保持，连续驻留与完整controller回归未资格。GOAL ACTIVE。见[报告](docs/results/CONTACT_EVENT_SPLIT_DWELL_TIMING_VALIDATION.md)。

2026-10-16前轮离线：静态/FULL显式已知源从原5m初态的真实采用命令已推进到首次代理接触与反弹，但原Tc外接触、最长采样驻留82ms<100ms，主任务及空目录复现均FAIL；完整恢复独立物理、h/h2/h4和5+3边界/数学回归留证。不是观测域着陆闭环或着陆成功；原门/参数/全部FAIL及禁令保持，GOAL ACTIVE。见[报告](docs/results/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_VALIDATION.md)。

2026-10-16前轮离线：观测6DoF估计、预测和连续球已进入实际周期；五原30s轨迹同父独立数学，3000决策/事件与plant末尾max=11.459/11.817ms、0miss，空目录复现与完整恢复独立检查通过。一般机会已生成但原鲁棒捕获必要集仍空，无owner/NMPC/触地；像素上游、非对齐、未见和接触链仍未完成。原禁令/FAIL/dirty/暂存保持，GOAL ACTIVE。见[报告](docs/results/CONTACT_STREAMED_OBSERVATION_PROCESSING_VALIDATION.md)。

2026-10-16前轮粗恢复记录：五原development任务已连续30s完成GNSS粗恢复和视觉续接，30960实际步、313次续接后视觉采用；最终3000决策API周期max13.192227ms、0超时，独立重放/完整恢复留证。仅接触前功能回归，无一般终端窗口/NMPC/触地；未见controller、非对齐与完整上游、连续/执行资格和first-touch驻留仍待闭合。禁令/原FAIL/dirty与sole staged保持，GOAL ACTIVE。见[报告](docs/results/CONTACT_OBSERVED_COARSE_RECOVERY_VALIDATION.md)。

2026-10-16共同矩阵记录：同一源码共同约束三成本144任务完成实际/独立重放，1500 Bound、51181周期0超时；原四目标/IMPACT私有历史、原121及一致线程环境九恢复、33/571/604 C++包回归通过。已见开发scope、未触地；观测粗恢复/未见controller/异步与上游计时/实际first-touch驻留仍待闭合。旧消融、所有FAIL、dirty/sole staged与运行禁令保持，GOAL ACTIVE。见[记录](docs/results/CONTACT_REFERENCE_TRANSPORT_COMMON_VALIDATION.md)和[索引](docs/results/CONTACT_REFERENCE_TRANSPORT_COMMON_EVIDENCE_INDEX.json)。

2026-10-15前轮：共同约束原121有序输入117 Bound/4独立必要排除，0数值失败、0 API超时；原N9/N8以16.817/80.802mm必要分离且0backend，原117 witness逐项保持。当前IMPACT原297周期0miss、tick272完整22.619ms；无触地，完整离线GOAL ACTIVE。见[报告](docs/results/CONTACT_SLEW_COUPLED_CAPTURE_VALIDATION.md)和[当前索引](docs/results/CONTACT_SLEW_COUPLED_CAPTURE_EVIDENCE_INDEX.json)。全部禁令、原FAIL、dirty和暂存保持。

2026-10-15前轮：旧20项拒绝已核实为明确inner约束消融的正确外门负结果；新增共同约束cost-only口径，原121有序重放116 Bound、4数值失败、1必要排除，含929.915ms超时。独立重放及12相关回归通过；旧FAIL不覆盖，完整矩阵/观测恢复/首次接触仍待验收，GOAL ACTIVE。见[报告](docs/results/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_VALIDATION.md)和[证据索引](docs/results/CONTACT_COMMON_CONSTRAINT_OBJECTIVES_EVIDENCE_INDEX.json)。


2026-10-15：冻结IMPACT A-PRED COMBINED tick272确认请求在原actual previous/donor历史下从3次求解减为1次，完整周期22.825613ms；该任务297周期max48.162693ms、0miss。原负gap请求通过，仍5 raw4及20原门拒绝；完整离线未ACHIEVED，未触地且全部运行禁令保持。见[报告](docs/results/CONTACT_FROZEN_CONFIRMATION_VALIDATION.md)。

2026-10-12：50ms延迟与两次显式合成机会的连续恢复已集成；原五场景各完整1.9s，合计1,985实际小步/85 terminal及85 native采用，新12/12与独立2/2通过。默认false相邻验证history及同请求全步收紧通过原失败请求，原门/失败/冻结基线保持；原NMPC22、默认delay11/2、zero轨迹10文件字节一致、包571/33通过。没有实际触地，真实H0/WCET未qualified。见[报告](docs/results/CONTACT_OPPORTUNITY_RECOVERY_VALIDATION.md)。


2026-10-12：已实现50ms已采用控制前缀及同source未来N19候选，新10/10与独立2/2通过，55前缀/550步/5,500联合端点核验；原五场景实际轨迹/native字节相同，NMPC22与包571/33回归通过。没有新控制采用或plant推进；pending/receipt与完整带延迟任务尚待接入，原失败及禁令保持。见[最新报告](docs/results/CONTACT_DELAY_PREFIX_VALIDATION.md)。

2026-10-12五原场景完整连续恢复及重新COMMIT通过：每场景1.95s/18条重采用terminal，合计2,040实际子区间、路径样本违反0；新8/8与独立2/2通过，原策略/window/NMPC回归保持。新增增量预留只收紧下界且默认false，首个TRANSLATION冻结请求原数据通过；原cold26/native double/reset及50ms失败保留。没有触地，真实H0/运行禁令保持。见[最新报告](docs/results/CONTACT_RECOVERY_SCENES_VALIDATION.md)。

2026-10-12显式候选余量构造通过原10个冻结失败请求与完整恢复重新COMMIT：实际18条终端命令、完整1.95s、19/19新测试及独立复核通过；原window12/NMPC22/包571/33回归通过。默认构造不变；原名义恢复/native double/reset及50ms失败保留。足端仍正gap约9.736mm，没有触地，真实H0/运行禁令保持。见[最新报告](docs/results/CONTACT_CANDIDATE_RESERVATION_VALIDATION.md)。

2026-10-12连续恢复空窗/原生恢复已核验：20ms重放旧已采用命令，实际爬升51.868mm后才返回WAIT，完整连续1.45s、304子步且路径违反0；10次重规划数值收敛但robust coverage全部拒绝，成功重新COMMIT验收FAIL保留（4/5 GTest，完整CTest14/17、exit8）。原window12/NMPC22/包571/33回归通过，真实H0/运行禁令保持；软件重放不证明真实PX4切换。见[报告](docs/results/CONTACT_RECOVERY_HANDOVER_VALIDATION.md)。

2026-10-11已实现校准评分前数据分离守门：拒绝跨集合复制Bag、已登记使用数据及hash/身份污染；新15个单测、原10个校准单测、两个CTest及包571/33回归通过。仅合成metadata/mocked样本，真实新校准未进行、H0。冷实例/native double/50ms旧FAIL与运行禁令保留。见[报告](docs/results/PREDICTION_DATASET_SEPARATION_VALIDATION.md)。


2026-10-11新增冻结源码Rule/Relative/PIRMPC离线桥接与central p/v/a杆臂转换：15段完整2s、600次native调用/6000步独立重放通过；相关math、原窗口12/12、NMPC22/22、包571/33回归通过。新bridge7/8：reset后与新实例的1e-9门失败，独立原类复现同1.029e-6差异；该门和原native double FAIL均保留，整体未qualified。完整任务公平比较/实际触地未完成，runtime/formal=false、真实H0，禁令保持。见[本轮报告](docs/results/CONTACT_FROZEN_BASELINE_BRIDGE_VALIDATION.md)。


2026-10-11原生PX4离线执行适配已应用实际仓库并从空目录复现：9/9 GTest、四段完整2s/1,600步动力学重放通过；新增float32独立参考334条通过，最大差2.384e-7。原double门仍有23条rate超限，完整CTest为2/3、exit8，整体未qualified。审批通道已恢复，未stage/commit/push；冻结基线、公平对照、实际采用与接触验收仍未完成。runtime/formal=false、真实H0，禁令保持。见[本轮报告](docs/results/CONTACT_NATIVE_EXECUTION_VALIDATION.md)。


2026-10-11新增离线能力 **CONTACT_WINDOW_MULTI_OPPORTUNITY_OFFLINE_PROTOCOL_VERIFIED**：五原场景实际多T搜索/固定T全1s、有限WAIT/候选漏列错失audit、人工/OOD/耗尽零推进已验证。新7/7、完整12/12（200 GTest）、原NMPC22及AGENTS symlink包565/33通过。168实际区间/1,680小步含112终端命令和20独立恢复命令；恢复检查点实际上升88.122mm，切换空窗未模拟，实际touch0。完整API max52.576ms，50ms miss1/153（旧56.582ms记录保留）；runtime/formal=false、真实H0、禁令保持。下一步公平冻结baseline/必要消融与不间断恢复切换/再规划。见[本轮报告](docs/results/CONTACT_WINDOW_OFFLINE_PROTOCOL_VALIDATION.md)。

以下为此前各轮证据；当前未完成工作统一见NEXT §10。

2026-10-11新增离线能力 **CONTACT_WINDOW_TASK_OFFLINE_PRECONTACT_VERIFIED**：有限实际候选搜索、同T迟滞/固定T重求解和WAIT/COMMIT/RECOVER/ABORT已实现；规划与原owner请求/反馈/首命令资格分开，失败清history/无命令。22/22新测试、10/10完整门、原NMPC22门及安全包565/33通过。五场景实际完整1s各20周期（2独立保持+18终端命令），不可达0命令/plant；独立1,000实际样本/解析重放通过，实际足端gap仍正，未触地。完整API max50.289ms，50ms错期1/101；runtime/formal=false、真实H=0，禁令保持。下一步多机会/窗口内外/错失/恢复完整物理任务、冻结baseline公平比较及必要消融。见[本轮报告](docs/results/CONTACT_WINDOW_TASK_VALIDATION.md)。

以下为此前各轮证据；当前未完成工作统一见NEXT §10。

2026-10-11新增离线能力 **CONTACT_TERMINAL_REQUEST_BOUND_WITNESSES_VERIFIED**：必要可达性筛选与同request/result/T/source/当前执行集合绑定已实现，类只接受自己的实际solve，失败清witness/history，无command/plant。23/23新GTest（22主入口+1相邻history补充）、6/6独立门、原NMPC22/22及包级565/565回归通过；400 Decimal可达球、8,000解析capture draw验证通过。同source两个不同T实际请求通过，原保守ROLL、large球及solver失败继续拒绝，未放宽门。尚无窗口四态任务或真实PX4/触地资格；下一步为有限opportunity选择与完整四态离线链。runtime/formal=false、真实H=0，运行禁令保持。见[本轮报告](docs/results/CONTACT_TERMINAL_CANDIDATE_VALIDATION.md)。

以下保留此前证据；当前下一任务见NEXT §10。

2026-10-11新增离线能力 **CONTACT_CANDIDATE_ROLLOUT_NUMERICAL_WITNESSES_VERIFIED**：从当前state重积分完整held controls并传播p/v/SO3联合球，密集预测来自新显式known-synthetic协议，未读取actual未来state。18/18新GTest、6/6独立CTest、包级565/565 GTest与33/33 CTest通过；9,920联合draw、300单调与58,240步Decimal/解析参考通过。原五可行场景每个request在零/小球下的新完整后缀witness正余量通过，大球全拒绝；A-CP全拒绝、A-PRED仅部分通过，原失败与471 cell/66 H拒绝不变。新solve/command/plant=0，尚无window/COMMIT或同result/source/generation任务资格；下一步为必要reachability/witness绑定与四态完整离线链。runtime联合资格EMPTY、真实H=0、formal flag=false，运行禁令保持。见[新报告](docs/results/CONTACT_CANDIDATE_ROLLOUT_VALIDATION.md)。

下文为此前各轮证据，当前未完成工作统一见NEXT §10。

2026-10-11新增离线能力 **CONTACT_APPROACH_NUMERICAL_COVERAGE_VERIFIED**：完整ZOH路径/控制切换左右极限/终端时间集合已有连续数值覆盖实现。23/23新GTest、5/5独立CTest、包级547/547 GTest与32/32 CTest通过；独立9,600个内部joint样本、1,008单调计划及Decimal严格h/M检查通过。原五可行场景actual完整1秒在零/小集合下连续path/terminal门通过，大集合拒绝；这是只读评价，新solve/command/plant=0。原495组candidate中471组严格超0.05s拒绝，其余24组path余量不足；未获得完整前瞻witness/COMMIT。下一步是候选细分与一致时间表达、可达性和四态完整离线链。runtime联合预测/执行资格EMPTY、真实H=0、formal_roundoff_qualified=false，PX4/接触等禁令保持。见[新报告](docs/results/CONTACT_APPROACH_COVERAGE_VALIDATION.md)。

以下为此前各轮验证记录；其测试计数和当时下一步不与当前进度混用，当前剩余工作见NEXT §10。

2026-10-11新增离线能力 **CONTACT_PREDICTION_INPUT_AND_TIME_TUBE_VERIFIED**：预测packet的帧/冻结body-origin、四渠道scope/H、age/clock/epoch/sequence与区间时间误差经过实际guard后进入接触集合收紧。25/25新GTest、4/4独立CTest、包级524/524 GTest与31/31 CTest通过；独立240组mean、7,200扰动、720单调参考通过。旧完整时段3,760点只读验证保留66个超H候选端点与1个原运动界异常拒绝；这些记录不代表全窗口可行。runtime联合预测/执行资格仍EMPTY，真实H=0，未运行新solve/command/plant或SITL。下一步为连续区间覆盖、可达性witness与四态完整离线链。见[新报告](docs/results/CONTACT_PREDICTION_CONTRACT_VALIDATION.md)。

下文点收紧与名义NMPC是保留的既有证据，历史测试计数不与本轮重复累加。

当前新增离线能力为 **CONTACT_UNCERTAINTY_POINTWISE_IMPLEMENTATION_VERIFIED**：不确定集合完整收紧原path39/terminal42，12/12单测、独立11,000扰动与1,440单调参考、旧全时段3,760点只读复核通过；新隔离包级499/499 GTest、30/30 CTest（包含同一12例）通过。五原可行场景actual点在小集合下通过、大集合拒绝；A-CP原失败和A-PRED零余量拒绝保留。点检查不证明连续窗口/COMMIT/实际触地或安全概率，新solve/command/plant advance=0；当前下一步为trusted-source、连续tube与四态离线链。见[本轮报告](docs/results/CONTACT_UNCERTAINTY_TIGHTENING_VALIDATION.md)。

以下fixed-T名义NMPC资格仍保持，所列上一轮测试计数不是本轮再次执行。

当前离线状态为 **`TERMINAL_NMPC_FIXED_T_PRECONTACT_CLOSED_LOOP_QUALIFIED`**：固定绝对终端时刻、N20→1的五个原可行场景均完成20次控制和完整1秒，独立连续plant的实际path39、terminal42、raw gap与数值区间包络通过。沿用EXACT/cond_ric0/PROJECT backing/tol1e-8及统一曲率guard；默认GN、guard默认OFF和BL0/BL1/BL2冻结基线保持。

本轮原42/42与新增22/22 GTest、48/48原Python门通过；22个不同CTest包装在原回归/plant/完整场景三个阶段全部通过，其中新增22包含21例主阶段与3call模式/T失效补充门1例。安全包级487/487 GTest、29/29 CTest，独立ownership70/70、1/1通过。allN零solve数学162/162、故障1029/1029；177条实际backend记录的2100有效曲率事件通过独立NumPy复核，7个注入失败事件单列。

完整四消融实际3/4到达precontact包络；A-CP在0.25秒raw2/NOT_CONVERGED，无失败命令或plant推进。所有完整场景请求含失败的max=270.373ms，只满足1秒离线开发门。当前证据根为`build/terminal_nmpc_full_duration_20261011/`；真实触地/碰撞/反弹、预测校准与窗口任务链、真实PX4和完整冻结baseline对照仍未完成，下一任务为独立接触可行窗口与四态离线模块。`U_terminal^qual=EMPTY`及既有运行禁令保持，未stage/commit/push。

见[当前报告G节](docs/results/TERMINAL_NMPC_SYNTHETIC_CLOSED_LOOP_VALIDATION.md)、[构建指南§12](docs/guides/TERMINAL_NMPC_OFFLINE_BUILD.md)、[剩余计划](docs/plans/NEXT_DEVELOPMENT_PLAN.md)。

以下保留历史阶段证据，不替代上述当前状态。

2026-09-22：Terminal NMPC nominal/offline A-route 已冻结为 `OFFLINE_NMPC_IMPLEMENTATION_READY`。主 checkout 的 contact core、10D COM/RK4 nominal model、G↔B/contact closure、impact surrogate、CasADi generated C/Jacobian 与真实 acados C++ solver smoke 均已通过；包级本轮回归为 `622 tests, 0 errors, 0 failures, 0 skipped`。详细证据见 [Terminal NMPC implementation readiness](docs/results/TERMINAL_NMPC_IMPLEMENTATION_READINESS.md)。下一任务唯一指向 ROS-free、已知合成甲板轨迹驱动的 contact-point impact-aware Terminal NMPC 离线闭环；这不授权 PX4/Gazebo、在线 body-rate/thrust、动态接触或正式 uncertainty calibration。

2026-09-18：Runtime Control Ownership [离线契约与构建入口](docs/reference/RUNTIME_CONTROL_OWNERSHIP_CONTRACT.md)及[本次验证](docs/results/RUNTIME_CONTROL_OWNERSHIP_VALIDATION.md)已收口。70 个合成 ownership case 通过；真实 PX4 ownership 仍未验证，不授权 Q1、rate/thrust 发布或动态接触。下文其他模块的历史测试数不是本轮回归计数。

视觉相对twist C++数学核心已通过design982和独立rigid994个样本的实现等价性验证，最大水平速度差异约1.06e-14 m/s；全仓575 tests通过。完整KLT在线前端、真实时序与控制接管仍未验证，见 [结果](docs/results/VISUAL_RELATIVE_TWIST_CPP_STAGING_PARITY.md)。

基于 ROS 2 Humble、PX4 SITL 和 Gazebo Harmonic 的移动船舶无人机自主降落传统基线。

系统已经实现船舶 GNSS 会合、ArUco 视觉接管、甲板状态估计与预测、移动目标跟踪、着陆窗口、相对高度下降、多源触地确认和接触后保持。水平控制默认使用加速度感知的规则式跟踪，也可显式启用四状态相对 MPC。

另有独立的甲板 6-DoF shadow 估计与 `0–1.0 s` 预测链路。当前位姿是
`uav_centered_ned` 中的 `deck-uav`，预测轨迹相对发布时冻结的无人机原点；
输入为时间对齐 ArUco 相对位姿和 PX4 NED 速度，不使用甲板 Ground Truth。旧非共面
Board 的约 `5 m` 正式 SITL 为安全隔离 `12/12`、全性能硬门 `2/12`。Marine
Planar Board 在 IPPE 双解消歧后加入同帧全角点 `solvePnPRefineLM`，固定
`rendezvous-altitude=7.0` 的 4×3 正式复验为安全门 `12/12`、Board 门 `12/12`、
全性能硬门 `0/12`；Board static 法向阻塞已解决。Future Twist causal diagnosis 已定位 acceleration confidence failure mechanism。Replay-observable Marine 正式 4×3 数据集已冻结在 `results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07`，generation commit 为 `a0399b965addcdab7d1e709c20f5cca95ac8a2a9`、generation dirty state=false。12/12 Safety、Planar Board、timing provenance、estimator event ordering 与 strict equivalence 全部 PASS；`7464/7464` trajectory origins 配对。frozen confidence validation 与随后唯一允许的 regime/channel extension 均已完成，仍保留 `7384` 个 0.5 s future 可评分 origin，仅 `80` 个 future GT boundary exclusion，covariance/regime/pairing failure 均为 0。Translation covariance 最终冻结为 `DIAGNOSTIC_ONLY`：`99.50%` 样本已经是 `QUADRATIC_FIT`，Q5 更是 `100% QUADRATIC_FIT`，但 fit 内 direct acceleration Spearman 仍为 `-0.045`，observation-age Spearman 仅 `-0.0047`，三个 per-axis secondary 也都未形成 scenario-stable confidence。Rotation 则冻结为 `ANGULAR_MOTION_TAIL_ALARM_ONLY`：Q5 对 angular-acceleration P90/P95 lift=`1.752/2.392`、future angular-velocity=`1.624/2.135`，且三个 dynamic scenario 均通过 tail gate；normal 不稳定、yaw lift=`0.582/0.622`，因此不支持 yaw/full-rotation confidence。translation/rotation 不共享 confidence law。随后已完成 quantity-specific trusted-horizon freeze 与 Predictive Landing Window shadow：future normal/tilt 使用 `0.70 s` trusted horizon，并采用由 frozen normal-error evidence 上包络导出的 `0.5°→2.0°` 线性 guard margin。2026-08-31 新 Marine 4×3 production-shadow 为 Safety `12/12 PASS`；static 3/3 safe-window retention=`100%`，rollpitch 3/3 `false-safe=0` 且 unsafe-window rejection=`100%`。`combined/rigid_body_motion` 6/6 的 Reactive Window 本身未形成开窗，瓶颈已定位到 horizontal error / relative horizontal speed。Prediction-informed reference 已进一步完成 shadow→production safe-altitude 验证，并与 Relative MPC 组成当前 strongest traditional tracker `PREDICTION_INFORMED_REFERENCE_MPC`。最新 formal Marine 4×3 Safety=`12/12 PASS`；dynamic `combined/rigid_body_motion` Planar Gate=`6/6 PASS`、GT false-open=`0`，MPC fallback/non-solved/deadline miss 均为 0，solve-time P95=`0.216–0.259 ms`。相比先前同模式，combined/rigid mean horizontal RMSE 已分别降到约 `0.179/0.170 m`，relative-speed RMSE 约 `0.290/0.292 m/s`；但即使用 Ground Truth 离线判定，dynamic true-safe 连续时长仍只有 `0.40–0.60 s < 1.00 s`，因此当前授权任务已收敛为 dynamic landing readiness closure；dynamic touchdown、NMPC 与 RL 仍未授权。

```text
船舶 GNSS 会合
→ ArUco 捕获与视觉接管
→ 状态估计和短时预测
→ 水平相对跟踪
→ 着陆窗口
→ 相对下降与最终下降
→ 触地确认和接触保持
```


当前瞬时视觉相对速度通过design及一次prospective rigid-body held-out：held-out relative RMSE/P95=`0.06894/0.14736 m/s`，994/994样本；尚未production接管或闭环readiness验证。隔离构建与全仓 `570/570` 通过。见 [独立资格化](docs/results/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_QUALIFICATION.md)。
离线evaluator支持显式 `--held-out`，先验证独立采集契约再评分；R0与design保持不变。

## ROS 2 包

| 包                                                                          | 职责                                                                                     |
| --------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| [`aruco_detector`](src/aruco_detector/README.md)                           | 多尺度 ArUco 检测、完整 PnP 位姿和调试图像。                                             |
| [`aruco_precision_landing_cpp`](src/aruco_precision_landing_cpp/README.md) | PX4 Offboard、GNSS—视觉接管、估计、跟踪、下降和触地确认。                               |
| [`moving_deck_sim`](src/moving_deck_sim/README.md)                         | legacy 移动甲板、marine 船体/固定着陆甲板、船舶 GNSS 传感器模型和离线评测 Ground Truth。 |

控制器禁止订阅 `/simulation/deck/ground_truth`；该话题只允许用于仿真传感器和离线评测。

## 构建

需要 Ubuntu 22.04、ROS 2 Humble、Gazebo Harmonic、PX4 SITL、MicroXRCEAgent、匹配的 `px4_msgs`，以及 OSQP `v1.0.0` 和 OsqpEigen `v0.11.2`。

```bash
git clone https://github.com/yjMa23/-ws_aruco_landing.git ws_aruco_landing
cd ws_aruco_landing

source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

export RELATIVE_MPC_PREFIX="$HOME/.local/relative-mpc/osqp-1.0.0-osqpeigen-0.11.2"
export CMAKE_PREFIX_PATH="$RELATIVE_MPC_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$RELATIVE_MPC_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash
```

完整依赖安装和排障见[操作指南](docs/guides/OPERATIONS.md)。已有求解器安装可通过 `RELATIVE_MPC_PREFIX` 指向实际目录，不要求移动外部文件。

## 启动

```bash
./scripts/start_sitl.sh
```

默认环境仍为 `legacy`，保持历史 `aruco_moving_deck.sdf`、`moving_deck` 和 UAV spawn 行为不变。Marine 环境需要显式选择：

```bash
./scripts/start_sitl.sh --environment marine --scenario static
./scripts/start_sitl.sh --environment marine --scenario rigid_body_motion --rendezvous-altitude 7.0
```

marine 已切换到官方 VRX WAM-V base mesh/PBR 资产，并启用 `waterlow.dae + WaveVisual + Gerstner shader` 的动态 visual-only ocean；海面顶点与 bump-map UV 随 Gazebo simulation time 变化，但不产生 collision、浮力或波浪力。WAM-V 上增加 `2.4×2.4 m` UAV landing platform。Marine 远距视觉目标独立改为平贴甲板的 ID4/5/6/7 四 Marker Planar Board（均 `0.50 m`，中心 `(±0.78,±0.78,0.002) m`），使用 IPPE multi-marker 双解消歧后 `solvePnPRefineLM` 精化、单远距 Marker deck-center fallback，并继续保留 ID0/1/2/3 近距 MarkerSelector；legacy 历史非共面几何不变。`MotionProfile` 仍是 `vessel_body` 唯一运动源，固定 `T_vessel_deck`（`r_VD=[0,0,1.8] m`）将 WAM-V canonical vessel state 转换成 landing deck center Ground Truth；neutral vessel z≈0.2 m 时 deck center 仍为 world z≈2.0 m。marine 仍只保持安全高度，会在启动前拒绝相对下降、最终下降和全部 terminal-contact 模式，`NAV_LAND` 与自动 Disarm 仍未启用。

常用安全检查：

```bash
./scripts/start_sitl.sh --scenario static --dry-run
./scripts/start_sitl.sh --scenario rollpitch --dry-run
./scripts/start_sitl.sh --scenario combined --dry-run
./scripts/start_sitl.sh --scenario rigid_body_motion --dry-run
```

## 当前边界

- 静止、水平运动、升沉以及固定正 `+2° roll/pitch` 已完成真实 PX4 SITL 接触验证。
- 固定正倾角接触稳定化使用 Offboard position setpoint 内的法向整形、接触锚点顺应、切向阻尼和受限预压，不发送 PX4 attitude setpoint。
- 负固定倾角、动态 `rollpitch`、`combined` 和 `rigid_body_motion` 仍只允许安全高度观察，下降和真实接触关闭。
- 统一评测记录为 smoke `20/27`、正式基线 `40/40`、正式消融 `60/60`，另有 `30` 个 `NOT_APPLICABLE` 槽位。有限样本全成功不代表真实成功概率为 100%。
- 旧非共面 Board 的 6-DoF 相对 shadow 约 `5 m` 正式矩阵为安全 `12/12`、全性能硬门 `2/12`。
- Marine Planar Board RefineLM 正式 4×3 已完成：安全 `12/12`、Board `12/12`、全性能硬门 `0/12`。static seed1/2/3 current-normal `RMSE/P95` 为 `0.151°/0.291°`、`0.134°/0.252°`、`0.145°/0.288°`；Board static 法向任务已冻结。新的 replay-observable Marine 正式 4×3 已在 `_07` 冻结，12/12 strict production replay PASS，`7464/7464` origins=100%。covariance confidence 与 source/age/channel extension 最终保留 `7384` 个 origin；Translation=`DIAGNOSTIC_ONLY`，Rotation=`ANGULAR_MOTION_TAIL_ALARM_ONLY`，shared confidence law=`NOT_SUPPORTED`。后续 quantity-specific horizon 已冻结为 horizontal position=`0.55 s`、vertical position=`0.90 s`、normal/tilt=`0.70 s`，future vertical/angular velocity 继续仅作诊断。Predictive Window 使用 `0.70 s` future-normal trusted horizon 和 frozen evidence guard margin；新 Marine 4×3 production-shadow Safety `12/12`，static 3/3 retention=`100%`，rollpitch 3/3 `false-safe=0`、unsafe-window rejection=`100%`。Prediction-informed Reference/MPC 已继续完成 formal safe-altitude 4×3；当前 strongest tracker 动态六轮无 solver/fallback safety failure，但 Ground-Truth true readiness 最大仍只有 `0.30–0.65 s`。two-bin fixed-lag innovation reconstruction 已完成 receipt-time compatibility 与 default-off MPC-only implementation。clean commit `f2fd5f8` 的 static/rollpitch seed1 shadow strict replay 均 `600/600` exact 且 Safety/Planar 4/4 PASS，但独立闭环 baseline/shadow formal window 没有共同 PX4 timestamp，exact production-command isolation 无法无歧义建立，已停止 dynamic seed 扩展；随后 deterministic same-input replay 在 static/rollpitch 共 `1200` 个 production input cycle 上实现 production-only 与 production+shadow 全链零差异，shadow-only index=`200` failure 注入后 production mismatch 仍为 `0`，冻结 `FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS`；恢复 dynamic baseline prerequisite 后，shadow-off `rigid_body_motion_s1_baseline` 出现 1 次 Ground-Truth false-open（1.00 s 内最大 relative speed `0.20873 m/s > 0.15 m/s`），按冻结计划已停止所有 dynamic shadow/seed2-3；baseline false-open diagnosis 已冻结为 `ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE`：false-open dwell online speed max=`0.13525 m/s` 而 GT=`0.20873 m/s`，relative-velocity direction cosine median约 `-0.021`，主要误差来自 TargetStateEstimator deck velocity。随后 frozen fixed-lag direct speed-veto qualification 失败：虽能打断原 speed false-open，但 augmented replay 又出现 GT horizontal-error false-open，held-out physically-safe false-veto=`134/281=47.69%`，冻结 `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`。multi-channel causal diagnosis 随后冻结 `TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR`：NEW rigid velocity false-safe 的 deck/UAV velocity-error median=`0.18695/0.04473 m/s` 且 deck dominance=`100%`，四个 held-out dynamic episode 也全部为 `DECK`；position false-safe 则统一为 `MIXED`，NEW rigid 最长连续 `3.20 s`、held-out dynamic `1.20–1.45 s`，position covariance 1/2/3σ coverage仅 `3.6%/18.8%/45.2%`。split-channel qualification 已得到部分正结果：velocity persistent guard 以 design-only 最大 passing dwell 冻结 `T_v=0.20 s`，held-out true-safe false-veto=`2/1050=0.1905%` 且 false-open=`0`。position direct-raw guard 失败后又完成 accepted-marker causal max-envelope qualification：固定 `W_env=0.10 s` 后 design 五个 `T_p` 全 PASS，按规则选 diagnostic `T_p=0.30 s`，held-out position availability=`100%`、position true-safe false-veto=`0/1050`；但 position-only hard gate仍因 static GT speed false-open失败。与 frozen velocity guard 组合后 held-out false-open=`0`、GT-valid open retention=`100%`、combined true-safe false-veto=`0.1905%`，PRIMARY NEW rigid 后续仍出现 GT horizontal-error `0.18557 m` 与 GT relative-speed `0.19437 m/s` 两次 residual false-open，因此冻结 `LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED`。combined residual false-open causal diagnosis 已进一步冻结 `COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR`：position residual 的 deck/UAV position-error median=`0.10396/0.05018 m`、velocity residual 的 deck/UAV velocity-error median=`0.20406/0.03457 m/s`，两次均 20/20 deck error 更大；candidate availability=`100%` 但 unsafe evidence 仅 `30%/10%`，estimator timing/history 正常。TargetStateEstimator joint fixed-lag state reconstruction qualification 进一步得到“state accuracy PASS、safety promotion FAIL”的分离结果：position 只在 `combined_s1+rigid_s1` 上拟合得 `w_p_recent=0.2412413368420786`、`w_p_old=-0.09532652847865214`；四个 held-out position P95 ratio=`0.808–0.847`、aggregate RMSE ratio=`0.8111`，PRIMARY/static/rollpitch candidate GT false-open均为 `0`。但 historical held-out true-safe false-reject=`138/285=48.42%`，其中 velocity channel 参与 `135` 个，因此冻结 `TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED`。fixed-lag velocity safety-confidence discrimination diagnosis 初始只读 `combined_s1+rigid_s1+PRIMARY` 后触发 `INSUFFICIENT_COHORT`；随后按已提交 cohort-expansion 计划仅新增 `combined_s2+rigid_s2`，得到 hazard=`159`（5/5 episode）、true-safe reconstruction false-reject=`24`（4/5 episode），cohort gate 已通过。九个预注册 online-only scalar feature 均为 100% coverage、5/5 LOEO evaluable，但没有任何一个通过 pooled `AUC_sep>=0.80` 与 worst-LOEO `>=0.75`；最佳 `direction_disagreement` 仅 `0.7212/0.6934`，因此冻结 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED`。reconstructed velocity 继续禁止直接进入 Landing Window hard threshold，也不允许在同一 diagnosis 数据上继续选 threshold/dwell；`combined_s3+rigid_s3+static+rollpitch` 未被该 evaluator 读取。safe-altitude fixed-lag Innovation MPC control-authority 已完成 default-off implementation，并在 clean commit `deb7818` 上完成 `combined_s1 + rigid_body_motion_s1 × baseline/control` design A/B。velocity-only candidate 在 rigid formal GT readiness 上改善约 `+0.300 s`，但 `rigid_body_motion_s1_control` 因 1 个未配对 pose-source diagnostic frame 触发 Planar hard gate，Design Gate B 整体 REJECTED，held-out seed2/3 未运行。后续只读诊断依次冻结 `FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED` 与 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`，关闭 fixed-lag current-input control-authority 分支。1 s constrained-oracle feasibility 随后在冻结 `1.5 m/s^2` acceleration、`0.25 m/s^2/cycle` slew 下证明结构性可达 headroom：combined OUTER/INNER feasible=`52.67%/21.86%`，rigid=`51.46%/19.62%`，冻结 `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS`。minimum-preview diagnosis 进一步得到 `H50=H80=0.00 s`：仅 start-time current GT deck acceleration 的 1 s ZOH forecast 已恢复 combined `126/127=99.21%`、rigid `114/114=100%` 的 full-future INNER model feasibility，冻结 `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`。causal-ZOH shared-sequence feasibility 随后要求 actual-future 与 current-ZOH 共享同一 legal `u[0..19]`，得到 combined `83/127=65.35%`、rigid `75/114=65.79%`，冻结 `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`。shared-sequence preview robustness 继续严格复用预注册 H 集合，H=0.20 s 已将 actual-vs-forecast shared/full-future 恢复到 combined `126/127=99.21%`、rigid `114/114=100%`，冻结 `SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT`，`SH80=SH90=0.20 s`。随后 causal online predictor 0.20 s acceleration qualification 虽达到 `100%` availability、future-published=`0`，但 production trajectory acceleration 在 0–150 ms 内完全常值，combined/rigid pooled error RMSE=`0.9861/1.0272 m/s²`，actual-vs-online shared/full-future 仅 `2.36%/0.88%`，冻结 `ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED`。固定 0.20 s backward-jerk evolution 进一步失败：availability=`99.21%/100%`，但 pooled RMSE 恶化到 `1.2141/1.3185 m/s²`，shared/full-future 仅 `3.94%/0.88%`，冻结 `CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED`。acceleration-source architecture diagnosis 随后在同一 `127/114` cohort 上冻结 `QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR`：underlying CA-KF K0 RMSE=`0.39717/0.37237 m/s²`，仅为 production quadratic-fit F0 的 `0.41087×/0.36864×`，current-ZOH shared count=`10/15` 对比 F0=`3/1`。K0 causal 0.20 s anchored-jerk forecast 随后冻结 `KF_CAUSAL_ACCELERATION_FORECAST_NOT_SUPPORTED`：availability=`100%`、future usage=`0`，但 pooled RMSE 相对 KZ0 恶化到 `1.0990×/1.0967×`，shared/full-future 仅 `13.39%/9.65%`。fixed lag-grid temporal diagnosis 又在两个场景一致冻结 `KF_ACCELERATION_TEMPORAL_LAG_DOMINANT`：zero-lag RMSE=`0.39717/0.37237 m/s²`，grid 上界 `0.30 s` 对齐后降到 `0.28414/0.26923 m/s²`，ratio=`0.71543/0.72303`、direction cosine median=`0.92434/0.94207`；由于 minimum 在 grid 上界，仅解释为至少约 0.30 s 量级 lag。VA0 velocity-assisted acceleration observer design 随后冻结 `VELOCITY_ASSISTED_ACCELERATION_OBSERVER_NOT_SUPPORTED`：availability=`100%`，但 VA0/K0 current RMSE ratio=`1.04442/1.04167`、best lag 仍为 `0.30 s`，current-ZOH shared/full-future=`8.66%/7.02%`。fitted velocity variance median 约 `0.972 (m/s)^2` 且 observer NIS 极低。随后 measurement-semantics diagnosis 冻结 `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`：current fitted-velocity RMSE=`0.24780/0.24053 m/s`、best lag=`0.15/0.10 s`，未达到 `0.10 m/s` source-quality gate；reported covariance 又表现为明显 over-conservative（两轴 2σ coverage=`100%`，MSE/reported-variance ratio 仅约 `0.0046–0.0556`）。velocity source architecture diagnosis 随后保持 strict replay=`622/622`、full-future cohort=`127/114` 与 source availability=`100%`，但 underlying CA-KF velocity Kv current RMSE 仍为 `0.19697/0.19519 m/s`，Kv/Fv=`0.79489/0.81148`，两场景都未通过 `<=0.75×Fv` 与 `<=0.15 m/s` dominance gate，因此冻结 `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`。position-innovation acceleration information diagnosis 随后在相同两个 Bag 上精确保持 strict replay=`622/622`、full-future cohort=`127/114`、innovation availability=`100%`、future usage=`0`；median query age 仅约 `0.028 s`，但 directional-improving 只有 `39.37%/47.37%`，即使每样本使用 GT projection oracle，RMSE/K0 也只有 `0.89088/0.85507`，远未通过 `>=70%` 与 `<=0.70` 信息门，因此冻结 `POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED`。现有 velocity-source reuse 和 current-position-innovation direct correction 两条路线均关闭。随后 Singer / first-order Gauss-Markov acceleration model 使用固定 `tau=0.25/0.50/1.00/2.00/4.00 s` 做同输入离线对照；10 个 episode×tau 的 best lag 全部仍为 `0.30 s`，combined/rigid 最小 current acceleration RMSE 仅到 `0.35150/0.33857 m/s²`（`0.885×/0.909×K0`），current-ZOH shared 最多也只有 `18/127`、`18/114`，因此冻结 `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`。harmonic oracle-frequency family 也已有历史负上界，Singer route 不再加密参数。随后 ideal relative-position information upper-bound 在相同两个 Bag 上完成：Python recorded-input CA 对 C++ K0 `622/622` source-level 精确复现，ideal GT horizontal input coverage=`100%`。O1（ideal position + production R）将 combined/rigid current acceleration RMSE 降到 `0.24767/0.22928 m/s²`、shared 提到 `26/127`、`30/114`，但 best lag 仍为 `0.30 s`；O2（ideal position + offline `1e-6 m` horizontal std）把 best lag 拉到 `0.00 s`、shared 提到 `46/127`、`45/114`，却产生 acceleration spike，RMSE 恶化到 `1.15360/0.48343 m/s²`。因此冻结 `POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT`：当前存在 measurement-value、origin-input consistency 与 filter bandwidth 的耦合 trade-off，不能靠更小 R 或另一种局部 acceleration model 单独闭合。随后 UAV-origin input-consistency upper bound 冻结 `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT`：recorded UAV horizontal velocity 相对 physical oracle RMSE=`0.08271/0.07920 m/s`，accepted-interval origin-displacement RMSE=`2.760/2.629 mm`；ideal UAV velocity 将 displacement mismatch 降到 `0.215/0.103 mm`，但 U0 best lag 仍 `0.30 s`。U1 ideal-position+ideal-UAV 将 current acceleration RMSE 降到 `0.21603/0.20034 m/s²`、shared=`30/34`，best lag仍 `0.30 s`；U2 near-exact position trust 将 lag降到 `0.00/0.05 s`、shared=`58/61`，却继续产生 acceleration spike。ideal deck-velocity observation information upper bound 随后得到首个强正结果并冻结 `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`：仅在 production recorded position/UAV-origin input 上追加同 sample-time 的 ideal deck horizontal velocity observation、固定 `σ_v=0.10 m/s`，combined/rigid current acceleration RMSE=`0.08253/0.08587 m/s²`（`0.20779×/0.23060×K0`）、best lag=`0.15/0.15 s`、current-ZOH shared=`63/127`、`54/114`，两场景均通过预注册 material-recovery gate。该结果只证明 velocity information architecture 有充分 headroom，不授权 Ground Truth 或现有 Fv/Kv/GNSS source 进入 production。随后 raw `/deck/gps/velocity` qualification 确认两份 design Bag 均为 `gnss_profile=ideal`，raw velocity value相对 GT误差为 `0`、causal availability=`100%`，但5 Hz source在 visual INPUT处 sample-age P95约 `0.176 s`；每条 GNSS measurement只更新一次时，combined/rigid acceleration RMSE虽降到 `0.15737/0.16745 m/s²`、shared=`51/46`，best lag仍为 `0.25/0.30 s`，冻结 `RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT`。随后 DeckMotion CA causal fixed-lag/OOS replay 将已 release 的5 Hz GNSS按 header time插回历史，provenance/future-use/replay-failure 全 PASS，但 OOS0 combined/rigid acceleration RMSE=`0.17180/0.16845 m/s²`、shared=`48/46`、best lag仍=`0.30/0.30 s`，冻结 `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED`；当前5 Hz GNSS first-derivative route关闭。visual first-derivative evidence coverage audit 随后冻结 `VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED`；进一步固定历史 `0.20 s` trailing-quadratic visual derivative并按 V0 的 `sigma_v=0.10 m/s` 注入原 9-state CA 后，combined/rigid visual deck-velocity RMSE=`0.15631/0.16588 m/s`、P95=`0.25401/0.27725 m/s`，source-quality 两场景均 FAIL；D0 acceleration RMSE=`0.75707/0.80470 m/s²`（`1.906×/2.161×K0`）、best lag=`0.30/0.30 s`、shared=`4/1`，冻结 `VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT` 并关闭 simple polynomial visual-derivative rescue。现有 formal control Bag 又确认没有 raw camera image / marker-corner coordinates。项目已有 `--record-camera-debug` 可录制 raw image/camera_info/debug image；新增 machine-readable validator 后，纯时间/配对 regression=`12/12 PASS`，旧 Bag被正确判为 `RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL`。matrix runner 已完成 camera-debug 透传；正式 combined seed1 capture 从 clean commit `4904237` 运行，Safety/Planar/GT false-open与raw image 30.30 Hz、camera_info 100% pairing均PASS，但 debug-image pairing仅 `86.47%<95%`，冻结 `RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED` 并按计划停止，rigid未运行。随后语义审计冻结 `RAW_VISUAL_SENSOR_INPUT_SUFFICIENT_WITHOUT_DEBUG_OUTPUT`，并新增独立 raw-sensor-input contract：旧 validator 与 95% debug gate 保持不变，新 contract 只门控 raw image/camera_info、vehicle odometry、config snapshots、clean manifest、Safety/Planar/GT false-open 与 no descent/contact/NAV_LAND/disarm。同一 combined Bag 在旧 contract 下继续 FAIL、在新 contract 下 PASS；fresh workspace regression=`516 tests, 0 errors, 0 failures, 0 skipped`。held-out 已从 clean commit `0c3cad49` 只运行 `rigid_body_motion seed1`：episode Safety/Planar/GT false-open/evaluation 全 PASS，raw image=`982 @26.95 Hz`、camera_info pairing=`100%`、vehicle_odometry=`3207`，新 sensor-input contract PASS；旧 contract 同一 Bag 仍因 debug pairing=`88.09%<95%` FAIL，runner 的单场景 matrix aggregate exit 1 也原样保留且未 rerun。design combined + held-out rigid 的 raw-input prerequisite 已闭合；下一步先冻结并离线实现 image-space multi-frame ArUco corner/pose-twist estimator，relative/final descent 与 contact继续禁止。
- Raw-image multi-frame Planar Board velocity qualification 已冻结 `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED`：design `combined_s1` 四个预注册 trailing window coverage 均 `99.80%`、best lag均 `0 s`，但最优 `W=0.20 s` 的 horizontal velocity RMSE/P95=`0.15154/0.24537 m/s`，未通过 `0.10/0.20 m/s` gate；design 失败后 rigid held-out 未读取。
- Joint image-space Planar Board pose/twist qualification 也已冻结 `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED`：`W=0.10/0.15/0.20 s` coverage 均 `99.80%`、solver/nonfinite failure=`0`、best lag=`0 s`、reprojection P95 `<0.72 px`，但最优 velocity RMSE/P95仍为 `0.15157/0.24528 m/s`；design 失败后 rigid held-out 仍未访问。
- GT-offline joint visual-twist oracle decomposition 冻结 `JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT`：B0=`0.15157/0.24528`、O1 real-corners+GT-camera=`0.03959/0.06006`、O2 ideal-corners+PX4-camera=`0.22198/0.25446`、O3 ideal+GT=`0.03904/0.05723 m/s`。O1/O3 best lag均=`0.10 s=W/2`，O3 未通过预注册 numerical-sanity gate，因此没有越过 gate 直接宣称 camera-motion dominant。
- Constant-twist endpoint-time diagnosis 已冻结 `CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED`：O3 对 current/midpoint/exact trailing-average 的 RMSE 分别=`0.03904/0.01401/0.001832 m/s`；同一 causal cohort 的 GT quadratic endpoint fit RMSE/P95=`0.01322/0.02114 m/s`、coverage=`99.80%`。这证明 `W/2=0.10 s` 主要是 trailing constant-twist 的平均/中点时间语义。
- Constant-acceleration joint image-space endpoint-velocity qualification 随后冻结 `CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED`：design `combined_s1` 的 `W=0.15/0.20 s` coverage 均=`99.59%`、best lag均=`0 s`、reprojection P95=`0.611/0.620 px`，但 endpoint velocity RMSE/P95=`0.17588/0.28717` 与 `0.18045/0.29543 m/s`，均未通过 `0.10/0.20 m/s` gate；design 失败后 rigid held-out 未访问。
- Tracked Board optical-flow deck-velocity qualification 随后冻结 `TRACKED_BOARD_OPTICAL_FLOW_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`：相邻 raw frame 同物理 Board corner KLT + current PnP metric plane + VehicleOdometry camera ego-motion + 6-state linear twist 在 `combined_s1` 得到 `983/984=99.8984%` candidate coverage，FB error P95=`0.00803 px`、condition P95=`3.779`、exact pixel residual P95=`0.22319 px`，但 horizontal velocity RMSE/P95=`0.172329/0.299951 m/s`、best lag=`+0.10 s`、worst 5-block RMSE=`0.185425 m/s`，因此 design FAIL，rigid held-out 未访问且 production source 未修改。随后 error-source oracle decomposition 冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_ERROR_DOMINANT`：B0 983 origins exact replay；M0 physical sanity=`0.013319/0.021359 m/s` 且 lag=`0`，T0/P0 均不恢复，而 C0 physical camera-motion oracle=`0.036964/0.052177 m/s`、B0 ratio=`0.21449`、lag=`0`、worst block=`0.052569 m/s`，是唯一通过 material gate 的单通道。reserved rigid held-out仍未访问。后续 camera-motion subchannel oracle 又冻结 `TRACKED_BOARD_OPTICAL_FLOW_CAMERA_MOTION_INTERACTION_DOMINANT`：CT0 translation-only=`0.121012/0.195992 m/s`、ratio=`0.702217`、lag=`0`，CR0 relative-rotation-only=`0.128911/0.223509 m/s`、ratio=`0.748050`、lag=`+0.10 s`，两者均未过 material gate，而 full C0 继续强 PASS。
- Coherent runtime camera SE(3) interval-integration source 已完成 design qualification并冻结 `COHERENT_RUNTIME_CAMERA_RELATIVE_MOTION_SOURCE_DESIGN_NOT_SUPPORTED`：同-record VehicleOdometry NED velocity + body-FRD angular-rate candidate `983/983=100%`、future-use=`0`、reset/gap/integration failure=`0`，但 camera-motion RMSE/P95=`0.218933/0.369085 m/s`、相对 B0 ratio=`1.27519`，tracked deck-velocity RMSE/P95=`0.217277/0.361743 m/s`、worst-block=`0.235633 m/s`，均强 FAIL。rigid held-out未访问；下一方向必须避免重建 historical camera pose。
- Instantaneous camera-twist visual deck-velocity 随后直接在 image-motion equation 中补偿 current VehicleOdometry camera twist，不再重建 historical camera pose；design `combined_s1` candidate=`983/983=100%`、future-use=`0`、motion age P95/max=`13.942/14.597 ms`。RMSE/P95=`0.105894/0.190690 m/s`、best lag=`0`、pixel residual P95=`0.223767 px`，较原 tracked source `0.172329 m/s` 显著改善；但 RMSE 略高于 `0.10 m/s`，worst-block=`0.121140 m/s` 略高于 `0.12 m/s`，因此冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`，rigid held-out 未访问。后续 residual oracle 精确复现 B0；L0 physical linear-only 在 782 个有 GT bracket support 的 origin 上降到 `0.070974/0.141744 m/s`，但 coverage=`79.55%<99%`，A0/I0 current-time physical angular twist 分支显著恶化，最终按 positive-control precedence 冻结 `INSTANTANEOUS_CAMERA_TWIST_VISUAL_VELOCITY_ORACLE_MODEL_INCONSISTENT`。
- Frame-pair interval camera-twist source 随后把 camera motion 与 KLT 对齐到同一 `[t_prev,t_cur]`：start released-bracket interpolation、current latest-prior hold、same-record VehicleOdometry camera twist 在 NED 中 trapezoidal average。design provenance `983/983=100%`，future-use=`0`，hold/gap max=`14.597/15.962 ms`，全部 support/solve gate PASS；但 RMSE/P95=`0.219169/0.364987 m/s`、worst-block=`0.237541 m/s` 强 FAIL，因此冻结 `FRAME_PAIR_INTERVAL_CAMERA_TWIST_VISUAL_DECK_VELOCITY_DESIGN_NOT_SUPPORTED`，rigid held-out 未访问。后续 current-vs-interval ablation 冻结 `CURRENT_INTERVAL_CAMERA_TWIST_ANGULAR_AVERAGING_DOMINANT`：B0/T0/R1/L1/A1/I1 RMSE=`0.105894/0.105563/0.105642/0.106951/0.206629/0.219169 m/s`，只有 angular averaging A1/R1 满足 `>=1.25×` 且 `>=+0.02 m/s` material degradation。随后 causal current-image camera linear-velocity source audit 冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_PHYSICAL_ORACLE_INSUFFICIENT`：UAV GT pose `2362 @~50 Hz`、visual-origin pose coverage=`100%`，但 recorded linear/angular twist全部为0，central pose finite-difference validation RMSE=`0.913642 m/s` / `0.402708 rad/s`，正式 evaluator 因此停止 runtime source accuracy scoring；VLP mapper coverage仅 `98.4235%<99%`。固定5-pose quadratic physical camera-position derivative随后达到 oracle coverage=`100%`、fit residual P95=`0.0359 mm`、quad-vs-chord RMSE/P95=`0.0283/0.0146 m/s`，但 strict <=25 ms chord common coverage=`79.55%<95%`，按预注册 gate冻结 `POSE_DERIVED_PHYSICAL_CAMERA_LINEAR_VELOCITY_ORACLE_NOT_SUPPORTED`。default-off explicit simulator GT velocity capture implementation 已完成：project-owned `x500_mono_cam_down` overlay 只增加 native 3D/100 Hz OdometryPublisher，`--record-uav-gt-velocity` 才启用 overlay/bridge/record，production node无 GT subscription；new/old targeted=`8/8 + 8/8 PASS`、fresh workspace=`552 tests`。随后首次 `/home` formal capture 因 ENOSPC 不评分，按 plan `f3f3c18` 的唯一 `/tmp` retry 来自 clean commit、Safety/Planar/GT false-open/raw-input 全 PASS，但新 `/simulation/uav/ground_truth_odometry` Bag Count=`0`，frozen validator 在 numerical scoring 前因 zero samples 停止，正式冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED`。publisher-chain diagnosis 已进一步冻结 `SIMULATOR_GT_VELOCITY_ZERO_SAMPLE_ROOT_CAUSE_IDENTIFIED`：PX4 standalone 顶层模型通过 `PX4_GZ_MODELS` explicit `file://` URI加载，旧实现只 prepend `GZ_SIM_RESOURCE_PATH`，project overlay从未实例化。随后按 plan `e60b3ed` 完成最小修复：default保持 upstream `PX4_GZ_MODELS`，仅 GT-velocity opt-in 时把 top-level root 指向 project installed overlay，同时保留 nested `x500`/`mono_cam` resource lookup；修复后 targeted=`9/9 + 8/8 + 55/55 PASS`、fresh workspace=`552 tests`，未生成新 Bag。随后按 plan `5bc2d89` 从 clean commit 完成唯一新 `/tmp` safe-altitude `combined_s1` re-qualification：native GT Count=`3959`，source rate=`83.33 Hz`、period P95=`12 ms`、latest/bracket coverage=`99.9306%`，body-frame linear RMSE/P95=`0.03234/0.05469 m/s`、angular RMSE/P95=`0.04151/0.07865 rad/s`、worst-block linear RMSE=`0.03765 m/s`，全部 frozen gate PASS，正式冻结 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_SUPPORTED_FOR_RUNTIME_SOURCE_SCORING`。随后按 plan `1328fbc` 使用 qualified native GT 正式评分 VehicleOdometry/VLP：两者 causal coverage均=`100%`、best lag均=`0`，但 camera-horizontal RMSE/P95分别=`0.13044/0.20163` 与 `0.13059/0.20305 m/s`、worst-block=`0.14057/0.14078 m/s`，均未通过冻结 `0.10/0.20/0.12 m/s` gate；VLP mapper=`100%` 仍无 material rescue，冻结 `CURRENT_CAMERA_LINEAR_VELOCITY_RECORDED_SOURCES_LIMITED`。随后按 plan `0728475` 完成 full-coverage native-GT current-image linear-motion oracle：B0 exact replay=`982/982`、time/velocity mismatch=`0/0`，B0 RMSE/P95=`0.10572/0.20998 m/s`；GTL0 native-GT support=`100%`、bracket max=`12 ms`，但 RMSE/P95恶化到 `0.13217/0.21416 m/s`、worst-block=`0.14980 m/s`、GTL0/B0=`1.2502`，冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_NATIVE_GT_LINEAR_MOTION_NOT_DOMINANT`。随后按 plan `3ed40f7` 完成 sample-time-coherent native-GT body-linear oracle：ST0 使用 B0 同一 latest-prior VehicleOdometry sample time 查询 GT，support=`100%`、bracket max=`12 ms`，但 RMSE/P95=`0.13608/0.22552 m/s`、worst-block=`0.15443 m/s`、ST0/B0=`1.2873`，相对 current-image GTL0 ratio=`1.0296`，冻结 `INSTANTANEOUS_VISUAL_DECK_VELOCITY_SAMPLE_TIME_COHERENCE_NOT_MATERIAL`。随后按 plan `51f8063` 完成 native-GT camera-twist interaction decomposition：L0/A0/LA0/C0 RMSE=`0.13217/0.10447/0.12795/0.12824 m/s`，所有 material-recovery 均 FAIL；A0 仅改善 `0.00124 m/s`，完整 physical C0 反而为 B0 的 `1.2131×`，冻结 `INSTANTANEOUS_NATIVE_GT_CAMERA_TWIST_NOT_SUFFICIENT_VISUAL_INTERACTION_REMAINS`。随后按 plan `6c1b11e` 完成 coherent physical camera twist 下的 visual-flow/current-geometry interaction decomposition：F0 只替换 physical same-corner flow、runtime geometry不变即恢复到 RMSE/P95/worst=`0.07322/0.12083/0.08787 m/s`，F0/C0=`0.5710`、absolute decrease=`0.05502 m/s`，absolute/material gates全 PASS；G0只换 physical geometry反而恶化，FG0 full-physical positive control=`0.05943/0.10541/0.06817 m/s` 全 PASS，冻结 `INSTANTANEOUS_MEASURED_VISUAL_FLOW_ERROR_DOMINANT`。随后按 plan `f4b9ae3` 完成 previous/current endpoint decomposition：P0 只换 physical previous 后 RMSE/P95=`1.00468/1.67159 m/s`、P0/C0=`7.8343`，Q0 只换 physical current 后=`0.91768/1.53180 m/s`、Q0/C0=`7.1559`，两者均强 FAIL；F0 两端同时 physical 仍为 `0.07322/0.12083 m/s` 并 PASS，因此冻结 `INSTANTANEOUS_VISUAL_FLOW_ENDPOINT_INTERACTION_SUPPORTED`。随后按 plan `4ae3c8f` 完成 endpoint semantics+differential diagnosis：15536 对 runtime previous/current endpoint 已确认与同一 KLT pair 的 measured endpoint 一致（previous diff=`0`，current max diff=`1.14e-16`）；Acur/Aprev 保留任一 measured absolute anchor、只注入 physical `dq` 时与 F0 的 max velocity mismatch 仅 `1.03e-14/5.04e-15 m/s`。absolute endpoint error RMS≈`7.52/7.50 px`、cosine mean=`0.99364`，但真正 differential error 仅 `0.500 px RMS / 0.773 px P95`，冻结 `INSTANTANEOUS_VISUAL_FLOW_DIFFERENTIAL_ERROR_CONFIRMED`。随后按 plan `4da68cb` 完成 detector-vs-KLT differential-flow diagnosis：982/982 origins、15536/15536 tracks exact identity match，support/failure gate全 PASS；KLT differential error=`0.49995/0.77310 px RMS/P95`，detector-to-detector反而恶化为 `0.56038/0.92302 px`，D0 deck-velocity RMSE/P95=`0.13250/0.20755 m/s` 也差于 C0 `0.12824/0.20231 m/s`，冻结 `INSTANTANEOUS_VISUAL_FLOW_DETECTOR_DIFFERENTIAL_NOT_MATERIAL`。随后按 plan `172daa1` 完成 current-anchor relative-motion re-anchoring diagnosis：R0 以 current measured KLT + runtime PnP 3D点为严格 anchor，仅导入 native-GT frame-pair deck/camera relative motion；measured-vs-physical differential 从 absolute F0 `0.49995/0.77310 px RMS/P95` 降到 R0 `0.39291/0.61624 px`，ratio=`0.78591`、decrease=`0.10703 px`，frozen material gate PASS；R0 deck-velocity RMSE/P95=`0.06361/0.10839 m/s` 也优于 F0 `0.07322/0.12083 m/s`，冻结 `INSTANTANEOUS_VISUAL_FLOW_ABSOLUTE_ORACLE_ALIGNMENT_BIAS_MATERIAL`。随后按 plan `d799f0e` 完成 absolute projection relative-pose decomposition：G0 detector RMS/P95=`7.50152/13.05737 px`，rotation-only R0=`7.52137/13.09965 px`、FAIL，translation-only T0=`0.40894/0.60768 px`、PASS，full P0=`0.39350/0.59070 px` positive control PASS；GT-vs-PnP relative translation RMS=`0.245844 m`，其中 z=`0.245740 m`、x/y约`5 mm`，冻结 `ABSOLUTE_PROJECTION_RELATIVE_TRANSLATION_DOMINANT`。随后按 plan `a234c9e` 完成 deck-camera relative-z origin audit：native-vs-legacy UAV body z difference=`0.23817 m RMS`，native pose relative-z 对 PnP误差=`0.24574 m RMS`，换 legacy project body pose后仅=`0.00630 m RMS`；Board plane贡献仅=`0.00198 m`，冻结 `DECK_CAMERA_RELATIVE_Z_UAV_BODY_ORIGIN_MISMATCH_DOMINANT`。随后按 plan `757876d` 完成 offline GT pose-origin alignment + oracle re-qualification：固定 model-derived `r_OB^B=[0,0,-0.24] m` 后 aligned-vs-legacy norm RMS=`0.000186 m`、absolute detector projection=`0.78862/1.16248/0.79309 px RMS/P95/worst`，absolute pose oracle PASS；但 aligned F0/R0 分别退化到 `0.12921/0.20528/0.14736` 与 `0.12946/0.20528/0.14758 m/s`，冻结 `OFFLINE_GT_POSE_ORIGIN_ALIGNMENT_ABSOLUTE_ORACLE_SUPPORTED_DOWNSTREAM_REQUALIFICATION_LIMITED`。随后按 plan `3a40acc` 完成 corrected pose/twist reference-point diagnosis：native linear twist确认对应 model origin `O`，aligned body FD错误沿用 `v_O` 为 `0.09942/0.17883 m/s RMSE/P95`，补固定 `R(ω×r_OB)` 后降到 `0.02043/0.03762 m/s`；corrected aligned F0/R0恢复到 `0.05945/0.10558/0.06822` 与 `0.05943/0.10518/0.06816 m/s RMSE/P95/worst`，冻结 `CORRECTED_POSE_TWIST_REFERENCE_POINT_MISMATCH_DOMINANT_AND_REPAIRED_OFFLINE_ORACLE`。随后按 plan `6b59656` 完成 corrected physical-flow measured differential re-baseline：P0/M0=`0.05945/0.06111 m/s RMSE`，KLT仅增加`0.00166 m/s`、material FAIL；detector D0=`0.06732 m/s`，runtime RD0=`0.10927/0.21327/0.12994 m/s RMSE/P95/worst`且 FAIL，冻结 `CORRECTED_PHYSICAL_FLOW_KLT_MEASUREMENT_NOT_DOMINANT`。随后按 plan `398d87b` 完成 corrected-oracle camera-twist decomposition：L0 corrected camera linear-only=`0.06316/0.13490/0.07019 m/s RMSE/P95/worst`、absolute/material PASS，而 A0/R0不 material，冻结 `CORRECTED_CAMERA_TWIST_LINEAR_DOMINANT`。随后按 plan `130a349` 完成 corrected-oracle runtime camera linear-velocity source re-qualification：VO0/VLP0 corrected source RMSE/P95=`0.08300/0.12899` 与 `0.08319/0.12713 m/s`，coverage=100%、future-use=0，但都略高于 frozen source RMSE `0.08 m/s` gate；对应 measured-KLT deck branch=`0.10572/0.20998/0.12400` 与 `0.10598/0.20998/0.12365 m/s RMSE/P95/worst`，均 FAIL，VLP也无 material improvement，冻结 `CORRECTED_CAMERA_LINEAR_RECORDED_RUNTIME_SOURCES_LIMITED`。下一步只允许先设计并资格化最小 runtime-only causal camera linear-velocity estimator；仍不访问 rigid held-out、不改 production，也不解锁动态下降/contact。
- Runtime camera-motion compensation consistency diagnosis 随后冻结 `TIMING_NOT_DOMINANT`：固定 `H=0.20 s` 时 camera motion-equivalent RMSE 在 zero offset 为 `0.11596 m/s`，预注册九点 offset grid 的最好值仅 `-25 ms -> 0.11220 m/s`，ratio=`0.96755`，远未达到 `<=0.70` material gate。zero-offset body/camera RMSE 几乎相同（`0.11588/0.11596 m/s`），relative-rotation RMSE 仅 `0.00438 rad`。
- PX4 VehicleOdometry translational-motion source consistency diagnosis 已冻结 `VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION`：P0 position-difference 在 `984/984` cohort 精确复现 RMSE/P95=`0.11588/0.19831 m/s`；同一 `H=0.20 s` 上直接积分已记录的 NED velocity 得到 V0=`0.08044/0.12829 m/s`、coverage=`100%`、V0/P0 RMSE ratio=`0.69413`，全部通过预注册 gate。
- Velocity-assisted camera-motion qualification 随后冻结 `VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED`：design motion layer 在 `984/984` origins 上将 camera motion-equivalent RMSE/P95 从 `0.11596/0.19731` 降到 `0.08142/0.13049 m/s`、ratio=`0.70213`，全部通过 motion gate；但 frozen CA `W=0.15/0.20 s` endpoint-velocity RMSE/P95 仍为 `0.16784/0.28322` 与 `0.17254/0.29100 m/s`，两窗均 accuracy FAIL，因此 `selected_window_s=null`、rigid held-out 未访问。该结果只证明 velocity-assisted translation 有价值，不授权 production source switch。
- Velocity-assisted CA endpoint residual oracle decomposition 已冻结 `VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT`：B0 精确复现 `0.16784/0.28322 m/s`；A1 仅替换 physical GT camera attitude/history 即降到 `0.08670/0.14729 m/s` 并通过全部冻结 gate，而 I1 ideal corners 仍为 `0.16661/0.28138 m/s`、P1 GT pose initialization 严重失败；S0 full physical sanity 为 `0.01318/0.02110 m/s` 并通过。rigid held-out 未访问、production 未修改。
- VehicleOdometry angular-rate-assisted camera-attitude-history qualification 随后冻结 `VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED`：固定 `W=0.15 s`、production current attitude endpoint anchor 与 causal body-FRD angular-rate SO(3) backward integration 后，`980/980` origins 可用且 anchor mismatch=`0`，但 pooled relative-rotation RMSE 从 P0 `0.0020593 rad` 恶化到 R0 `0.0025310 rad`（`1.229×`），oldest-frame RMSE 从 `0.0029826` 恶化到 `0.0036602 rad`（`1.227×`），P95 同样变差；source gate 因此 FAIL，R0 CA 与 rigid held-out 按预注册规则均未运行/访问。
- Velocity-assisted CA attitude anchor/history oracle decomposition 随后冻结 `VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT`：H1 保持 production current camera-attitude anchor、只替换 GT historical relative rotation 后 endpoint RMSE/P95 从 B0 `0.167836/0.283222 m/s` 降到 `0.087603/0.146596 m/s` 并 PASS；C1 只纠正 current absolute attitude、完整保留 production relative history 后仍为 `0.167769/0.285369 m/s`、FAIL；A1 full GT 正对照精确复现 `0.086700/0.147286 m/s`、PASS。共同 cohort=`980`、construction invariant全 PASS、rigid held-out未访问。
- Runtime historical-relative-attitude source inventory audit 随后冻结 `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED`：当前 recorder rotational contract 与 frozen `combined_s1` Bag 都只包含 `/fmu/out/vehicle_odometry`；`VehicleAttitude`、`VehicleAngularVelocity`、`SensorCombined` 均未录制。VehicleOdometry `4679` records 自身 sample timestamp/finite/quaternion/rate contract完整（约 `125 Hz`），但属于已评估 family，不计 alternate source。
- Recorder-only runtime attitude-source contract 已实现并完成 clean design capture：`start_sitl.sh` 新增 `/fmu/out/vehicle_attitude` 与 `/fmu/out/sensor_combined` rosbag topic，未新增 production subscription；`VehicleAngularVelocity` 因当前 PX4 DDS export 为 commented 不作为 mandatory source。contract targeted=`8/8 PASS`、implementation full workspace=`529 tests, 0 failures`。随后 clean commit `b4925f1` 只运行一次 `combined seed1`，生成 `results/runtime_attitude_source_capture_20260902/combined_s1`：Safety/Planar/GT-false-open/raw sensor-input 全 PASS，raw image=`1430 @30.30 Hz`、camera_info pairing=`100%`、VehicleAttitude=`2346 @50 Hz` 且 timestamp/quaternion coverage=`100%`、SensorCombined=`11731 @250 Hz` 且 gyro clipping=`0`，no descent/contact/NAV_LAND/Disarm。inventory 已返回 `RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION`。
- VehicleAttitude historical-relative-attitude design qualification 随后冻结 `VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`：P0/V1 windows=`981/981`、V1 coverage=`100%`，causal time mapping后 VehicleAttitude mapped=`2310`、reset/support failure=`0`、current-anchor与非姿态 invariant全 PASS；但 pooled relative-rotation RMSE只从 `0.00208260` 到 `0.00208095 rad`（ratio=`0.999207`），oldest从 `0.00301347` 到 `0.00301176 rad`（ratio=`0.999433`），未过两个 `<=0.75×` material gate，因此 CA未运行、rigid held-out未访问。
- SensorCombined gyro historical-relative-attitude source qualification 随后冻结 `SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH`：raw gyro=`11731 @约250 Hz`、timestamp/finite=`100%`、clipping=`0`、calibration稳定、`gyro_integral_dt=4 ms`，但 current odometry-timing mapping 后 endpoint period P95=`4.110 ms`、max=`8 ms`，导致 `981/981` P0 windows 出现 interval support gap，G1 coverage=`0%`。因此在 GT source score 和 CA 之前早停；这不是 gyro 数值精度负结论。
- SensorCombined gyro PX4-native-time / image-time diagnosis 随后冻结 `SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED`：native `11730` interval pairs 中仅 `1` 个真实 `4 ms` gap；逐 endpoint 映射到 ROS/image time 后出现 `2245` 个正 gap，其中 `2244/2245=99.9555%` 来自 timing-anchor jump。`4904/4904` P0 frame query 可因果映射回 PX4 native time，native continuous windows=`977/981=99.5923%`，通过冻结 `>=99%` gate。
- SensorCombined native-time gyro physical relative-attitude qualification 随后冻结 `SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`：G2 coverage=`977/981=99.5923%`、query mapping=`100%`，pooled RMSE `0.00208063→0.00178387 rad`（ratio=`0.85737`）、oldest `0.00301092→0.00257522 rad`（`0.85529`），P95也改善，但两个冻结 `<=0.75×` material gate仍 FAIL；CA和rigid held-out未运行/访问。
- PX4 `VehicleAngularVelocity` upstream provenance / information-independence audit 随后冻结 `VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN`：当前 PX4 commit `6f5be87b4c` 中该 topic 直接使用 `sensor_gyro/sensor_gyro_fifo`，有独立 notch/low-pass filter state、Gyroscope calibration、runtime `estimator_sensor_bias` subtraction 和 direct gyro `timestamp_sample`；它不同于 `SensorCombined.gyro_rad` 的 `vehicle_imu.delta_angle/dt` 与 `VehicleOdometry.angular_velocity` 的 EKF delta-angle accumulator。
- `VehicleAngularVelocity` acquisition checkpoint 已实施：PX4 commit `2ba5840a19` 只启用既有 uXRCE-DDS `/fmu/out/vehicle_angular_velocity` publication，模块与 PX4 SITL build PASS；baseline recorder 同步增加该 topic，targeted contract=`8/8 PASS`，`combined seed1` dry-run仍为 7 m safe-altitude 且 fixed-lag authority/relative/final descent/contact全部关闭，production node没有新 subscription。
- `VehicleAngularVelocity` clean capture/source qualification 随后冻结 `VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED`：首次 clean attempt 因 `/home` ENOSPC 未完成且不评分；按预注册 storage recovery 在 `/tmp` 完成唯一 retry，episode Safety/Planar/GT-false-open/raw-input 全 PASS。新 source=`11426 @250 Hz`、timestamp/xyz/derivative coverage=`100%`、P50/P95=`4/4 ms`，但 max period=`1.016 s`、`>20 ms` gaps=`3`，违反 frozen acquisition gate。runtime candidate虽有 `938/939=99.8935%` coverage和 `4694/4694=100%` query mapping，但 evaluator 依法在 GT source score前早停；CA/rigid held-out未运行/访问。现有 PX4 rotational-topic 枚举已关闭，下一步转向 higher-level historical attitude / visual-inertial relative-rotation architecture。
- marine 已完成 WAM-V 视觉资产、固定 UAV landing platform、visual-only `WaveVisual` 动态 Gerstner 海面和可实船平贴部署的 Planar ArUco Board 实现；仍没有 wave-driven vessel dynamics、JONSWAP/PM 船体响应、RAO、浮力、水动力、洋流或风载。
- 所有正式实验保持 `NAV_LAND / Disarm = 0 / 0`。

## 文档

- [文档索引](docs/README.md)
- [当前实现](docs/reference/SYSTEM_OVERVIEW.md)
- [控制理论](docs/reference/LANDING_CONTROL_THEORY.md)
- [坐标与时间契约](docs/reference/COORDINATE_FRAMES.md)
- [Marine vessel 刚体运动学](docs/reference/MARINE_VESSEL_KINEMATICS.md)
- [操作指南](docs/guides/OPERATIONS.md)
- [Marine scene 构建与验证](docs/guides/MARINE_SCENE_BUILD.md)
- [VRX WAM-V 集成契约](docs/reference/VRX_WAMV_INTEGRATION.md)
- [VRX WAM-V 构建说明](docs/guides/VRX_WAMV_BUILD.md)
- [Marine Planar ArUco Board 理论](docs/reference/PLANAR_ARUCO_BOARD.md)
- [Marine Planar ArUco Board 构建与验证](docs/guides/PLANAR_ARUCO_BOARD_BUILD.md)
- [Marine Planar Board 法向误差诊断](docs/reference/PLANAR_BOARD_ORIENTATION_DIAGNOSIS.md)
- [Future Twist estimator-confidence replay](docs/reference/FUTURE_TWIST_ESTIMATOR_CONFIDENCE.md)
- [Predictive Landing Window](docs/reference/PREDICTIVE_LANDING_WINDOW.md)
- [Predictive Landing Window Marine 4×3 结果](docs/results/PREDICTIVE_LANDING_WINDOW_MARINE_4X3_20260831.md)
- [Prediction-informed Reference](docs/reference/PREDICTION_INFORMED_REFERENCE.md)
- [Prediction-informed Relative MPC](docs/reference/PREDICTION_INFORMED_RELATIVE_MPC.md)
- [Prediction-informed Reference shadow 4×3](docs/results/PREDICTION_INFORMED_REFERENCE_SHADOW_MARINE_4X3_20260831.md)
- [Prediction-informed MPC dynamic readiness](docs/results/PREDICTION_INFORMED_MPC_DYNAMIC_READINESS_20260831.md)
- [论文结果](docs/results/PAPER_RESULTS.md)
- [数据来源与哈希](docs/results/DATA_PROVENANCE.md)
- [下一步计划](docs/plans/NEXT_DEVELOPMENT_PLAN.md)

2026-10-12：显式50ms pending/独立receipt/tail的五原scene完整1s接触前离线链通过（1000实际小步/85采用，新11/2）；原四warm超时输入保持，显式offset1每请求cold通过原门。原zero-delay轨迹/native字节一致，NMPC22/包571通过。新planning最大23.807ms仅有限synthetic样本，历史FAIL/真实H0/运行禁令保持，无触地成功宣称；[证据与复现](docs/results/CONTACT_DELAYED_DISPATCH_VALIDATION.md)。

2026-10-12：冻结Rule/Relative/PIRMPC新增视觉后原窗口/分段下降/终端停用/hold-last任务接线，15合成片段48,117实际步至模型接触边界，未提交碰撞、无着陆成功宣称。新7/8，原恢复WAIT重入锁安全FAIL由原类/scalar确认并保留；完整CTest8PASS/3FAIL/2NotRun，独立参考及包571/33通过。完整公平任务/实际接触尚欠，原节点/参数/失败门不改；[报告](docs/results/CONTACT_BASELINE_VERTICAL_TASK_VALIDATION.md)。

2026-10-12：8方法×6原场景的共同输入离线任务已实际执行、独立重放170,552步并逐组统计封存；25完整周期超时拒绝、15预接触模型域终止、8预算到期，terminal采用0，成功率不可测。原三项FAIL和全部历史失败保留，NMPC22/固定ROLL/HEAVE及包571/33通过；完整计时含同步诊断写盘，不宣称实时或最终验收。SITL/实机及原禁令保持；[48组证据与复现](docs/results/CONTACT_COMMON_MISSION_VALIDATION.md)。

2026-10-12：显式offline诊断深复制/任务后导出及实际POSITION确认锚点接通，原共同输入下82 terminal采用/819候选状态/173,995实际步独立验证；原含I/O的25FAIL与默认行为保留。final8完整超时和28 native恢复路径负样本仍FAIL，actual触地/成功率/WCET未验收。冻结三基线与原25首请求字节一致、NMPC22/固定ROLL/HEAVE/包571通过，SITL及实机禁令保持；[报告](docs/results/CONTACT_COMMAND_BOUNDARY_VALIDATION.md)。

2026-10-12：原HEAVE N8同请求收紧显式FIXED通过，原MERIT raw2保留；13原请求字节不变/380候选状态独立核对。新共同输入48组full五场景各18terminal到原T、全组115采用/1,213候选状态/174,517实际步独立验证；仍6完整超时、42恢复slew负样本，原基线/全部FAIL保持。原ROLL/HEAVE/NMPC22/包571及旧delay-history回归通过，实际触地/WCET未验收，禁令保持；[报告](docs/results/CONTACT_VALIDATED_REFINEMENT_VALIDATION.md)。

### 共同离线执行与连续恢复：2026-10-12

显式默认OFF nominal全步/独立恢复策略在原固定48输入完成175,646实际小步、180终端采用及1,548恢复小步；完整max26.070ms/0miss、恢复path违规0，原六超时/42违规仍保留。一般20端点升序24超时/0采用，较长时域优先180采用但仍15完整超时；新当前core/owner/独立重放6/6通过。模拟观测数据120episode已交付但校准282/420行欠覆盖，保持UNQUALIFIED；独立tracking/impact消融仍九raw2及18个reported>50ms。完整轨迹、误差、39/42、失败和P99统计/复现/SHA见[共同执行报告](docs/results/CONTACT_OFFLINE_CHAIN_EXECUTION_VALIDATION.md)。无实际触地/着陆成功，真实H0/联合EMPTY及所有禁令保持，GOAL active；无stage/commit/push。

2026-10-12共同tracking/impact三臂144离线实验及独立重放已交付，526454实际小步/1083terminal，但14完整deadline FAIL仍保留；模拟观测新995episode仅仿真joint-grid资格，宽位置球不能进入原0–10mm捕获带。接触前捕获/恢复不称着陆成功，运行禁令和GOAL ACTIVE保持。见[实际报告](docs/results/CONTACT_COMMON_IMPACT_ABLATION_VALIDATION.md)与[总览](docs/reference/SYSTEM_OVERVIEW.md)。

2026-10-13有效相邻history新48共同任务实际/独立通过：450terminal及125恢复采用，17,034已记录周期max42.395ms/0miss（漏25个最终ACK周期，完整计时未验收），恢复违规0；本组tmpfs记录环境和全部旧FAIL单列。四足postcapture代理27条轨迹已独立资格化，但尚未接完整owner/物理触地任务。无着陆成功或WCET声明，GOAL ACTIVE；[新共同报告](docs/results/CONTACT_SEEDED_COMMON_EXECUTION_VALIDATION.md)、[代理评价报告](docs/results/CONTACT_POSTCAPTURE_EVALUATOR_VALIDATION.md)。

2026-10-13显式仿真联合集合消费接口、新scope安全571/33回归及known域五运动两次实际采用/两Tc/两恢复通过独立重放。同观测三冻结baseline+P-FULL的20组任务全部30s预算退出、terminal未激活，正常approach6952个slew负样本保持；完整终端链仍未验收。原48的25个最终ACK漏计已撤回完整50ms资格，所有旧FAIL/真实H0/运行禁令保持，GOAL ACTIVE。[仿真消费报告](docs/results/CONTACT_SIMULATION_JOINT_CONSUMPTION_VALIDATION.md)、[连续恢复报告](docs/results/CONTACT_RECOVERY_RECOMMIT_VALIDATION.md)、[观测共同负结果](docs/results/CONTACT_OBSERVED_COMMON_VALIDATION.md)。

2026-10-13：原48共同任务结束周期完整重测及独立恢复核验通过，17,059周期最大42.327485ms/0miss；物理轨迹字节不变，仅known离线边界，无触地。见[验收报告](docs/results/CONTACT_COMMON_PERIOD_RECORDING_VALIDATION.md)。GOAL ACTIVE。

2026-10-13：新增同源观测的明确名义消费用途，原source/统计球不变；实际候选及200cell独立重放通过，50.784741/53.847253ms FAIL保留。五共同任务仍接近预算退出，无终端或着陆成功；见[报告](docs/results/CONTACT_OBSERVED_NOMINAL_CONSUMPTION_VALIDATION.md)。GOAL ACTIVE，原禁令保持。

2026-10-13：控制器独立development五观测源/3005帧已实际生成、估计重放和独立验证/封存恢复；旧cal/test及噪声不改，新controller test尚未生成，source未授权guard消费。见[结果](docs/results/CONTACT_CONTROLLER_DEVELOPMENT_SOURCE_VALIDATION.md)。GOAL ACTIVE。

2026-10-13：修复观测forecast来源身份不一致（共享一行），原请求/201点不变；Full必要空集和nominal实际候选/独立200cell通过，50.026162ms FAIL保留，无控制采用/着陆。见[结果](docs/results/CONTACT_OBSERVED_FORECAST_BINDING_VALIDATION.md)。GOAL ACTIVE。

2026-10-14：独立development源的连续预测/消费完成，全401397点/6010配对输入/200cell独立验证；原统计球不重拟合，60.474485ms FAIL保留。尚无完整接近/cache控制或着陆资格；见[报告](docs/results/CONTACT_CONTROLLER_PREDICTION_INPUT_VALIDATION.md)。GOAL ACTIVE。

2026-10-14：development proposed接近/原球路径验证/immutable缓存实际五任务及独立全量重放完成：11369步/799新控制/193缓存周期，长失效后全部有限ABORT，未到.5m或进入终端；旧回归FAIL保留。1098控制决策周期max14.435600ms只该API边界，不含上游生成。见[报告](docs/results/CONTACT_OBSERVED_APPROACH_EXECUTION_VALIDATION.md)。GOAL ACTIVE，离线未ACHIEVED。

2026-10-14：原19恢复后raw4加bounded HEAVE同20请求经有界制动冷策略达到完整Coverage/50ms，所有first raw4保留。新实际五运动/四fault及独立全量通过，29326步/247terminal/81recovery，2827完整周期max37.267194ms/0miss；仍无触地。见[报告](docs/results/CONTACT_RECOMMIT_COLD_INITIALIZATION_VALIDATION.md)。GOAL ACTIVE，离线未ACHIEVED。

2026-10-14：当前三目标库各48共同任务、526454实际步及独立全量重放封存完成；冻结baseline字节不变，恢复违规0，50824完整周期仍14miss、6短域raw4保留。三个标准档案逐文件恢复核SHA通过，所有结果仍接触前，无着陆成功。见[报告](docs/results/CONTACT_OBJECTIVE_COMMON_EXECUTION_VALIDATION.md)。GOAL ACTIVE，离线未ACHIEVED。

2026-10-15：新增必要竖直可达性前置检查，同原六短域请求独立证明排除、无backend；当前三臂144实际任务/独立评价及新22低层、33/571/604安全包检查完成。恢复违规0，仍13完整周期超时；全部轨迹/失败/计时与恢复核SHA封存，接触前结果不称着陆成功。见[报告](docs/results/CONTACT_VERTICAL_CAPTURE_REACHABILITY_VALIDATION.md)。GOAL ACTIVE，离线未ACHIEVED。

2026-10-15：显式有限机会调度/Center冷预留三臂144任务、529505实际步及双重独立评价封存；75首请求和冻结baseline字节同原。51116完整周期仍2miss，另5 raw4及21 raw0原门拒绝保持，恢复违规0。见[报告](docs/results/CONTACT_BOUNDED_COMMON_SEARCH_VALIDATION.md)；接触前结果不称着陆成功，GOAL ACTIVE、离线未ACHIEVED。

2026-10-15 早期离线交接记录：[系统总览 §14.43](docs/reference/SYSTEM_OVERVIEW.md#1443-保持预测冷预留共同任务)及[最新验证报告](docs/results/CONTACT_HELD_PREDICTION_COLD_RESERVATION_VALIDATION.md)。144组共同实验仍1次完整周期超时、5个raw4和21个raw0后原门拒绝；恢复违规0，离线未ACHIEVED。新对话使用[续接GOAL](docs/plans/CONTACT_OFFLINE_COMPLETION_HANDOFF.md)，先核对[外部证据索引](docs/results/CONTACT_OFFLINE_HANDOFF_EVIDENCE_INDEX.json)；完整大数据在本地封存，不随Git提交。

2026-10-15前轮：原121有序TRACKING输入/actual previous不变，四Center N1 raw4经固定入口预留修复为完整Bound，完整candidate调用0.785–0.863ms；独立重放及16相关回归通过。剩余1 raw4及20原门拒绝保持，当前完整三臂矩阵/观测恢复/首次接触未验收。事实见[总览14.45](docs/reference/SYSTEM_OVERVIEW.md#1445-固定入口预留与四个原n1)、[报告](docs/results/CONTACT_CAUSAL_RESERVATION_VALIDATION.md)及[新增证据索引](docs/results/CONTACT_CAUSAL_RESERVATION_EVIDENCE_INDEX.json)。GOAL ACTIVE，离线未ACHIEVED；原禁令、全部FAIL与dirty/暂存保护不变。

2026-10-15当前：原A-ATT N6经原actual previous推力slew必要界独立证明14.787mm正分离，0backend/命令；原121实际/独立重放为100 Bound、20拒绝、1必要排除，12相关回归通过。完整新数据/源码已从持久分卷实际恢复核SHA，仅回收有凭证的自身重复副本，见[报告](docs/results/CONTACT_THRUST_SLEW_CAPTURE_VALIDATION.md)及[当前索引](docs/results/CONTACT_THRUST_SLEW_CAPTURE_EVIDENCE_INDEX.json)。尚欠当前三臂完整矩阵/观测恢复/真实命令首次接触，GOAL ACTIVE、离线未ACHIEVED，原禁令保持。

2026-10-16离线计时回归补充：原27物理fixture按原输入/模型/三步长实际重跑，84数字文件加golden共85字节同原完整独立资格数据，逐成员实际恢复留证。完整controller/连续条件和原窗口、82ms任务FAIL仍未闭合；未见/非对齐/完整上游及公平比较继续，禁令保持，GOAL ACTIVE。

2026-10-16：持久存储恢复后，原静态/FULL controller的共享计时完整回归及15550步新全量独立重放完成；原Tc外接触/反弹/82ms驻留FAIL保持。缓存清理、档案原路径/SHA和数据恢复见[报告](docs/results/CONTACT_EVIDENCE_STORAGE_RECOVERY_VALIDATION.md)；未见/非对齐/完整上游与公平contact仍待验收，GOAL ACTIVE，禁令保持。

2026-10-16：原窗口采样评价漏检已反例修复；两套14+2检查、原15550步实际/726恢复/当前独立重算通过，原窗口外首触与82ms驻留仍FAIL。仅已见静态离线，不含连续证书/完整观测或上游资格；当轮物理接触合同选择待明确；当前已获批准，见SYSTEM §14.60。详见SYSTEM §14.59及CONTACT_ORIGINAL_WINDOW_ACCEPTANCE_VALIDATION/EVIDENCE_INDEX，GOAL ACTIVE，运行禁令保持。

2026-10-19离线增量：后验乘积源额外静态194帧前缀数学/GT已核验原5mm下105ms理想区间，见docs/results/CONTACT_DEVELOPMENT_CAPTURE_PREFIX_VALIDATION.md及其EVIDENCE_INDEX。完整3005数学/后置GT已通过，交付vendor隔离83测试/冷3005及实际恢复已验证；native时限仍FAIL/H0，计入193帧实测source延迟后其理想段已过期，尚无实际可达/接触闭环。对偶缓存负实验已保存回退，成本诊断完成。最新看CONTACT_POSTERIOR_PRODUCT_SUPPORT_VALIDATION/EVIDENCE_INDEX/REPLAY、SYSTEM14.113–14.115和HANDOFF顶部；当前状态Taylor源已接线并完成3005执行、94 C++/25读者及隔离构建测试；两条3005字面冷重放及精确冷流恢复均通过；静态194前缀数学/GT和619成员实际恢复通过，但source延迟后Tc剩余0；完整3005数学/后置GT均通过，完整发布H0审计通过，源时限/可采用窗口仍失败，见CONTACT_CURRENT_STATE_TAYLOR_SOURCE_VALIDATION/EVIDENCE_INDEX及SYSTEM14.117–14.120；ready均值106.973ms仍FAIL/H0。

2026-10-19交付补充：当前Taylor源879成员闭合，874份55.51MB metadata及交付ELF194/37112重放/精确冷流恢复通过，见CONTACT_CURRENT_STATE_TAYLOR_SOURCE_REPLAY。源仍H0/时限和实际窗口FAIL；同基逆实验因无成本收益已拒绝，根C++未推广。该旧交付不含后来的无损日志增量，以下段最新结论为准。

2026-10-19无损日志增量：显式 --current-state-taylor-cbor-proof 已接test-only完整证明记录，默认JSON入口保留。核/隔离105 C++、25+6读者、14故障检查和194全记录/数学/后置GT及精确数据重建通过；完整3005执行、386263非计算时间字面同原和H0发布审计通过，完整新流数学/后置GT与最终闭合仍以最新索引为准。新完整非初始化ready均值79.278456ms、1152/2184超50ms，仍FAIL/H0，未赋可采用窗口或控制资格。见CONTACT_LOSSLESS_PROOF_JOURNAL_VALIDATION/EVIDENCE_INDEX/REPLAY与SYSTEM14.121；完整观测接触、未见controller/失配/公平和全上游50ms仍未验收。

2026-10-19联合支持核：Bernstein连续支持数学核两构建各15 C++/3读者、133数学输入独立Fraction及251成员实际恢复通过；仅核与解析关联例，实际193开发构造/窗口和source资格仍待验证。见SYSTEM14.122及CONTACT_BERNSTEIN_SUPPORT_KERNEL_VALIDATION/EVIDENCE_INDEX/REPLAY；未改变旧模型、观测、原门或控制入口。

2026-10-19最终补充：无损源完整数学2875.102s/后置GT48.947s均exit0，6597+8020点五场景零违反；1344成员主交付和21成员修复恢复补充均实际写/fsync/重读核SHA/mode。首次tar硬链接恢复拒绝及部分目录保留，正确入口看最新REPLAY。所有旧worker终态，不重启；source时限/实际窗口仍FAIL/H0。下一按已冻结CONTACT_BERNSTEIN_DEVELOPMENT_PROBE协议做原193实际构造，尚未实现；全离线其余验收不变。

2026-10-23离线增量：原193完整行方向匹配支持与连续数学已核验，但理想窗仅130ms、50ms后80ms不足原Tc100ms，已停止推广，H0/未注册。见 docs/results/CONTACT_DIRECTION_MATCHED_SUPPORT_VALIDATION.md；唯一下一工作以NEXT开头为准。未开放SITL/在线接管/实机能力。

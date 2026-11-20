# 安装、运行与实验操作指南

## 当前研究与执行入口（2026-11-18）

毕设主线为**预测不确定性感知的 6DoF 动态着陆窗口 + 面向接触点相对状态的冲击约束终端 NMPC**。Rule-based、Relative MPC、PIRMPC 为冻结对照。ROS-free 的 P0 入口使用现有 observed STATIC plant、Source、窗口、控制权和独立评价。参见[唯一下一阶段 Goal 与验收](../plans/NEXT_DEVELOPMENT_PLAN.md)、[系统现状](../reference/SYSTEM_OVERVIEW.md)。

- 只读定位使用保存的 `diagnostic_11`、独立根因审查与终端候选工件。按 `run_summary.json`、`process_result.json`、`functional_acceptance.json`、事件 4242–4256 的顺序读取。主进程 exit 0 对应失败前缀封口，功能状态读独立验收。参见[原运行摘要](../../build/contact_observed_static_20261028/diagnostic_11/run_summary.json)、[独立验收](../../build/contact_observed_static_20261028/diagnostic_11/functional_acceptance.json)。
- 下一阶段的最小回归使用 `test/contact_observed_static_offline` 的 `observed_normal_slew_test`、`observed_strict_plant_test`、对应的窗口/owner 与独立 Reader 测试。名义终端模块构建说明与严格调度入口分别见[终端 NMPC 离线构建](TERMINAL_NMPC_OFFLINE_BUILD.md)和[STATIC strict 构建](OBSERVED_STATIC_STRICT_BUILD.md)。
- 完整运行入口是 `test/contact_observed_static_offline/run_static.py`，功能 Reader 是 `evaluate_full_static.py`，strict Reader 是 `evaluate_strict.py`。完整 diagnostic 和实际 strict 各按原准入、预算与明确授权执行。当前审计只核已有产物与文档。下文 SITL 为历史/基线操作入口，拟议终端 PX4 执行须在后续资格阶段单独验收。

## 历史执行快照

以下记录保留原日期、版本与证据。各节内的运行中及执行权限均指记录当时。

当前执行更新（北京时间11月11日07:59）：原359帧参考点质量恢复及同序0—410完整Source数学核验已通过；第11次真实运行也已独立即时核验Source至499。实际489/490两次终端Bound、COMMIT及10条TERMINAL命令采用已经发生；原运行在捕获后的模型25.02秒因NO_EXPLICIT_REACHABLE_WINDOW停止，未到达实际首触或驻留。原独立完整评价仍在原冻结版本运行，4594成员刚重新逐SHA核同，最终报告尚未封口。当前隔离修复包括完整不等式QP恢复、推力交接及接近参考、测得模型退出后的有限阻尼、终端JSON双分区布局及末50ms已采用缓存保持；后者显式不刷新采用时间、不扩展Source域。最终隔离版623项Python、18项normal C++、21对象/2归档的编译链接及分项独审已通过；局部反事实后缀到Tc+1不能替代真实降落。持久检查服务已实际启动等待旧评价自然封口，然后才核原冻结、集成及执行当前主线全套检查；当前尚未集成或登记第12次。新完整运行还须实际双FS、完整功能/strict/评价/视频预算与原起点192h时钟准入。完整功能、原50ms严格运行和最终视频均未完成；原初态、seed、30秒、Source1e-9、39/42及全部物理门保持。以下旧记录按原时间与版本保留。


## 当前实际结果与执行范围（2026-11-09）

第9次完整功能FAIL及账本9条保留。认证预测消费者现保留原证书时刻、全部节点及原H，首次实际终端采用后固定第二次fresh确认证书；新增实际用证书审计及入口精确时钟配对。组件回归和534项Python检查通过，新消费者ELF已构建，Source库未变。新0—410帧生产器自然0，但独立读者因存储检查异常被中止，数学前缀尚未通过；两次独立读者均被存储监督中止，尚无新数学PASS；原失败保留，未来视频预算已归入实际EXT分区；新的独立读者已于2026-11-09 09:27 UTC从零启动，按359/400/410三个完整前缀顺序核验，本次0—359阶段已独立核验通过，360观测/187发布/51425完整当前P/205700端点证书/37400连续cell；该进程随后于12:23 UTC因HOME完整未来预算加scratch余量不足被中止，400未完成，无数学拒绝，359回执保留。显式EXT实际scratch布局已通过556项Python和六文件独审，原全部门与完整未来预算保持；第四次独立读者于13:21 UTC实际启动，随后执行会话失效且主机已无该进程，没有退出或数学封口记录，记为UNKNOWN_EXIT基础设施中断。第五次独立读者已于北京时间11月9日22:55由用户级持久服务实际启动，本次同序0—410已真实独立严格通过（411观测/234发布/64350完整P/257400端点/46800cell，另117784物理bin与1446320严格upper），读者自然退出0，同一服务真实OS退出证明及逐字节回执别名已封存；完整准入实测因原72h剩余时间不足而阻塞，墙钟与实际存储正在依据完整实测预算修复；旧359真实通过仍保留，完整降落未完成。运行器另修复旧48h常数拒绝已哈希72h授权时钟的问题，34项runner和当前538项Python实际通过，独立复审与准入候选代码检查已通过；完整准入仍待本次真实Source回执与实际资源预检。完整降落、同版50ms资格及最终真实状态视频均未完成。详见[SYSTEM当前事实](../reference/SYSTEM_OVERVIEW.md)及[NEXT剩余工作](../plans/NEXT_DEVELOPMENT_PLAN.md)。

以下完整保留先前文档及历史快照；其中旧的“当前”、运行中、预算、次数或暂停状态只适用记录当时，不覆盖本节。


## 当前进度：391前缀数学已封口，第9次STATIC运行中（2026-11-08）

完整620约束的359反例已先RED后GREEN，独立Fraction确认恢复后gap为 `1.939073901446875e-13`。velocity版保存输入0—359现已由Source生产端、完整独立reader、worker及外层实际自然exit0封口，核验360观测、187发布、51425完整当前P、205700端点证书及37400连续cell；原layout失败保留。87项C++、346项Python及三包791项属于第8次实际版本的既有验证，保留第8次原验证身份；本轮新版本自己的fresh结果另列。

第8次真实新轨迹中359也已通过完整receipt；随后390在完整664行原P上因严格POINT的原全局gap `1.0924334249706735e-9` 超门而停止。尚未进入ENTRY、终端NMPC或接触；原独立评价现已自然exit0并明确完整功能FAIL；root外层session55882也已实际自然EXIT1（tool chunk e33adb），不是仍在运行。Source390、proposed和upstream为FAIL；物理记录局部重算PASS但sampled contract为false，最小足端净空 `0.3393734999798726m`，终端NMPC命令0，捕获/首触/驻留未到达，strict为NOT_RUN。一次q-ray修正v2此前在build目录完成44项公有/旧C++及6项补充内部测试、完整P/Fraction和114/131/148/262/359/390回归；POINT v2及112GiB路由v2现已由root主线整合，22个预期成员SHA全部匹配；本轮NewP fresh构建、局部检查、Python及工作区四流程现已实际自然exit0（root sessions86098/75366/17317/95956）。当前87项observed C++全部无failure/error/skipped/disabled；7项数学CTest全0，其中44项demand C++、本次实际10条point与6条recovery记录的Fraction均通过。whole Python实际370项用时57.095秒、OK，actual PROPOSED reference另exit0；三包791项（47+711+33）错误/失败/跳过均0。本轮actual CodeReview现已PASS/findings[]（SHA `76fda3c4ef1049228fc88c3e23d64c42c594980d00f09309ef76a75fc4fb8cb8`，root实核152个已封成员一致）；代码与已封成员现冻结。修复版0—390（391观测）Source已由producer、完整独立reader及worker/supervisor自然0封口，root也已实际观察工具session61868自然EXIT0并封存observer。reader实际10122.189秒，独立核验391观测、216发布、59400完整当前P、237600端点证书及43200连续cell；receipt SHA `86871ad62f9a9a1b1167b58608d9f6b0c5df2893dafd85679d7da085ebcf9f61`，observer SHA `aecbe148e7d519f51b5a8f8ad87b05c7e5fc857a6f863eee611f3f01152f9b49`。这只授新Source前缀的数学结论，不替代完整任务或50ms资格。新preflight及assembly已实际通过，唯一Full9已在原账本登记第9次并真实运行（root工具session96539）。截至2026-11-08 17:25:25 UTC的只读快照，接近已实际ADOPT/commit至tick305/模型15.25秒，Source记录到tick307；ENTRY、PLAN及终端ADOPT均0。完整功能仍在运行且未经最终独立验收，strict及本次视频尚未执行。局部通过不替代新的完整任务、同版strict或实际视频。

本请求已授权必要的ROS-free离线修复和有依据重试；原七条账本及后续失败均保留，每份新预检仅授一次完整diagnostic，同版完整功能PASS后才可登记唯一strict。第8次实际scope仍为96GiB；第9次新112GiB反向路由已由实际哈希预检及assembly准入，预检SHA `a4c89ebe627314f0320ecb456f08acc41b9aaf3171ee615d84df3593d4d58012`，新48h截止为2026-11-10 15:44:06.365226 UTC。本次哈希预检授权112GiB，主监督及Source/receipt使用授权的112GiB配置；harness另有逐周期storage_budget.py CLI检查，仍采用默认96GiB，当前已见检查均PASS且未触限。因此不能称全链所有guard均为112GiB；当前96GiB检查未构成实际容量阻塞，112GiB准入与该额外门的差异保持记录。完整容量规划为EXT上的prefix7GiB、R上的full32GiB与build/report0.5GiB、EXT上的complete strict32292975200B、R上的视频/QA2GiB；原scratch及各FS free floor均2GiB，96MiB inflight/16MiB seal另计。以上是依据新391前缀实测重算的规划估计，不是未来字节上界；完整strict尚未准入，现有预算不能替代实际strict预检。原初态、seed、30s、baseline、观测/缺失及1e-9/50ms/39/42/物理门保持。 事实与SHA索引见[当前系统状态](../reference/SYSTEM_OVERVIEW.md)。

以下保留原历史记录；其中预算、次数上限与“当前”仅适用记录当时。

## 当前结果：第7次在359帧数值认证停止（2026-11-07）

第359帧失败机制已按原620约束精确复核：row382的候选越界约3.96e-18，但同帧既有参考点余量仅1.54e-16，导致MIX退缩2.83%。沿同一参考点即使精确计算，目标损失仍约7.62e-7，超过1e-9；旧262的残差紧化不能单独解决本例。原生单见证回放与独立Fraction核算一致；仅分析，未修改算法或新增闭环。详见[失败机制复核](../results/STORAGE_EXPANDED_STATIC_RUN.md#第359帧失败机制复核2026-11-07)。

用户明确要求扩大证据预算并重跑。新预检持久64GiB、scratch2GiB/free2GiB，固定24h截止北京时间11月8日11:24:59；原6条记录保留，账本7/7；本次在tick359/模型17.95秒因GLOBAL_ENDPOINT_NOT_TIGHT自然停止，独立评价已于北京时间15:56:10自然封口。按600候选/双倍帧大小及2GiB评价额外空间估算总62.69GiB；固定seed候选362时约44.95GiB。新完整隔离构建、67项C++、214项离线Python、三包791项和独立代码审查通过，完整数学证据经身份复核绑定到当前ELF，冻结版本ad3853ab。独立评价确认源/上游FAIL，17950步实际命令驱动物理回放PASS仅说明记录可重算；终端NMPC命令0、捕获/接触/驻留未到达，最终支脚离板2.952m。功能false、strict NOT_RUN；24.87秒新轨迹视频经关键帧、全段解码和数据SHA核验完成，4547冻结成员及原6条账本身份不变；原1e-9/50ms/物理门保持。详见[本次运行与视频](../results/STORAGE_EXPANDED_STATIC_RUN.md)，下方为历史记录。

## 当前结果：修复版第6次 STATIC 因存储预算停止（2026-11-07）

修复版已越过旧tick262故障，但本次在tick356、模型17.80秒触发16GiB总证据预算而自然停止（BLOCKED_STORAGE）。357次请求、183次发布经即时独立核验、356条native接近命令，终端NMPC命令0；最终支脚离板2.955m，捕获/首触/驻留未到达。完整独立评价在identity阶段被相同预算门阻塞，未执行物理重放；功能false、strict NOT_RUN。原五条FAIL保留、账本6/6，4,547冻结依赖身份不变；未追加运行。新24.7秒轨迹视频及全段解码/来源SHA检查完成，详见[本次结果与视频](../results/REPAIRED_STATIC_RUN.md)。67项C++、207项离线Python及三包791项检查通过。完整降落和真实50ms资格仍未验证；下方为历史记录。

## 当前入口更新（2026-11-06）

第262帧见证残差局部修复已通过固定完整P和独立Fraction核验，原1e-9门保持；实际Source前缀0—262同序重放已通过263观测/96发布，完整独立数学核验也已通过26400个当前P、246580份支持证书及19200个连续cell。相关回归及三包791项测试通过；原第5次功能FAIL及旧证据保持，第6次完整STATIC与actual-strict均未启动，尚不能确认完整降落。本轮授权为新预检起3小时、总证据12GiB，截止北京时间2026-11-06 21:01:18。详见[局部修复与证据](../results/OBSERVED_STATIC_WITNESS_REPAIR.md)。下方均为历史记录，后续范围以NEXT顶部为准。

## 上一轮入口记录（2026-11-05）

用户已明确批准追加唯一第5次完整STATIC，以及功能通过后的同版本actual-strict。新12GiB预检通过，截止北京时间2026-11-05 06:56:52；原账本已登记5/5，旧四次FAIL保留。提交2cfc575的准入门、149帧完整数学证据、新47+156 Python/63 C++及三包791测试、独立审查和完整版本封存均通过；第5次已在262帧按原1e-9门失败（竖直位置未来0.16秒端点差1.5714773171984775e-9），未到达终端控制/捕获/接触/驻留；原独立完整评价已自然封口，诊断complete=true、功能false、strict NOT_RUN；原始case和4,543冻结依赖身份一致，未触发时间/存储门。本轮按失败停止，不追加第6次或自动修复。见[本次验收记录](../results/OBSERVED_STATIC_FIFTH_ACCEPTANCE.md)，原数值/物理门保持，失败即停。

## 上一轮入口记录（2026-11-04）

本轮继续请求已落实为第148帧数值根因修复：精确中点冗余面不再误入基，原1e-9门及全部物理合同保持。旧输入0—148回放149请求、38ready、无失败，相关隔离测试和三个ROS包791项通过；完整前缀独立数学复核已通过149观测/38发布，新完整程序构建及32项局部集成测试通过，详见[本轮证据](../results/OBSERVED_STATIC_MIDPOINT_REPAIR.md)。完整任务账本仍4/4，未执行第5次或actual-strict，完整Goal未完成；新完整运行须明确追加尝试及重新起算预算。下方为保留的历史执行记录。

## 上一轮入口记录（2026-10-31）

第4次已实际执行，原账本现4/4，全部旧FAIL保留。新case的114/131独立通过，但148帧在原1e-9门下GLOBAL_ENDPOINT_NOT_TIGHT自然停止，未进入终端控制/接触；功能失败，actual-strict未准入。独立评价已自然封口，确认功能false、诊断complete=true；本轮按失败停止，不第5次、不自动修复重试。12GiB/6h授权未改变其它验收门，阶段Goal未完成。执行以 [NEXT](../plans/NEXT_DEVELOPMENT_PLAN.md) 顶部为准。

## 当前执行入口（2026-10-26 有界候选停止）

按[下一步计划的“有界的观测驱动离线闭环”](../plans/NEXT_DEVELOPMENT_PLAN.md)执行：复用既有控制/接触模块，最多两个完整算法候选，同时验收因果来源50 ms、真实消费窗口、当前状态可达性与命令实际采用；无有效机制或两轮失败即明确BLOCKED，不继续自动扩展局部审计。完整Goal仍未通过。新完整源报告全部native并保留原数值门，旧静态native60等实验门及其STOP只保留在原作用域，不再等待该口径确认。

当前状态为 **BLOCKED_ALGORITHM_DECISION / [[GOAL:BLOCKED]]**：已按原记录复核并停止工作集候选，剩余1个候选尚未准入，详见SYSTEM当前事实与NEXT剩余工作。恢复须先登记一个不同且完整收益可说明的机制，不自动重跑旧路线；已保存原型、CSV和失败证据。名义模块通过不能代替完整观测闭环。

以下段落保留历史事实；其中“最新/唯一当前入口/下一任务”均指记录当时，不得覆盖上面的当前入口。

2026-10-25最新：同次所属叶四行集位置核已执行并STOP直接发布。原275P/1100实际非负证书合法，但仅12/24组紧致、完整200cell窗口0ms；升沉最大间隙92.977mm，最小理想脚点预算65.395mm，原5mm门不改。三重轴乐观联合工作减少88.90/88.25/92.11%不能弥补窗口失败，不接源或补LP救门。两报告2011851B同SHA3bb3d7e6…089435，数学C++仅一次；两空树各9GTest/8Python、各734旧Python和原包791通过，20203B真实夹具/首次读者顺序错误/全部输入失败保留。见SYSTEM §14.187及[验证与证据](../results/CONTACT_OWNED_ROWSET_ENDPOINT_VALIDATION.md)。用户已明确新完整源按原求解器数值门和完整50ms验收、报告全部native，旧静态native60及STOP不改。唯一当前入口NEXT：推进不依赖失败行集直接发布的完整因果算法；source/adoptable/fullgoal=false，真实命令接触驻留恢复仍未验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：当前四系数收缩完整审计完成。原275目标/105486保留行、272完整pre/post P及1088返回全部核同；992公共owner返回逐非计时位型一致，补齐96次真实另流返回且不拼时钟。全部证书在收紧后的当前P仍有效，原574缓存/125native/1012pivot完整计入；三重轴必要认证下界537/732/442未超15%联合预算，只能UNKNOWN，不能称性能通过。两报告6177012B同SHAf425cca8…ead566，两复制各12新/722旧Python及原三包791全过；105275B真实完整夹具及全部失败保留，无新LP/producer/controller。见SYSTEM §14.186及[验证与证据](../results/CONTACT_CURRENT_CONTRACTION_SUPPORT_AUDIT_VALIDATION.md)。唯一当前入口NEXT：基于本次真实四行集核新的联合算法，不漏真实contract/native/逐pivot/P-RHS/初始化输出；完整源计数域澄清尚待答复，原门不改。原160ms理想窗、假定50ms后110ms和成本STOP不变，source/adoptable/fullgoal=false。完整50ms源及真实命令接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：完整查询/端点共同参考有限核验完成。原275P/105486行/1100+1088证明及全部时钟STOP重核；1100端点证书常数平移有效、C++与独立读者参考系数逐位同。原参考baseline/物理窗110/160ms，新共同参考95/160ms，假定50ms后仍110ms，没有再延长原160ms；仅换参考不减少q/族投影，完整性能路线STOP。两报告1973688B同SHA63f1b79b…9dfd1e，两空树各11GTest/17Python、各705旧回归及原三包791全过；15544B完整heave P/证明/边界夹具与全部错误保留，无新LP/完整producer/controller。原core85.295005/owner62.462777ms失败不变，source/adoptable/fullgoal=false。见SYSTEM §14.185及[验证与证据](../results/CONTACT_CAUSAL_QUERY_REFERENCE_PREFLIGHT_VALIDATION.md)。唯一当前任务见NEXT：先冻同时减少真实收缩与全局位置发现的完整原因果算法，不能省略cap/逐pivot/初始化/输出或把名义中心当实际状态。完整50ms源及真实命令接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：同方向已付证书生命周期审计完成并STOP。原12owner/251frame/47657记录、1929初始化step及全部286次owner超50ms保留；1088个过去返回在当前完整P证书有效，但123叶收缩提案弱化、149叶中性，不能推广缓存。两最终报告12125528B同SHA5f022e8b…6d28d、各18新Python及687旧回归、原三包791全过；44668B真实原P/过去证书反例及全部失败保留，无新LP/producer/controller。原160ms理想窗/假定50ms后110ms与core85.295005/owner62.462777ms STOP不变，真实源/交接/采用钟null，source/adoptable/fullgoal=false。见SYSTEM §14.184及[验证与证据](../results/CONTACT_CAUSAL_CERTIFICATE_LIFECYCLE_PREFLIGHT_VALIDATION.md)。唯一当前任务见NEXT：先写不预付旧current支持/参考的完整原因果查询与共同参考理论/构建合同，不继续复用变体或以局部机会拼源资格；完整真实命令接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：证书覆盖/收缩中性有限只读审计完成。固定最后位置族在全部272叶削弱乘积提案（80叶也削弱幅值），路线STOP；原已付严格L/族的合法先覆盖安排因缺拒绝证书和refresh账本为UNKNOWN。物理函数全span支配保留全部275模型/证明，完整200cell精确相等，三重轴构建+评估993/913/951过原25%工作门，仍为160ms理想窗/假定50ms后110ms，不能当实测速度或采用窗。两读者4439783B同SHA7c1e485e…9ab03a、各26新Python及661旧回归、原三包791全过；45416B真实原P反例和全部失败保留，无新LP/producer/controller。原core85.295005/owner62.462777ms成本STOP不变，source/adoptable/fullgoal=false。见SYSTEM §14.183及[验证与证据](../results/CONTACT_CERTIFICATE_COVERAGE_PREFLIGHT_VALIDATION.md)。唯一当前任务见NEXT：核同方向已付证书的因果生命周期，先校行/坐标/版本/代次，不用归档λ预付新源或单块机会推广。完整50ms原因果源、真实命令可达可采用窗及接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：全轴位置唯一完整193事务已STOP。24组/1100端点/1088系数全部完成，原完整连续理想窗110→160ms、假定50ms后110ms；23native含12phase。数学通过但core85.295005ms/最长原owner62.462777ms未过25/10.290698，完整父334.442459ms。两独立报告同SHA8ddbc0a8…39ed9；两树38CTest/379GTest、交付23新Python/638旧回归及原791通过，25404B实际P成本FAIL夹具/全部原流输入失败基线保留。源/交接/采用钟null，原任务实际状态可达性未绑定，source/adoptable/fullgoal=false。见SYSTEM §14.182及[验证与证据](../results/CONTACT_GLOBAL_POSITION_PUBLICATION_VALIDATION.md)。唯一当前入口NEXT：先做已冻结证书覆盖/因果收缩中性/物理函数支配有限只读前置门，不重跑已STOP候选或盲接源/cal/controller；完整实际命令接触驻留恢复仍待验收。以下日期段均为历史索引。

2026-10-25历史：全局必要性/物理函数只读前置门完成。原275P/105486行不变，两个局部失败均被其它原owner严格L支配，24全局位置支持过原1e−9；本次完整200cell理想窗从110增至160ms，假定50ms后110ms。两报告463537B/同SHA4f07e46b…724685，原局部STOP及全部失败/输入/基线保留。两树各26新Python、42旧联合需求和570旧证书/源安全回归、原三包791通过；25324B真实P反例保留，无新LP/producer/controller。原193传感器里程计身份已核，但来自预设coasting，命令驱动原任务状态/可达性仍unknown；源/交接/采用钟null，source/adoptable/fullgoal=false。见SYSTEM §14.181及[验证与证据](../results/CONTACT_GLOBAL_PHYSICAL_PUBLICATION_PREFLIGHT_VALIDATION.md)。唯一当前任务见NEXT：执行已先冻全轴位置发布完整必要事务；完整因果50ms与真实命令接触驻留恢复仍待验收。以下日期段均为历史索引，不是其它当前入口。

2026-10-25历史：联合需求发布固定193事务已唯一执行并STOP。两个局部支持间隙未过原1e−9门；3566已记录证书有效，但仅844/1088系数，完整新200cell/窗口未执行。已执行失败前缀core58.507653ms/最长owner54.175026ms超25/10.290698，父315.730592ms；实际58native含33phase，完整协议native门仍null。两树36CTest/365GTest、最终42Python、各570旧回归及全仓791通过，24556B真实原P反例和所有原始流/失败/基线保留，CLI锁定不重跑。见SYSTEM §14.180及[验证与证据](../results/CONTACT_DEMAND_PUBLICATION_TRANSACTION_VALIDATION.md)。唯一当前任务NEXT：先做全局必要性/物理函数发布有限只读前置门；完整源50ms、可达可采用窗和实际命令接触驻留恢复仍未验收。

2026-10-25历史：联合需求发布的Frame::proposal无发现入口与原193 owner身份前置验收完成。原QR/完整负项展开/full rhs/box残差认证复用，族不足真实box回退；不调用LP/下界、不授tight/非空、不恢复失效，旧solve默认保持。275模型按原12分区元数据绑定，全部原流/输入散列核过。两树各35CTest/352GTest、15新Python、570旧证书/源安全回归及全仓791通过，旧默认合成对照全部非计时位型同。固定193完整窗口/成本事务尚未实现或运行；唯一当前任务见NEXT，源50ms、可达可采用窗与实际命令接触驻留恢复均未验收。见SYSTEM §14.179与[验证及证据](../results/CONTACT_DEMAND_PUBLICATION_PRIMITIVE_VALIDATION.md)。

2026-10-25历史：函数型支持前置门完成，原24组/617负项证明逐条核过，两报告同SHA48fe3adc…853d7。单独预计算C已有槽逆/QR缓存，不能再计准备收益；正部截取566项超原紧致性门、最大z 1.071m/roll 1.221rad。保留实际native业务时，即使其它支持免费，同次最乐观账本仍72.317491ms>50（非新运行/下界）。独立C/表示路线停止，未运行LP/源或昂贵原型。两树19新/48旧Python及全仓791通过，25456B真实反例/全部原输入失败基线与外置证据保留。见SYSTEM §14.178及[验证与证据](../results/CONTACT_FUNCTIONAL_SUPPORT_PREFLIGHT_VALIDATION.md)。唯一下一入口NEXT：直接实施已先冻联合需求发布完整窗口必要事务，改变实际发现/系数提案业务，尚未代码/实测；完整源50ms、及时可达可采用窗、真实命令接触驻留恢复仍未验收。

2026-10-25历史：36个支持界变宽的只读审计完成，原275P/105486行与截断基线不变，两独立目录报告逐字节同。36项均从旧稀疏证书转为完整后端证书，rhs贡献92.88%～99.90%；即使候选residual/padding免费，36项仍超原质量门。旧证书基27项严格KKT，9项不严格可行（最大系数空间违反3043.82），不能把请求numeric stop当作该证书最终基/可行点；所有上界仍有效，不推物理不可行。两树19新Python/23旧读者及全仓791通过，未启动LP/源；48788B三原P反例和所有失败/基线/原始输入/外置证据保留。见SYSTEM §14.177及[验证与证据](../results/CONTACT_SUPPORT_WIDENING_AUDIT_VALIDATION.md)。候选STOP不变，唯一下一入口NEXT：先完成面向完整时间窗的函数型非负支持证书理论/构建及完整工作量门，不再调旧warm/舍入或盲接源。完整源50ms、及时可达可采用窗口和真实命令接触驻留恢复仍未验收。

2026-10-25历史：当前P复验可行基回退唯一成对原语已STOP。候选2738查询/513native、完整649.204558ms>25；默认冷槽原CPU1s终止，2472完整记录后截断、完整总数/钟null。共同前缀36个新U超原1e−9质量门，全部5210完整记录的原行证书有效仍不能称成功。两树35CTest/340GTest、14新Python、24旧模块各570项及全仓791通过；16384B实际原P反例与全部截断/失败/输入/旧baseline/外置证据保留，默认false/原solver/物理/GT边界保持。见SYSTEM §14.176及[验证与证据](../results/CONTACT_FEASIBLE_BASIS_PRIMAL_FALLBACK_VALIDATION.md)。唯一后续入口NEXT：先做已冻支持界变宽有限只读根因审计，禁止重跑或调该候选。完整源50ms、及时可达可采用连续窗和真实命令接触驻留恢复的完整目标仍未验收。

2026-10-25历史：有限原因果成本诊断完成，原251/47657数值事件/275P同一，两报告逐字节同；当前1650查询/165native、系数1088/125native已分清。插桩关键分区support52.792770ms本身>50，日志与后续传输全免费仍60.764018ms，停止日志/表示/准备分配微优化；原源与诊断CLI继续STOP，不拿本次92.502072ms对旧95.515614ms推加速。两树21CTest/206GTest、最终24Python、旧9模块与全仓791通过，所有初始化/慢帧/失败/输入/证据保留。见SYSTEM §14.175及[验证与证据](../results/CONTACT_CAUSAL_COST_DIAGNOSTIC_VALIDATION.md)。唯一下一入口NEXT：实施先冻的当前P复验可行基原始回退必要原语；原Session已有warm，只有经完整P核验后才选既有primal接口，尚未代码/实测。完整源50ms、新可达采用连续窗、实际命令接触驻留恢复及完整目标未验收。

2026-10-25历史：原因果工作只读审计完成，47657记录/275P/3012分区帧及全部1929初始化步骤闭合，两报告逐字节同。原193最后roll分区95.515614ms>50，新方向未请求；精确支持义务为1650当前+1088系数=2738，96次系数无cap变化，aggregate native分项仍未知，不能把差值当热点或拼接另一事务。两树20Python、13旧读者/11旧源安全门及全仓791通过，未改共享C++或启动源/solver；历史2个附属文件身份缺口及读者首轮schema失败完整留证。见SYSTEM §14.174及[验证与证据](../results/CONTACT_CAUSAL_WORK_REQUIREMENT_AUDIT_VALIDATION.md)。性能推广仍STOP，唯一下一入口NEXT：实施已先冻的一次有界成本诊断，分离支持/构造/同步输出，尚未实现/执行；完整源50ms、新可达采用窗、实际命令接触驻留恢复及总目标仍未验收。

2026-10-25历史：原支持工作区复用唯一完整core25.346905ms>25失败并STOP/CLI锁定，726非计时字段/类型/binary64及24/1100/550、617负项证明、upper77/native26保持。原残差堆分配确已消除，但不能据此授成本资格；不调容量/容器/Eigen/线程/门或重跑。两树34CTest/332GTest、新47Python、13旧读者/11旧源安全门及全仓791零错误失败跳过，446个C++/CMake实际后全部同，2764B失败夹具和全部证据保留。见SYSTEM §14.173及[验证与证据](../results/CONTACT_SUPPORT_WORKSPACE_EXECUTION_VALIDATION.md)。唯一下一入口NEXT：直接实施已先冻原因果必要工作只读审计，停止这条微优化路线；尚未实现/执行，不拼接不同实际时钟、不盲接完整源/cal/controller。原源50ms/新及时可达采用窗/真实命令接触驻留恢复与完整goal仍未验收。

2026-10-25历史：零邻点异常状态等价候选唯一完整core27.268933ms>25失败，固定候选STOP/CLI锁定；原726非计时字段/类型/binary64及24/1100/550、617负项证明、upper77/native26保持。两树34CTest/327GTest、新47Python、13旧读者/11旧源安全门及全仓791零错误失败跳过通过。失败原语仅本实验根显式编译启用，默认neighbor汇编及原owned probe整个ELF与3848039相同，未推广到默认路径、未重跑实际挑样本。见SYSTEM §14.172及[验证与证据](../results/CONTACT_ZERO_NEIGHBOR_EXECUTION_VALIDATION.md)。唯一下一入口NEXT：实施已先冻的原支持临时工作区复用合同，保留所有数学次序和缓存独立所有权，尚未代码/实测；分配请求计数不是耗时或25ms承诺。原完整源50ms/新可达采用窗/真实命令接触驻留恢复及完整goal未验收，全部失败/输入/基线/外置证据保留。

2026-10-25历史：const拥有快照/原200cell参考重叠唯一执行已完成，726非计时字段/类型/binary64全同，原24/1100/550、617负项证明及upper77/native26保持；完整core36.843101→26.455644ms仍>25，固定组合STOP/CLI锁定，不调共享/安排/线程/精度重测。两树33CTest/324GTest、新42Python、12旧读者/11旧源及全仓791零跳过通过，默认副本隔离、强拥有/错对象/空控制块拒绝与失败前缀保持，生产不改。见SYSTEM §14.171及[验证与证据](../results/CONTACT_OWNED_OVERLAP_EXECUTION_VALIDATION.md)。下一只NEXT直接实施已冻结零邻点异常状态等价原语合同，尚未代码/实测，不用操作计数授成本通过。原完整源50ms/新可达采用窗/真实命令接触驻留恢复及完整goal未验收，全部失败/输入/基线/外置证据保留。

2026-10-25历史：原族子矩阵只读审计确认每owner内7530个可能矩阵全部逐位不同，恰等于原实际分解数，精确复用上限0，冻结必要门失败，方向STOP/CLI锁定，不实现/调QR缓存。两复制独立reader同一报告；两树43新/39旧Python、32CTest/311GTest及全仓791零跳过通过，C++/生产未改，原输入/失败/证据全保留。见SYSTEM §14.170及[结果与证据](../results/CONTACT_FACTOR_GEOMETRY_AUDIT_VALIDATION.md)。下一只NEXT：实施已冻结的const拥有快照/独立原200cell参考重叠有限合同，再按原完整25/450门和726非计时逐位同验收；当前尚未实施或实测，原core仍36.843101ms>25，不能用机会账本报通过。完整源50ms/及时可达采用窗/真实命令接触驻留恢复与完整goal未验收。

2026-10-25历史：原行证书的逐位等价执行已完成，726记录全部非计时字段/类型/binary64位型与c5e6a33一致，保留617负项证明、upper77/native26及同cell4.992745mm。完整core44.690140→36.843101ms仍>25，固定组合STOP/CLI锁定，不调实现/参数重测或接完整源/cal/controller；全输入/失败/证据保留。两树32CTest/311GTest、新39Python、旧10读者/11模块及全仓791零跳过通过，Backend/solver/生产保持。见SYSTEM §14.169及[结果与证据](../results/CONTACT_EQUIVALENT_EXECUTION_VALIDATION.md)。唯一下一入口NEXT：依据完整成本账本先核不可变P拥有/复制、原分解与必要日志的工作图和可消除义务，冻结有足够完整成本空间的下一合同后才实现；不缩误差球/借档案/省必要输出。新完整窗/原因果源50ms/真实命令接触驻留恢复及完整goal未验收。

2026-10-25历史：原行族非负展开617个最终证明有效，upper173→77/native40→26，原24/1100/550和同cell4.992745mm过门，但完整core44.690140ms>25，固定执行STOP/入口锁定，不调数学参数重测或接完整源/cal/controller。两树31CTest/307GTest、新27Python、旧9读者/11模块及全仓791零跳过通过，默认旧门/Backend/solver/生产保持。见SYSTEM §14.168及[结果与证据](../results/CONTACT_COMPLETED_ORIGINAL_FAMILY_VALIDATION.md)。唯一下一入口NEXT为保持数值与原证明义务的执行成本合同，不能缩误差球/借档案/省必要输出；全部证据与原物理GT及离线门保持，新完整窗/原因果源50ms/真实命令接触驻留恢复及完整goal未验收。

2026-10-24历史：原275模型的六轴物理插值必要试验完成，24组/1100端点/550连续证明经两复制独立读者核验；同参考本cell预算5.896604→4.992745mm，通过原5mm必要几何门。但完整事务64.759ms>25ms、全部线程收齐50.393ms，固定候选按成本STOP，不重跑或搜索并发参数。两树24CTest/233GTest、新20/旧读者27Python、旧11模块及全仓791通过，原始流/迟到夹具/全部证据保留。见SYSTEM §14.160及[结果与证据](../results/CONTACT_PHYSICAL_INTERPOLATION_VALIDATION.md)；唯一下一入口NEXT，先解决完整数值事务重复计算。新完整窗口、50ms因果源与真实命令接触驻留/恢复仍未验收，完整离线目标ACTIVE。

2026-10-24历史：原193完整94个z叶的固定联合未来原行弦证书已完成一次实际试验。376端点/188连续证明经两复制独立读者核验正确，但连续间隙53.80/10.14µm、六轴本cell预算5.0393mm、临界算子50.647ms未过预冻50µm/5mm/25ms门，固定候选STOP；完整外层140.204ms仅局部记录，不是源50ms资格。两树23CTest/221GTest/新27Python、旧11模块及全仓791通过，原始流/失败夹具/全部证据保留，重跑入口锁定。见SYSTEM §14.159及[结果与证据](../results/CONTACT_CONTINUOUS_ROW_CHORD_VALIDATION.md)。只读归因证明固定其余五轴旧盒时预算线性下限5.009716mm，Frame事务29.589ms已超25ms；下一只从NEXT制定同时改善其余轴联合包络和全事务成本的合同；新完整窗/实际采用/命令接触驻留及完整离线目标仍未完成。

2026-10-24历史：共享严格见证选择已修正，原单叶新冷pair完整证书gap1.44e−11，内部2.18ms/完整外层33.20ms通过根因子事务门；不等于完整源50ms。只读原z94叶/564证书及200cell进一步证明固定当前边际Taylor/旧参考的乐观窗口上限仅140ms<160，后续须保留联合未来相关性。两树22CTest/213GTest/新21Python、旧源安全回归及全仓791通过；旧FAIL/全部证据保持，新pair锁定不重测。见SYSTEM §14.158及[结果与证据](../results/CONTACT_CURRENT_WITNESS_CHOICE_VALIDATION.md)；唯一下一入口NEXT，完整离线接触驻留目标仍ACTIVE。

2026-10-24历史：原193完整275模型的固定整类当前查询完成32/36组、1294/1650义务；独立Fraction与整数证书核验通过，pitch正p组紧致性失败后STOP。已定位本次已付native严格点被较差数值提案遮蔽，后置诊断不改原FAIL。z单轴66.22ms已超25ms门，父汇总TypeError及缺失实际交付时钟保持；仅修合成父路径，不重跑原输入。旧200cell仍110ms，没有候选完整新窗/源或命令接触成功。两树21CTest/204GTest/新20Python、旧安全回归及全仓791通过，证据全部保留。见SYSTEM §14.157及[结果与证据](../results/CONTACT_CURRENT_COHORT_SUPPORT_VALIDATION.md)；唯一下一入口NEXT，先修已定位见证选择，完整离线目标仍ACTIVE。

2026-10-24历史：原193六状态筛选模型/132真实请求的有限原生审计完成；准备1.549169ms，仅占原生47.236370ms的3.2796%，未过预冻20%优先门，停止allocation-only推广，未增加缓存或重跑source。132全原行证书/原严格点经Fraction与独立整数有理算术通过；对固定L的1e−9检查94/132，不能称新紧窗。两树原native7 GTest/新16 Python及全仓791通过，原C++/约束/profile不改。完整源、可采用可达窗与命令接触驻留仍未完成。见SYSTEM §14.156及[结果与证据](../results/CONTACT_NATIVE_RESOURCE_AUDIT_VALIDATION.md)。唯一下一入口NEXT；全部旧输入/失败/冻结基准/原始流及离线禁令保持。

以下为历史证据；连续原始支持候选已按117/120紧致性门停止（SYSTEM §14.132）。相关工具只读取冻结文件，不注册预测源或发送控制命令；未获得新的在线或下降资格。

2026-10-19当前：原193联合Bernstein诊断的完整独立数学、后置1203行GT及隔离冷重放通过，33 C++/15 Python通过；但窗口改善失败，交集仍110ms、旧源延迟286.453596ms后剩余0。固定原型按预定规则停止，不搜索阶数/分段。真实新方向的当前稀疏基乘子失去非负性是一个已定位原因，并非物理不兼容证明。见[负结果与证据](../results/CONTACT_BERNSTEIN_DEVELOPMENT_PROBE_VALIDATION.md)及对应REPLAY。H0/源与完整离线门仍FAIL，完整控制/接触、未见controller、完整50ms和公平矩阵待验收；无stage/commit/push。

2026-10-19最新：固定坐标追加基础3005帧/27384面/2160支持独立通过；29 C++/4 Python、原16080非时间同一、全冷重放通过。354 base含vendor与metadata实际恢复按CONTACT_INCREMENTAL_HALFSPACE_SOURCE_EVIDENCE_INDEX；全部作业终态。根叶最小z宽146.727mm，未达可用窗口，H0；下一步完整频率森林/局部收紧及实际窗口/控制接触，Goal ACTIVE，无stage/commit/push。

2026-10-19最新：原生连续误差包络20原/冷、4000 cell/72000区间独立通过；6 C++/5 Python及相关回归通过，完整200区间热mean .573ms、首次含构造max9.130ms。176 base与metadata实际恢复按CONTACT_NATIVE_CONTINUOUS_ENVELOPE_EVIDENCE_INDEX；原/冷作业均终态。仅数学算子，H0，完整增量源/实际窗口与观测控制接触、未见/公平/完整时限仍待验收，Goal ACTIVE。仅207个可重建.o/.a缓存回收，原输入/FAIL/可执行/档案保持；无stage/commit/push。

2026-10-19当前：状态相关原生gap收紧原/冷8060构造姿态、32240足区间80位及完整39/42独立验证通过；未改分量逐值同一。7新C++/5Python及原回归通过，构造对齐全约束可行3835→4101，20增高状态仍拒绝。不是实际窗口/执行轨迹；source批7/40>50ms保持，增量源/联合消费接线/完整闭环仍H0，Goal ACTIVE。见[验证](../results/CONTACT_NATIVE_GAP_TIGHTENING_VALIDATION.md)。

2026-10-19极值诊断：40精确可行外点均违反原频率乘积关系，对应原谐波候选均不满足原观测噪声；严格混合最多影响未来值28nm。6单元/父19、恢复源40与独立重放通过，支持下一步数据认证的局部系数收紧。见[验证](../results/CONTACT_HARMONIC_SUPPORT_REALIZABILITY_VALIDATION.md)。当前仍无完整源/窗口/执行资格，Goal ACTIVE/H0。

2026-10-18策略审计：五条原30s恢复任务的3000周期已从档案恢复核验，原下降内核10个case/2492行独立通过，11项相关测试通过。续接原4.79–5.08m参考即使连续允许下降仍需12.05–12.65s，均晚于下一实际恢复；旧harness无窗口/NMPC调用。此为旧策略局限，非物理不可能；新联合集合与可达proposed接近仍待完成，Goal ACTIVE。见[验证](../results/CONTACT_MISSION_POLICY_AUDIT_VALIDATION.md)。

2026-10-18最新：因果6DoF相对谐波候选完成10项C++/15项Python、相关5+4、3005帧独立数学及冷重放；局部有效预测mean7.173ms/max12.532ms，但原5mm捕获开发门FAIL。全部2426个origin的精确定义proxy及54966导出点已有独立必要排除，这不是观测物理不可能；H0，未开新cal/test/controller/plant。见[验证](../results/CONTACT_CAUSAL_HARMONIC_RELATIVE_VALIDATION.md)，完整Goal ACTIVE。

2026-10-18最新：原收缩/连续读者session2259/38993均已自然结束/exit0，不再poll或重启。连续包络4,000cell/4,020字段/8,020GT及20payload空目录重建通过；H0、完整时限/源/窗口未过。恢复入口见[重放说明](CONTACT_HARMONIC_CONTINUOUS_ENVELOPE_REPLAY.md)及[验证](../results/CONTACT_HARMONIC_CONTINUOUS_ENVELOPE_VALIDATION.md)。

2026-10-18当前：状态旋转集合与球乘积排除已完成独立验证；复现见[状态集合构建](CONTACT_STATE_DEPENDENT_ROTATION_ENCLOSURE_BUILD.md)、[排除构建](CONTACT_PRODUCT_BALL_CAPTURE_OBSTRUCTION_BUILD.md)。两模块全部进程已结束，数据/源码/退出码/恢复见各验证索引。仍H0且超50ms，不启动controller/SITL。

2026-10-18离线续接：全频率外包络与固定首时域连续中心映射入口见[外包络构建](CONTACT_HARMONIC_ENCLOSURE_DEVELOPMENT_BUILD.md)、[中心映射构建](CONTACT_HARMONIC_CAPTURE_CENTER_BUILD.md)。原父20读者与监督均已结束，58,304节点与中心开发门已独立通过，不再poll/重启。后续推进完整提前量/联合误差和连续/实时源，原型50ms仍未过，无控制/运行时资格。临时文件继续写/home；旧编译对象仅在完整封存与逐对象实际恢复后迁移，恢复图在中心RUN/compiler_cache_retention。当前结果见[记录](../results/CONTACT_HARMONIC_CAPTURE_CENTER_VALIDATION.md)。

2026-10-18恢复离线开发：原20个LP数值失败已逐例复现、保存矩阵并在同模型下修复，独立有理数/70位核验通过。原强制深度枚举另有确定预算障碍（静态需65535节点>8191），实际原输入仍BUDGET_EXHAUSTED，5mm与完整闭环尚未验收。下一步改进保留全频率覆盖的集合求界；旧失败/球/门保持，GOAL ACTIVE。复现入口见[构建说明](CONTACT_HARMONIC_NUMERICAL_QUALIFICATION_BUILD.md)，结果见[报告](../results/CONTACT_HARMONIC_NUMERICAL_QUALIFICATION_VALIDATION.md)。

2026-10-18最新：新g=.005派生源已通过离线条件H1资格接线；原Producer仍H0。两构建完整3005开发帧/恢复独立重放、相关105项及全新工作区791项通过。Runtime/执行资格和完整接触链仍为空，原5mm/全部FAIL不变，GOAL ACTIVE。见[报告](../results/CONTACT_SELECTED_SOURCE_QUALIFICATION_VALIDATION.md)。
2026-10-18最新：新g=.005的495cal+500test及独立raw审计全完成，五scene均100/100覆盖/支持通过；完整两构建1195990帧成本账本已实际恢复核验。仍H0/未登记，原5mm与完整窗口/NMPC/接触链未闭合。GOAL ACTIVE。见[报告](../results/CONTACT_SOURCE_TIMING_LEDGER_VALIDATION.md)。
2026-10-18最新离线：新g=.005连续条件包络完成两构建、完整3005开发帧及封存后独立重放；H0/未登记，固定500测试仍在4路并行。新球仍大于原5mm必要半径，完整窗口/NMPC/接触及未见/非对齐/完整上游未完成，GOAL ACTIVE。见[报告](../results/CONTACT_PROCESS_NOISE_CONTINUOUS_ENVELOPE_VALIDATION.md)。
2026-10-16最新：冻结Singer完成全新495cal，封存artifact后才生成500独立test，五场景均100/100 joint inside；995轨迹两实际构建、完整literal封存/实际恢复/独立重放通过。位置球future最小49.23mm，仍超过原5mm必要半径门，源未登记/H0，未见controller及完整链路未完成。所有FAIL/门/禁令保持，GOAL ACTIVE。见[报告](../results/CONTACT_SINGER_JOINT_CALIBRATION_VALIDATION.md)。

2026-10-16最新：只消费对齐观测的Singer生产者及201连续均值完成两最终8项测试/同原3005帧与独立恢复重放；57267粗点同冻结模型、548127密点独立差≤2.23e−16，输出溢出固定反例已修复并保留FAIL。新cal/test协议和controller保留seed冻结，尚未生成，H0/条件数学，未接控制。原球/FAIL/禁令保持，GOAL ACTIVE。见[报告](../results/CONTACT_SINGER_PREDICTION_SOURCE_VALIDATION.md)。

2026-10-16最新：原五development/原接纳下六个因果平移KF对照完成两隔离构建和独立完整恢复重放；纯CA拒绝，Singer按事前四通道门及排序锁T=.25s，50ms/1s位置max21.72/65.71mm（原28.06/239.58）。仅均值开发通过，H0/NOT_CALIBRATED，未启动新cal/test或控制；原球/全部FAIL/禁令保持，GOAL ACTIVE。见[验证报告](../results/CONTACT_SINGER_TRANSLATION_MODEL_VALIDATION.md)。

2026-10-16最新离线：相同KF位置历史、仅改截距的单因素对照完成两套3005开发帧/完整恢复独立重算，原v/a/姿态保持，但50ms/1s位置max32.016/243.852mm均劣于原28.056/239.576mm，按事前门拒绝。原模型/球/控制/全部FAIL保持，候选H0，GOAL ACTIVE。见[报告](../results/CONTACT_FILTERED_INTERCEPT_ABLATION_VALIDATION.md)。

2026-10-16最新离线：独立物理接触合同已事前冻结并从原5m完整重跑；新窗内首触仍反弹，连续驻留上限72.3ms<100ms，仍FAIL。新旧完整独立重积分、两套边界/数学回归与隔离3包791 tests通过；新视频回放该失败。旧捕获门/全部FAIL不变；续控修复及连续正证书仍待完成，GOAL ACTIVE。见[报告](../results/CONTACT_PHYSICAL_CONTACT_CONTRACT_VALIDATION.md)。

2026-10-16最新离线：原实际轨迹新增独立逐内部点驻留否定，上限81.395ms<100ms；原接触/反弹/82ms FAIL保持。原27 fixture完整实际/独立重放和两套边界回归通过，隔离3包791 tests通过。用户已批准保留旧捕获门、另建物理接触合同；新阶段及连续正资格待实现。GOAL ACTIVE，禁令保持。见[报告](../results/CONTACT_CONTINUOUS_DWELL_EXCLUSION_VALIDATION.md)。

> 最新仅ROS-free：驻留计时现按首触分段扣除接触前时间，原82ms FAIL不变；只具备时间接口/原步重放资格，完整controller/物理fixture回归与连续驻留仍待完成。见[构建](CONTACT_EVENT_SPLIT_DWELL_TIMING_BUILD.md)，所有禁令保持，GOAL ACTIVE。

> 最新仅ROS-free：静态/FULL显式源实际命令已连续驱动first-touch/rebound；首次接触在原Tc外、采样驻留82ms<100ms，主任务/空目录复现均FAIL。原约束/物理/时长不改；观测域闭环、连续资格和公平接触比较仍待完成。见[构建](CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_BUILD.md)与[报告](../results/CONTACT_ACTUAL_COMMAND_CONTACT_CONTINUATION_VALIDATION.md)，GOAL ACTIVE。

> 最新仅ROS-free离线：原观测估计/预测/连续包已入周期，五原30s完整恢复/独立核验，3000周期含事件及独立plant末尾max11.817ms、0miss。尚无窗口owner/NMPC/触地，像素与非对齐仍未资格；原禁令保持。见[构建](CONTACT_STREAMED_OBSERVATION_PROCESSING_BUILD.md)和[报告](../results/CONTACT_STREAMED_OBSERVATION_PROCESSING_VALIDATION.md)，GOAL ACTIVE。

> 当前仅ROS-free离线：已见五原development任务GNSS粗恢复/视觉续接完成，最终3000决策周期0miss、max13.192227ms；完整恢复/独立重放及全部FAIL留证。无窗口/NMPC/触地，未见controller/非对齐/上游与实际接触链仍未验收；原禁令及GT边界保持。见[构建](CONTACT_OBSERVED_COARSE_RECOVERY_BUILD.md)和[报告](../results/CONTACT_OBSERVED_COARSE_RECOVERY_VALIDATION.md)，GOAL ACTIVE。

> 当前只ROS-free离线：原121冻结输入117 Bound/4必要排除，该前轮之后的观测恢复/触地驻留尚未验收，见[构建](CONTACT_SLEW_COUPLED_CAPTURE_BUILD.md)和[限制](../results/CONTACT_SLEW_COUPLED_CAPTURE_VALIDATION.md)。本指南的SITL、在线接管、真实动态接触、正式采集和实机流程未获授权，完整离线未ACHIEVED。

> Runtime Control Ownership 离线测试使用[独立 C++17 构建入口](../reference/RUNTIME_CONTROL_OWNERSHIP_CONTRACT.md#9-构建与-ros-free-验证)，不需要启动本指南中的 ROS/PX4/Gazebo 流程。[2026-09-18 软件验收](../results/RUNTIME_CONTROL_OWNERSHIP_VALIDATION.md)不授权 Q1、terminal takeover、rate/thrust 发布或任何动态下降/contact；运行时 ownership 与独立恢复仍未验证。

## 1. 环境

推荐环境：

- Ubuntu 22.04。
- ROS 2 Humble。
- Gazebo Harmonic。
- PX4 SITL 和 MicroXRCEAgent。
- 与 PX4 分支匹配的 `px4_msgs` 工作区。
- OSQP `v1.0.0` 与 OsqpEigen `v0.11.2`。

示例环境变量：

```bash
export PX4_DIR="$HOME/PX4-Autopilot"
export PX4_MSGS_WS="$HOME/ws_sensor_combined"
export RELATIVE_MPC_PREFIX="$HOME/.local/relative-mpc/osqp-1.0.0-osqpeigen-0.11.2"

source /opt/ros/humble/setup.bash
source "$PX4_MSGS_WS/install/setup.bash"
export CMAKE_PREFIX_PATH="$RELATIVE_MPC_PREFIX${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
export LD_LIBRARY_PATH="$RELATIVE_MPC_PREFIX/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
```

已有求解器安装不必移动；把 `RELATIVE_MPC_PREFIX` 指向包含 `lib/cmake/osqp` 和 `lib/cmake/OsqpEigen` 的实际前缀即可。

## 2. 构建和测试

```bash
cd /path/to/ws_aruco_landing
source /opt/ros/humble/setup.bash
source "$PX4_MSGS_WS/install/setup.bash"

colcon build --symlink-install \
  --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source install/setup.bash

colcon test
colcon test-result --verbose
```

只构建主包：

```bash
colcon build --symlink-install \
  --packages-select moving_deck_sim aruco_detector aruco_precision_landing_cpp
```

## 3. 启动 SITL

默认静止甲板、安全高度：

```bash
./scripts/start_sitl.sh
```

脚本会启动 MicroXRCEAgent、PX4、Gazebo、甲板仿真、相机桥接、ArUco 检测器和控制器。非自动批量模式下必须在终端确认，控制器才会切换 Offboard 并 Arm。

常用场景：

```bash
./scripts/start_sitl.sh --scenario constant02
./scripts/start_sitl.sh --scenario constant
./scripts/start_sitl.sh --scenario sinusoidal
./scripts/start_sitl.sh --scenario heave_h1
./scripts/start_sitl.sh --scenario tilt_roll_pos_2deg
./scripts/start_sitl.sh --scenario rollpitch
./scripts/start_sitl.sh --scenario combined
./scripts/start_sitl.sh --scenario rigid_body_motion
```

无 GUI：

```bash
./scripts/start_sitl.sh --scenario static --headless
```

只验证参数和安全门：

```bash
./scripts/start_sitl.sh --scenario static --dry-run
./scripts/start_sitl.sh --scenario rollpitch --dry-run
./scripts/start_sitl.sh --scenario combined --dry-run
./scripts/start_sitl.sh --scenario rigid_body_motion --dry-run
```

动态 `rollpitch`、`combined` 和 `rigid_body_motion` 的下降、最终下降与主动接触控制会在启动前被拒绝。

### 3.1 Legacy 与 Marine 环境

默认环境是 legacy：

```bash
./scripts/start_sitl.sh --environment legacy --scenario static
```

它继续使用 `aruco_moving_deck.sdf`、`moving_deck` 和历史 UAV spawn，不改变 P9/P10 复现路径。

Marine M2 需要显式选择：

```bash
./scripts/start_sitl.sh --environment marine --scenario static
./scripts/start_sitl.sh --environment marine --scenario rigid_body_motion \
  --rendezvous-altitude 7.0
```

marine 使用 `aruco_marine_vessel.sdf`、`vrx_wamv_landing/vessel_body`、固定 `landing_deck` frame 和独立 `x≈-12 m` UAV launch platform。WAM-V visual 来自固定 VRX commit 的官方 mesh/PBR maps；海面启用 `waterlow.dae + WaveVisual + Gerstner shader` 的 dynamic visual-only VRX ocean。launch 会把既有 scenario 的 neutral deck z=`2 m` 转成 WAM-V vessel reference z=`0.2 m`，并用固定 `r_VD=[0,0,1.8] m` 恢复 `/simulation/deck/ground_truth` 的 deck-center 语义。Marine 启动脚本同时改用 `aruco_detector_marine.yaml`，legacy 继续使用历史 `aruco_detector.yaml`。

marine 只允许 GNSS rendezvous、视觉捕获、安全高度跟踪和 deck-motion shadow。以下命令必须在启动前失败：

```bash
./scripts/start_sitl.sh --environment marine --scenario static \
  --enable-relative-descent --dry-run
./scripts/start_sitl.sh --environment marine --scenario static \
  --terminal-contact-stabilization-shadow --dry-run
```

M2 已使用 VRX WAM-V 视觉资产并启用 VRX `WaveVisual`：`waterlow.dae` 顶点与 bump-map UV 由 Gerstner shader 随 simulation time 动态更新。它仍是纯渲染能力，没有 wave-driven vessel dynamics、RAO、Buoyancy、Hydrodynamics、wind 或 current；`MotionProfile` 仍是唯一 vessel motion source。M1 基础构建说明见 [Marine Scene 构建说明](MARINE_SCENE_BUILD.md)，M2 上游/资产/build/SDF/GUI 验证见 [VRX WAM-V 构建说明](VRX_WAMV_BUILD.md)。

### 3.2 甲板 6-DoF Shadow

默认参数启用独立 shadow，但不改变飞行控制。检查话题：

```bash
ros2 topic echo /landing/deck_motion_shadow/state
ros2 topic echo /landing/deck_motion_shadow/trajectory
ros2 topic echo /landing/deck_motion_shadow/status
ros2 topic echo /landing/deck_motion_shadow/trusted_horizon_s
```

Replay provenance 诊断使用三条只读标准消息 topic：

```bash
ros2 topic echo /landing/deck_motion_shadow/replay_provenance/odometry_timing
ros2 topic echo /landing/deck_motion_shadow/replay_provenance/update_input
ros2 topic echo /landing/deck_motion_shadow/replay_provenance/trajectory_origin
```

`odometry_timing` 记录 production callback sequence、ROS receipt time、PX4 sample/sync timestamp、filtered offset、最终 mapped odometry sample time、history reset/insert 以及 update 前 `Px4RosTimeMapper` checkpoint；`update_input` 原子记录统一 estimator event sequence、ArUco callback receipt、image sample time、relative deck pose、image-time UAV NED velocity 和 marker ID；`trajectory_origin` 用同一 estimator event sequence 记录 PREDICT 的 publish time 与 production estimator sample time。三条 topic 只供 Bag/offline replay 使用，不进入 controller、landing decision 或 estimator feedback。

Marine 使用 `rendezvous-altitude=7.0` 时应在 `/aruco/debug_image` 中确认 ID4/5/6/7 至少多个同帧可见，并检查：

```bash
ros2 topic echo /aruco/pose_source
ros2 topic echo /aruco/board_marker_count
ros2 topic echo /aruco/board_reprojection_rmse_px
```

正常远距来源应主要为 `PLANAR_BOARD_MULTI`；只有一个大 Marker 可用时才是 `FAR_SINGLE`，远距全部离开视场后才由 ID0/1/2/3 `MarkerSelector` 给出 `NEAR_SINGLE`。若多 Marker 可见但持续 `NONE`，先检查共面 SDF/calibration、CameraInfo、角点质量、法向与 reprojection RMSE，不要调 shadow 创新门掩盖视觉退化。legacy 环境仍保留历史 ID0/4/5/6 非共面日志和语义。

旧非共面 Board 的正式约 `5 m` 甲板相对高度 12 轮矩阵（runner 固定
`rendezvous_altitude_m=7.0`，因为甲板表面位于 world `z=2.0 m`）：

```bash
python3 scripts/run_deck_motion_shadow_experiments.py \
  --output results/deck_motion_shadow_relative_5m_<date>
```

当前相对方案冻结矩阵位于
`results/deck_motion_shadow_relative_5m_20260809`，结果为安全隔离 `12/12`、全性能
硬门 `2/12`。新运行必须使用新目录，不得覆盖现有正式 Bag。

Marine Planar Board 正式矩阵必须显式选择环境；runner 会自动启用
`--planar-board` 评测，并保存 scenario、controller 和 detector 参数快照：

```bash
python3 scripts/run_deck_motion_shadow_experiments.py \
  --environment marine \
  --output results/deck_motion_shadow_planar_marine_local7m_<date>
```

2026-08-13 IPPE-only 冻结结果位于
`results/deck_motion_shadow_planar_marine_local7m_20260813`：安全门 `12/12`、Planar
Board 门 `9/12`、完整 shadow 硬门 `0/12`，作为 static 法向修复前基准保留。
2026-08-15 RefineLM 后固定复验位于
`results/deck_motion_shadow_planar_marine_refinelm_local7m_20260815`：安全门 `12/12`、
Planar Board 门 `12/12`、完整 shadow 硬门仍为 `0/12`。后续新运行仍必须使用新目录，
不得覆盖任一正式 Bag。Future Twist causal diagnosis 已完成；旧固定 Bag production-math replay 因缺失 mapper prehistory 与跨 topic production event order provenance 未通过 equivalence gate。Replay-observable Marine 正式 4×3 已冻结在 `results/deck_motion_shadow_replay_observable_marine_4x3_20260830_07`：generation commit=`a0399b965addcdab7d1e709c20f5cca95ac8a2a9`、clean generation、12/12 Safety/Planar Board/timing/event-ordering/strict-equivalence PASS，`7464/7464` origins 配对，matrix worst mapped sample/filtered offset/sample-time error 全为 0。bag-order disagreement 仅 `static_s2=2`、`combined_s3=2`，production sequence 无 gap/duplicate。当前下一任务是 frozen `_07` 上的 estimator covariance / confidence validation，不回调 Board hard gate、SUBPIX 或 shadow current-pose filter。命令中的 `7.0 m` 是本地高度目标，不是相机到甲板的直接距离；不同正式矩阵不得未经证据声明严格等高非劣效。

单 Bag 重新评测：

```bash
python3 scripts/evaluate_deck_motion_shadow.py \
  results/deck_motion_shadow_relative_5m_20260809/static_s1/bag \
  --output results/deck_motion_shadow_relative_5m_20260809/static_s1/evaluation.json
```

Marine Planar Board Bag 单独重评测时增加模式参数：

```bash
python3 scripts/evaluate_deck_motion_shadow.py \
  results/deck_motion_shadow_planar_marine_refinelm_local7m_20260815/static_s1/bag \
  --planar-board \
  --output results/deck_motion_shadow_planar_marine_refinelm_local7m_20260815/static_s1/evaluation.json
```

`rendezvous_altitude_m` 是 PX4 local NED 原点上的高度目标，不是相机到甲板的直接距离；实际相对高度由 evaluator 报告。只有约 `5 m` 正式结果失败且证据明确指向视觉分辨率时，才以本地高度 `5.0 m` 运行同 seed 的约 `3 m` 无下降诊断：

```bash
./scripts/start_sitl.sh --scenario <scenario> --seed <seed> \
  --rendezvous-altitude 5.0 --headless --record
```

`3 m` 不替代 `5 m` 失败。当前相对方案在 `5 m` 的当前位姿和未来位置门已
`12/12` 通过，失败集中在未来 twist，因此没有触发新的 `3 m` 分辨率对照。
不要修改 `deck_motion_shadow.*` 门限后重跑正式 Bag。

固定 12 Bag 的 legacy estimator replay 可运行：

```bash
python3 scripts/replay_deck_motion_estimator.py \
  --matrix-dir results/deck_motion_shadow_planar_marine_refinelm_local7m_20260815
```

旧 Bag 缺 production callback timing provenance，因此该模式只保留历史根因复现能力，预期严格 equivalence 失败。正式 replay-observable Bag 必须要求记录 provenance：

```bash
python3 scripts/replay_deck_motion_estimator.py \
  --matrix-dir results/<replay_observable_smoke> \
  --require-provenance
```

最小 provenance smoke 只运行 `static seed1` 与 `combined seed1`，不启动正式 4×3：

```bash
python3 scripts/run_deck_motion_shadow_experiments.py \
  --environment marine \
  --scenarios static combined \
  --seeds 1 \
  --output results/<replay_observable_smoke>
```

runner 保持 `7.0 m` rendezvous safe-altitude 配置，并拒绝进入下降/接触状态。若 `combined` 因当前仿真边界不能完成最小诊断，可按同样方式将第二个 scenario 换成 `rigid_body_motion`，不得换 seed 追求更好数值。

replay 直接调用 C++ `deck_motion_estimator_replay`。正式 provenance 模式按 `update_input + trajectory_origin` 的统一 production sequence 恢复 INPUT/PREDICT 顺序，并用 `odometry_timing` checkpoint 重放 mapper；rosbag 跨 topic write timestamp 只保留为诊断，不再承担 callback tie-break，也不使用人为毫秒级 shift。严格门失败时返回非零并 fail closed。当前 frozen `_07` 已逐轮通过 strict replay；后续 covariance/confidence 分析必须只读取这一 frozen 数据，不得重新挑 seed 或修改 replay tolerance。完整契约见 [`FUTURE_TWIST_ESTIMATOR_CONFIDENCE.md`](../reference/FUTURE_TWIST_ESTIMATOR_CONFIDENCE.md)。

## 4. 跟踪模式

默认规则式跟踪：

```bash
./scripts/start_sitl.sh \
  --tracking-mode PREDICTED_POSITION_VELOCITY_FF
```

相对 MPC：

```bash
RELATIVE_MPC_PREFIX=/actual/osqp-osqpeigen-prefix \
./scripts/start_sitl.sh \
  --tracking-mode RELATIVE_MPC
```

MPC 求解失败或进入接触敏感终端阶段时自动使用规则式跟踪。启用 MPC 不会自动打开下降。

Fixed-lag innovation MPC shadow 默认关闭，只允许在 Relative-MPC family 的 safe-altitude 诊断中显式开启：

```bash
./scripts/start_sitl.sh \
  --environment marine \
  --scenario combined \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --enable-fixed-lag-innovation-mpc-shadow \
  --headless \
  --record
```

该开关只创建独立 shadow solver，并记录：

```text
/landing/fixed_lag_innovation_mpc_shadow/replay_provenance/control
/landing/fixed_lag_innovation_mpc_shadow/status
```

默认 YAML 参数为 `fixed_lag_innovation_mpc_shadow.enabled=false`。历史窗 `0.40 s`、recent/old 边界以及 `w_recent=1.0841008128249028`、`w_old=-0.24123558180605872` 都是冻结常量，不提供启动参数。正式验证使用：

```bash
python3 scripts/evaluate_fixed_lag_innovation_mpc_shadow.py bags/<bag>
```

该 evaluator 用 estimator receipt-time provenance 重建 history、candidate relative velocity、shadow previous control 与 shadow first control，并对 31-field numeric replay topic 做 strict equivalence；Ground Truth 不参与 strict replay。strict replay 任一 Bag 失败时脚本返回非零。

clean-commit paired validation 使用现有 safe-altitude runner 的 suffix/provenance 模式：

```bash
python3 scripts/run_deck_motion_shadow_experiments.py \
  --environment marine \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --prediction-reference-lookahead 0.45 \
  --velocity-ff-gain 0.25 \
  --scenarios static rollpitch \
  --seeds 1 \
  --episode-suffix baseline \
  --require-clean-git \
  --record-duration 30 \
  --output results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901
```

shadow 配对运行将 suffix 改为 `shadow` 并增加 `--enable-fixed-lag-innovation-mpc-shadow`。runner 会在每个 episode manifest 中记录 Git commit/dirty 状态，并在进入 safe-altitude tracking 后固定录制 30 s。生产 command/state A/B 隔离使用：

```bash
python3 scripts/compare_fixed_lag_innovation_mpc_shadow_ab.py \
  results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/<scenario>_s<seed>_baseline/bag \
  results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/<scenario>_s<seed>_shadow/bag
```

比较器固定取每个 Bag 首次 `WAIT_LANDING_WINDOW` 后的前 400 个 production trajectory-setpoint cycle。2026-09-01 clean-commit smoke 已证明该跨独立闭环比较方式不能形成无歧义同输入：static/rollpitch baseline-shadow 的首个 formal PX4 setpoint sim timestamp 分别错开 `1.060 s / 0.332 s`，400-cycle 窗内共同 timestamp 均为 0，因此 exact command isolation gate 按预注册规则失败并停止 dynamic seed 扩展。该工具保留为负结果复现，不得通过事后 cycle shift 或放宽容差用于 promotion。deterministic same-input isolation 已另行通过；复现命令为：

```bash
python3 scripts/evaluate_fixed_lag_innovation_mpc_shadow_same_input_isolation.py \
  results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag \
  results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

该 evaluator 不读取 Ground Truth，并固定使用 `1e-12 m/s²` production control/previous-control equality tolerance，同时在 static replay index `200` 注入一次 shadow-only failure。当前 frozen 结果为 `1200/1200` same-input production cycles 零 mismatch、注入后 production mismatch=`0`，结论 `FIXED_LAG_INNOVATION_MPC_SHADOW_SAME_INPUT_ISOLATION_PASS`。后续 dynamic baseline prerequisite 已在 clean commit `9539a7b` 执行，但 shadow-off `rigid_body_motion_s1_baseline` 出现 1 次 Ground-Truth false-open，因此 runner 按冻结计划停止，未运行任何 dynamic shadow/seed2-3。false-open 的 frozen-Bag 诊断命令为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_landing_window_baseline_false_open_reproducibility.py \
  results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1 \
  results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline
```

诊断冻结为 `ONLINE_RELATIVE_VELOCITY_ESTIMATION_FALSE_SAFE`：critical 1 s dwell 的 online/GT relative-speed max=`0.13525/0.20873 m/s`、direction cosine median约 `-0.021`，TargetStateEstimator deck-velocity vector error mean约 `0.205 m/s`，明显大于 PX4 UAV-velocity error约 `0.0676 m/s`。随后 fixed-lag direct relative-speed veto offline qualification 冻结为 `FIXED_LAG_LANDING_WINDOW_RELATIVE_SPEED_VETO_NOT_SUPPORTED`：candidate 能打断原 speed false-safe dwell，但 augmented replay 后续仍出现 GT horizontal-error false-open，且 held-out physically-safe direct-veto false-reject=`47.69%`。该结构不得接入 production Landing Window。multi-channel false-safe causal diagnosis 已进一步冻结 `TARGET_STATE_ESTIMATOR_VELOCITY_DOMINANT_WITH_INDEPENDENT_POSITION_ERROR`：velocity false-safe 为 deck-state-estimator dominant，position false-safe 为 deck/UAV mixed error，且 position false-safe 可持续超过 `1.00 s`；covariance 当前仅可诊断，不得直接作为 safety margin。复现主诊断可执行：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_landing_window_multi_channel_false_safe.py \
  --old-episode results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1 \
  --new-episode results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline
```

split-channel offline qualification 已完成：velocity persistent guard 冻结 `T_v=0.20 s` 并通过全部 held-out gate（availability=`100%`、false-open=`0`、true-safe false-veto=`0.1905%`）；position control-cycle guard 因 raw marker unsafe evidence 在 20 Hz control clock 上仅隔周期出现而无任何 frozen dwell 命中 mandatory horizontal false-open，冻结 `LANDING_WINDOW_POSITION_CAUSAL_GUARD_NOT_SUPPORTED`。完整复现命令为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/evaluate_landing_window_split_channel_causal_safety_guard.py \
  --primary-new-rigid results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag \
  --design-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  --design-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  --held-out-bag results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag \
  --held-out-bag results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

脚本按预注册规则在 position 未通过时返回非零。随后 accepted-marker causal max-envelope qualification 已完成：固定 `W_env=0.10 s` 后 design 五个 `T_p` 均 PASS 并选择 diagnostic `T_p=0.30 s`；held-out position availability=`100%`、position true-safe false-veto=`0/1050`，但 position-only hard gate仍因 static GT speed false-open失败。与 frozen velocity `T_v=0.20 s` 组合后 held-out false-open=`0`、GT-valid open retention=`100%`、combined true-safe false-veto=`0.1905%`，PRIMARY NEW rigid仍出现后续 horizontal/speed 两次 residual false-open，因此冻结 `LANDING_WINDOW_MARKER_EVENT_POSITION_ENVELOPE_GUARD_NOT_SUPPORTED`。复现命令为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/evaluate_landing_window_marker_event_position_envelope_guard.py \
  --primary-new-rigid results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag \
  --design-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  --design-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  --held-out-bag results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag \
  --held-out-bag results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag
```

该 evaluator 按冻结 hard gate 返回非零。combined residual false-open causal diagnosis 随后冻结 `COMMON_TARGET_STATE_ESTIMATOR_STATE_ERROR`：position residual 的 deck/UAV position-error median=`0.10396/0.05018 m`，velocity residual 的 deck/UAV velocity-error median=`0.20406/0.03457 m/s`，两次 residual 都是 20/20 deck error 更大；candidate availability=`100%` 但 unsafe evidence 只有 `30%/10%`，不满足 persistence-dropout 条件。复现命令为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_landing_window_combined_residual_false_open.py \
  --bag results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag
```

TargetStateEstimator joint fixed-lag innovation state reconstruction qualification 随后完成并冻结 `TARGET_STATE_ESTIMATOR_JOINT_FIXED_LAG_INNOVATION_STATE_RECONSTRUCTION_NOT_SUPPORTED`。position state accuracy 本身通过全部 held-out gate：`w_p_recent=0.2412413368420786`、`w_p_old=-0.09532652847865214`，position P95 ratio=`0.808–0.847`、aggregate RMSE ratio=`0.8111`；PRIMARY/static/rollpitch GT false-open均为 `0`。但 held-out true-safe false-reject=`138/285=48.42%`，velocity channel 参与 `135` 个，因此 reconstructed velocity 仍不得直接进入 Landing Window hard threshold。复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/evaluate_target_state_estimator_joint_fixed_lag_innovation_state_reconstruction.py \
  --design-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  --design-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s3/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag \
  --held-out-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s3/bag \
  --primary-new-rigid results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag \
  --static-challenge results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/static_s1_shadow/bag \
  --rollpitch-challenge results/fixed_lag_innovation_mpc_shadow_safe_altitude_20260901/rollpitch_s1_shadow/bag
```

该 evaluator 按冻结 safety gate 返回非零。随后 fixed-lag velocity safety-confidence discrimination diagnosis 严格只读取 `combined_s1 + rigid_body_motion_s1 + PRIMARY`，并触发 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_DIAGNOSIS_INSUFFICIENT_COHORT`：`HAZARD_FALSE_SAFE=101`，但 `TRUE_SAFE_RECON_FALSE_REJECT=12 < 20`，因此没有计算 feature AUC/LOEO，也没有读取任何 seed2/3/static/rollpitch reserved Bag。复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_fixed_lag_velocity_safety_confidence_discrimination.py \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  --diagnosis-bag results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag
```

该初始诊断按冻结 cohort gate 返回非零。cohort-expansion 计划随后已单独保存并提交；expanded diagnosis 只新增 `combined_s2 + rigid_body_motion_s2`，继续禁止读取 `combined_s3 + rigid_s3 + static_s1_shadow + rollpitch_s1_shadow`。复现 expanded diagnosis：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
python3 scripts/diagnose_fixed_lag_velocity_safety_confidence_discrimination.py \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s1/bag \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s1/bag \
  --diagnosis-bag results/fixed_lag_innovation_mpc_shadow_dynamic_safe_altitude_20260901/rigid_body_motion_s1_baseline/bag \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_combined/combined_s2/bag \
  --diagnosis-bag results/pirmpc_vff025_truth_gated_marine_20260831_rigid/rigid_body_motion_s2/bag
```

预期返回冻结负结论 `FIXED_LAG_VELOCITY_SAFETY_CONFIDENCE_FEATURE_SEPARATION_NOT_SUPPORTED`：cohort sufficiency PASS，但九个 feature 无一达到 pooled/LOEO gate。该非零退出是预期结果，不应通过选择 threshold/dwell、组合 feature 或重拟合 velocity coefficients“修复”。reconstructed velocity 继续禁止直接进入 Landing Window hard threshold。离线 direct speed-veto 资格审查仍可用 `scripts/evaluate_fixed_lag_landing_window_relative_speed_veto.py` 复现；Ground Truth 仅用于 offline scoring。

safe-altitude control-authority implementation 已完成，但默认关闭且尚未获得 active closed-loop 证据。启动候选只能使用：

```bash
./scripts/start_sitl.sh \
  --environment marine \
  --scenario combined \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --rendezvous-altitude 7.0 \
  --velocity-ff-gain 0.25 \
  --prediction-reference-lookahead 0.45 \
  --enable-fixed-lag-innovation-mpc-control-authority
```

脚本会拒绝非 Marine、非 `PREDICTION_INFORMED_REFERENCE_MPC`、`rendezvous-altitude < 7.0`、任何 relative/final descent 或 terminal-contact control/rehearsal 组合。active provenance 可用下列 Ground-Truth-free evaluator 检查：

```bash
python3 scripts/evaluate_fixed_lag_innovation_mpc_control_authority.py <bag>
```

正式 design A/B 已从 clean implementation commit `deb7818` 生成 `combined_s1 + rigid_body_motion_s1` 的 `baseline/control` 配对。两个 control Bag 的 active contract 都 PASS，但 `rigid_body_motion_s1_control` 因 Planar `diagnostic_frames_paired=false`（1425 个 diagnostic frame 中 1 个 pose-source frame 未配对）触发 Design Gate B FAIL，因此 held-out seed2/3 明确禁止继续，也不得 rerun seed1 搜索更有利 realization。tracking/readiness 结果与冻结结论见 `docs/results/FIXED_LAG_INNOVATION_MPC_SAFE_ALTITUDE_CONTROL_AUTHORITY_DESIGN_AB.md`。

residual-readiness diagnosis 已完成并冻结 `FIXED_LAG_POSITION_CONTROL_INCREMENT_NOT_SUPPORTED`。复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_fixed_lag_control_authority_residual_readiness.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_baseline/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_baseline/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

预期非零退出：position reconstruction 在两个 control residual tail 上 `122/122` 可用、helper provenance/solve/contract PASS，但 aggregate one-step horizontal-error reduction 仅 `2.4412e-05 m`，不允许继续实现 joint position+velocity candidate。

residual speed-headroom diagnosis 可复现为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_fixed_lag_control_authority_residual_speed_headroom.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

冻结结论为 `RESIDUAL_SPEED_CONTROL_AUTHORITY_LIMITED`：O1/O2/O3 mean one-step true-speed reduction=`0.0024265/0.0014776/0.0024521 m/s`，O3 material gate FAIL 且 binding=`63.93%`。因此不再实现 current-state/current-disturbance correction candidate。

constrained-oracle feasibility 可复现为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/evaluate_dynamic_readiness_constrained_oracle_feasibility.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

冻结结论为 `DYNAMIC_READINESS_STRUCTURAL_CONTROL_HEADROOM_EXISTS`：在原 `1.5 m/s^2` acceleration、`0.25 m/s^2/cycle` slew、1.00 s horizon 下，combined/rigid OUTER feasible=`306/581=52.67% / 299/581=51.46%`，INNER feasible=`127/581=21.86% / 114/581=19.62%`。INNER 是真实 `0.15 m / 0.15 m/s` 二维圆约束的严格充分条件，因此当前 benchmark 不是 frozen control limits 下物理不可达；GT future deck acceleration 仍仅用于 offline feasibility oracle。

minimum-preview diagnosis 可复现为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_dynamic_readiness_minimum_preview_horizon.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

冻结结论为 `DYNAMIC_READINESS_SHORT_PREVIEW_SUFFICIENT`：在 full-future INNER cohort 上，`H=0` current-GT-acceleration ZOH 已恢复 combined `126/127=99.21%`、rigid `114/114=100%`，因此 `H50=H80=0.00 s`；`H=1.00 s` 两场景均 100% 复现 full-future provenance。该结果只证明 ZOH forecast model 的可行性，不证明同一 command sequence 对真实 future disturbance 仍可行。

causal-ZOH shared-sequence feasibility 可复现为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/evaluate_dynamic_readiness_causal_zoh_shared_sequence_feasibility.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

冻结结论为 `CURRENT_ACCELERATION_ZOH_SHARED_SEQUENCE_PARTIAL`：full-future INNER cohort 精确复现 `127/114`，H=0 ZOH-only feasible=`126/114`；要求 actual-future 与 current-ZOH 共享同一 legal `u[0..19]` 后，combined shared=`83/127=65.35%`、rigid=`75/114=65.79%`。因此 current-ZOH 与真实 future 的 feasible-control sets 有稳定交集，但未达到预注册 `80%` runtime-design 前置门。

shared-sequence preview robustness diagnosis 可复现为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_dynamic_readiness_shared_sequence_preview_robustness.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

冻结结论为 `SHARED_SEQUENCE_ROBUSTNESS_SHORT_PREVIEW_SUFFICIENT`：H=0 精确复现 combined/rigid shared=`83/75`，H=1.00 精确复现 full-future=`127/114`；H=0.10 s shared/full-future=`77.17%/78.07%`，H=0.20 s 已达到 `99.21%/100%`，所以 `SH50=0.00 s`、`SH80=SH90=0.20 s`。GT preview 仍只用于 offline upper-bound，不具 runtime 授权。

online predictor 0.20 s acceleration qualification 可复现为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/evaluate_dynamic_readiness_online_predictor_0p20s_acceleration.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

预期冻结负结论 `ONLINE_0P20S_ACCELERATION_FORECAST_CONTROL_OVERLAP_NOT_SUPPORTED`，脚本因此返回非零。两个场景 causal availability=`100%`、future-published usage=`0`、nonfinite=`0`，但 current production trajectory acceleration 在 0–150 ms 内完全常值；combined/rigid pooled acceleration-vector RMSE=`0.9861/1.0272 m/s²`，actual-vs-online shared/full-future 仅 `3/127=2.36% / 1/114=0.88%`。不得通过扩大 preview horizon 或放宽 gate 修复。

causal acceleration-evolution diagnosis 可复现为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
/usr/bin/python3 scripts/diagnose_dynamic_readiness_causal_acceleration_evolution.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control/bag \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control/bag
```

预期冻结负结论 `CAUSAL_0P20S_JERK_FORECAST_NOT_SUPPORTED`，脚本因此返回非零。E0 baseline 精确复现 shared=`3/1`；E1 availability=`99.21%/100%`，但 pooled acceleration RMSE 从 `0.9861/1.0272` 恶化到 `1.2141/1.3185 m/s²`，shared/full-future 只有 `5/127=3.94% / 1/114=0.88%`。不得调 history window、filter、gain、clipping 救结果。

acceleration-source architecture diagnosis 可复现为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
source install/setup.bash
/usr/bin/python3 scripts/diagnose_deck_motion_acceleration_source_architecture.py \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/combined_s1_control \
  results/fixed_lag_innovation_mpc_control_authority_design_20260901/rigid_body_motion_s1_control
```

预期冻结正结论 `QUADRATIC_FIT_OVERRIDE_DOMINANT_ACCELERATION_ERROR`。两场景 formal replay 均 `622/622` origins strict-equivalent，full-future cohort=`127/114`、F0 shared=`3/1` 精确复现；K0 availability=`100%`，horizontal acceleration RMSE 从 F0 `0.96665/1.01012` 降到 `0.39717/0.37237 m/s²`，RMSE ratio=`0.41087/0.36864`，current-ZOH shared count=`10/15`。这只定位 production quadratic-fit override 是主要 acceleration error layer，不授权直接 source switch。

Fitted-velocity measurement semantics diagnosis 已冻结 `FITTED_VELOCITY_SOURCE_INACCURATE_OR_LAGGED`；随后 velocity source architecture diagnosis 严格只读取 `combined_s1_control + rigid_body_motion_s1_control`，两个场景 strict replay=`622/622` exact、full-future INNER=`127/114` exact、Kv/Fv source availability=`100%`、future usage/invalid variance=`0`。Fv baseline 精确复现 `0.24780/0.24053 m/s` 与 best lag `0.15/0.10 s`；Kv current RMSE=`0.19697/0.19519 m/s`、Kv/Fv=`0.79489/0.81148`、best lag=`0.15/0.15 s`，两场景都未通过预注册 `<=0.75×Fv` 与 `<=0.15 m/s` gate，因此冻结 `UNDERLYING_KF_VELOCITY_NOT_SUPPORTED`。手工 R-scale、Fv/Kv runtime source switch 与基于现有 velocity source 的 observer route 全部禁止。position-innovation acceleration information diagnosis 随后仍只读取相同两个 design Bag，strict replay=`622/622` exact、full-future INNER=`127/114` exact、innovation availability=`100%`、future usage=`0`、median query age约 `0.028 s`；但 directional-improving=`39.37%/47.37%`，GT projection-oracle/K0 RMSE ratio=`0.89088/0.85507`，未通过预注册 `>=70%` 与 `<=0.70` gate，因此冻结 `POSITION_INNOVATION_ACCELERATION_INFORMATION_NOT_SUPPORTED`。禁止继续在相同数据上调 current-innovation gain/window。随后 Singer / first-order Gauss-Markov acceleration model diagnosis 仍只读取相同两个 design Bag；五个预注册共享 `tau=0.25/0.50/1.00/2.00/4.00 s` 在两个场景都保持 availability=`100%`、future usage=`0`，但 10 个 episode×tau 的 best lag 全部仍为 `0.30 s`。combined 最小 current RMSE=`0.35150 m/s²=0.885×K0`，rigid 最小=`0.33857 m/s²=0.909×K0`；current-ZOH shared 最多分别 `18/127`、`18/114`，未通过预注册 RMSE/lag/shared gate，因此冻结 `SINGER_ACCELERATION_MODEL_NOT_SUPPORTED`。Singer route 已关闭，禁止加密 tau grid 或借此调 jerk/measurement noise。随后 ideal relative-position information upper-bound diagnosis 保持同一 accepted timing/status/UAV input/CA F/Q，只替换 horizontal measurement value：O1 ideal value + production R 把 combined/rigid RMSE 降到 `0.24767/0.22928 m/s²`、shared 提到 `26/127`、`30/114`，但 best lag 都仍是 `0.30 s`；O2 再把 offline horizontal std 固定 `1e-6 m` 后 best lag 变为 `0.00 s`、shared=`46/127`、`45/114`，却出现 acceleration spike，RMSE 恶化到 `1.15360/0.48343 m/s²`。冻结 `POSITION_ONLY_CA_INFORMATION_PATH_NOT_SUFFICIENT`；禁止直接据此缩小 production R。随后 UAV-origin input-consistency upper bound 冻结 `POSITION_UAV_ORIGIN_CA_PATH_NOT_SUFFICIENT`：recorded UAV horizontal velocity 相对 physical oracle RMSE=`0.08271/0.07920 m/s`，accepted-interval origin-displacement RMSE=`2.760/2.629 mm`，ideal UAV velocity 可降至 `0.215/0.103 mm`；但 U0 current RMSE=`0.37232/0.35111 m/s²`、best lag仍 `0.30 s`。U1 ideal-position+ideal-UAV current RMSE=`0.21603/0.20034 m/s²`、shared=`30/34`，仍保留 `0.30 s` lag；U2 near-exact position trust 将 lag降到 `0.00/0.05 s`、shared=`58/61`，但 spike 仍使 RMSE=`1.12990/0.41098 m/s²`。因此 origin-only、near-zero-R、position-only CA local rescue 全部关闭。ideal deck-velocity observation information upper bound 随后冻结 `IDEAL_DECK_VELOCITY_OBSERVATION_REALISTIC_NOISE_SCALE_SUPPORTED`：V0 在 production recorded position/UAV-origin input 上追加同 sample-time ideal deck velocity observation（固定 `σ_v=0.10 m/s`），combined/rigid current acceleration RMSE=`0.08253/0.08587 m/s²`、RMSE/K0=`0.20779/0.23060`、best lag=`0.15/0.15 s`、shared=`63/127`、`54/114`，两场景完整 material-recovery gate PASS。该结论只授权继续研究 runtime-observable deck-velocity source，不授权 Ground Truth、Fv、Kv 或普通 GNSS velocity 进入 production。随后 raw `/deck/gps/velocity` qualification 使用同一两个 design Bag；manifest 明确 `gnss_profile=ideal`，raw value相对 physical deck velocity误差为 `0`、formal causal availability=`100%`，但5 Hz source在 visual INPUT 的 sample-age P95约 `0.176 s`。同一 GNSS record最多更新一次后，combined/rigid acceleration RMSE=`0.15737/0.16745 m/s²`、RMSE/K0=`0.39623/0.44970`、shared=`51/127`、`46/114`，只有 best lag=`0.25/0.30 s` 未通过 `<=0.15 s` gate，因此冻结 `RAW_GNSS_VELOCITY_TIMING_OR_RATE_INSUFFICIENT`。随后 fixed-lag/OOS CA replay 只使用截至最近 accepted visual event 已 release 的5 Hz GNSS，按 header/sample time插回历史并完整重放 origin compensation；future release/sample usage、duplicate identity、replay/nonfinite failure均为0，但 combined/rigid OOS0 RMSE=`0.17180/0.16845 m/s²`、shared=`48/127`、`46/114`、best lag仍=`0.30/0.30 s`，冻结 `DECK_MOTION_FIXED_LAG_OOS_GNSS_VELOCITY_NOT_SUPPORTED`并关闭当前5 Hz GNSS route。visual first-derivative evidence coverage audit 已冻结 `VISUAL_FIRST_DERIVATIVE_DECK_MOTION_CA_NOT_YET_COVERED`；随后固定历史 `0.20 s` trailing-quadratic derivative、minimum samples=`6`、fit span=`>=0.15 s`、`sigma_v=0.10 m/s` 做 9-state CA observation qualification。combined/rigid visual deck-velocity RMSE=`0.15631/0.16588 m/s`、P95=`0.25401/0.27725 m/s`，source-quality均FAIL；D0 acceleration RMSE=`0.75707/0.80470 m/s²`、best lag=`0.30/0.30 s`、shared=`4/1`，冻结 `VISUAL_FIRST_DERIVATIVE_SOURCE_QUALITY_INSUFFICIENT`。禁止在同一 frozen Bag继续搜索window/R/Q/smoothing/gain/clipping。现有 formal control Bag无 raw image/marker-corner coordinates。raw visual evidence contract现已实现：项目既有 `--record-camera-debug` 可录制 raw image、camera_info、debug image；`scripts/validate_raw_visual_evidence_capture.py` 固定检查 header 单调性、raw image >=20 Hz、image↔camera_info coverage>=99%、image↔debug coverage>=95%。纯时间/配对 regression=`12/12 PASS`，旧 formal Bag被正确判为 `RAW_VISUAL_EVIDENCE_CAPTURE_CONTRACT_FAIL`。matrix runner 已增加 `--record-camera-debug` 透传并在 manifest 记录该布尔值。combined seed1 从 clean commit `4904237` 正式采集后，Safety/Planar/GT false-open、raw image 30.30 Hz、camera_info 100% pairing均PASS，但 debug-image pairing=`86.47%<95%`，因此冻结 `RAW_VISUAL_SAFE_ALTITUDE_CAPTURE_DEBUG_PAIRING_GATE_FAILED` 并按计划停止，rigid未运行。随后 raw-evidence semantics audit 冻结 `RAW_VISUAL_SENSOR_INPUT_SUFFICIENT_WITHOUT_DEBUG_OUTPUT`，并按独立 plan/reference/build 实现 `scripts/validate_raw_visual_sensor_input_contract.py`。旧 raw-visual validator 与 `debug pairing >=95%` gate 保持不变；新 contract 只门控 raw image/camera_info、vehicle odometry、detector/controller config snapshot、clean manifest、Safety/Planar/GT false-open 与 no descent/contact/NAV_LAND/disarm，debug/pose 仅报告。相同 combined Bag 的旧 contract 继续 FAIL（`86.47%`），新 contract PASS；targeted regression=`13/13`、旧 validator regression=`12/12`、fresh workspace=`516 tests, 0 failures`。held-out 已严格从 clean commit `0c3cad49` 只运行一次 `rigid_body_motion seed1`，并用 `python3 scripts/validate_raw_visual_sensor_input_contract.py <episode>` 得到 PASS：raw image=`982 @26.95 Hz`、camera_info pairing=`100%`、vehicle_odometry=`3207`，Safety/Planar/GT false-open 与 no descent/contact/NAV_LAND/disarm 全 PASS；旧 contract 仍因 debug pairing=`88.09%<95%` FAIL。runner 顶层因单 episode 未覆盖 `{2,3,4}` 全 marker-count 而 exit 1，该 aggregate 结果保留且未 rerun。design combined + held-out rigid 的 raw-input prerequisite 已闭合。下一步只允许先冻结 image-space multi-frame ArUco corner/pose-twist estimator 的 plan/reference/build，再在这两份现有 raw-image Bag 上做 offline implementation/qualification。Landing Window/state machine继续保持production estimator，future horizontal twist production use、sequence-controller shadow、relative/final descent、touchdown/contact、`NAV_LAND`和automatic Disarm仍禁止。

Raw-image multi-frame Planar Board velocity qualification 已冻结 `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED`。复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_raw_image_multiframe_planar_board_twist.py \
  --design results/raw_visual_safe_altitude_capture_20260901/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

预期 evaluator 在 design 阶段即返回 exit code `2` 与 `RAW_IMAGE_MULTIFRAME_PLANAR_BOARD_VELOCITY_NOT_SUPPORTED`，`selected_window_s=null`、`held_out_accessed_for_promotion=false`。四个 W 的 coverage 均约 `99.80%`、best lag均 `0.00 s`；最优 `W=0.20 s` RMSE/P95=`0.15154/0.24537 m/s`。不要通过延长/密化 window、平滑或 gain 调节救援该结果。

Joint image-space Planar Board pose/twist qualification 同样已冻结 `JOINT_IMAGE_SPACE_PLANAR_BOARD_POSE_TWIST_NOT_SUPPORTED`。复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_joint_image_space_planar_board_pose_twist.py \
  --design results/raw_visual_safe_altitude_capture_20260901/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

预期在 design 阶段返回 exit code `2`，`selected_window_s=null`、`held_out=null`、`held_out_accessed_for_promotion=false`。`W=0.10/0.15/0.20 s` coverage 均约 `99.80%`、best lag均 `0.00 s`、solver/nonfinite failure=`0`，reprojection P95=`0.622/0.640/0.712 px`；但 velocity RMSE/P95 最优仅 `0.15157/0.24528 m/s`，仍未通过 `0.10/0.20 m/s` gate。不要调 loss、solver tolerance、regularization 或窗口救援。

Joint visual-twist error-source oracle decomposition 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_joint_visual_twist_error_source_oracle.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

预期 B0=`0.15157/0.24528 m/s`，O1(real corners+GT camera)=`0.03959/0.06006 m/s`，O2(ideal corners+PX4 camera)=`0.22198/0.25446 m/s`，O3(ideal corners+GT camera)=`0.03904/0.05723 m/s`。O1/O3 best lag 均为 `0.10 s`。由于 O3 未通过预注册 `0.02/0.04 m/s` 与 `0.05 s` numerical-sanity gate，结论必须保持 `JOINT_VISUAL_TWIST_ORACLE_DECOMPOSITION_MODEL_INCONSISTENT`，不得直接改写为 camera-motion-dominant。

Constant-twist endpoint-time semantics diagnosis 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_constant_twist_endpoint_time_semantics.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

预期 conclusion=`CONSTANT_TWIST_MIDPOINT_SEMANTICS_AND_CA_ENDPOINT_HEADROOM_SUPPORTED`。O3 current RMSE/P95=`0.03904/0.05723 m/s`；对 `t-0.10 s` midpoint=`0.01401/0.02218 m/s`，对 exact trailing average=`0.001832/0.001541 m/s`；causal GT quadratic endpoint fit coverage=`99.80%`、RMSE/P95=`0.01322/0.02114 m/s`。该命令只允许读 `combined_s1` 做 offline semantics/model-class diagnosis，不得用于 production source 或读取 rigid held-out 调参。

Constant-acceleration joint image-space endpoint-velocity qualification 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_constant_acceleration_joint_image_space_endpoint_velocity.py \
  --design results/raw_visual_safe_altitude_capture_20260901/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

预期 design 阶段即返回 exit code `2` 与 `CONSTANT_ACCELERATION_JOINT_IMAGE_SPACE_ENDPOINT_VELOCITY_NOT_SUPPORTED`，并记录 `held_out_accessed_for_promotion=false`。`W=0.15/0.20 s` coverage均约 `99.59%`、best lag均=`0.00 s`、reprojection P95=`0.611/0.620 px`；endpoint velocity RMSE/P95分别=`0.17588/0.28717`、`0.18045/0.29543 m/s`，均未通过冻结 `0.10/0.20 m/s` gate。不要通过新增 window、robust loss、regularization、gain、clipping 或重跑 seed 救援该结果。

Runtime camera-motion compensation consistency diagnosis 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_runtime_camera_motion_compensation_consistency.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

预期 classification=`TIMING_NOT_DOMINANT`。冻结 `H=0.20 s`、offset grid=`{-100,-75,-50,-25,0,+25,+50,+75,+100} ms`；camera motion-equivalent zero-offset RMSE=`0.11596 m/s`，best=`-25 ms -> 0.11220 m/s`，ratio=`0.96755`，不满足 `<=0.70` material gate。zero-offset body/camera RMSE=`0.11588/0.11596 m/s`，relative-rotation RMSE均约 `0.00438 rad`。禁止通过加密 offset grid 或改 H 救援。

VehicleOdometry translational-motion source consistency diagnosis 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_vehicle_odometry_translational_motion_source_consistency.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

预期 conclusion=`VEHICLE_ODOMETRY_VELOCITY_MOTION_SOURCE_SUPPORTED_FOR_HELDOUT_QUALIFICATION`。P0 position-difference 精确复现 `984/984` coverage、RMSE/P95=`0.1158798/0.1983115 m/s`；V0 对同一 `H=0.20 s` 直接积分 mapped `VELOCITY_FRAME_NED` velocity 后得到 coverage=`100%`、RMSE/P95=`0.0804354/0.1282892 m/s`、V0/P0 ratio=`0.694128`。该命令只允许读取 combined design；不得读取 rigid held-out、调 H、平滑/融合 P0/V0 或据此直接切 production camera-motion source。

Velocity-assisted camera-motion qualification 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_vehicle_odometry_velocity_assisted_camera_motion.py \
  --design results/raw_visual_safe_altitude_capture_20260901/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

预期 conclusion=`VEHICLE_ODOMETRY_VELOCITY_ASSISTED_CAMERA_MOTION_DESIGN_SUPPORTED_CA_ENDPOINT_NOT_SUPPORTED`，exit code=`2`，且 `held_out_accessed=false`。design motion layer coverage=`100%`，production/assisted camera motion-equivalent RMSE=`0.115961/0.081419 m/s`、assisted P95=`0.130495 m/s`、ratio=`0.702126`，motion gate 全 PASS；随后 frozen CA `W=0.15/0.20 s` 的 endpoint-velocity RMSE/P95=`0.167836/0.283222` 与 `0.172543/0.291003 m/s`，两窗 accuracy gate FAIL，所以 evaluator 必须在 design 阶段返回，不能打开 rigid。禁止通过改 H/W、gain、bias、smooth、timing offset 或 held-out 选择来救援该结果。

Velocity-assisted CA endpoint residual error-source oracle decomposition 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_velocity_assisted_ca_endpoint_residual_error_source_oracle.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

预期 conclusion=`VELOCITY_ASSISTED_CA_ENDPOINT_CAMERA_ATTITUDE_DOMINANT`，exit code=`0`。B0 必须精确复现 `W=0.15 s` endpoint RMSE/P95=`0.167836/0.283222 m/s`；共同 cohort=`980` 且 oracle support missing=`0`。A1 仅替换 camera attitude/history 后 RMSE/P95=`0.086700/0.147286 m/s` 并 PASS；I1 ideal corners=`0.166608/0.281383 m/s`、FAIL；P1 GT pose initialization 仅 `512/980` solve、FAIL；S0 full physical sanity=`0.013176/0.021097 m/s`、PASS。该命令只允许读取 combined design；不得改为 rigid held-out 输入，也不得据 oracle 结果直接切 production attitude source、拟合 GT gain/bias 或开放下降。

VehicleOdometry angular-rate-assisted camera-attitude-history qualification 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_vehicle_odometry_angular_rate_assisted_camera_attitude_history.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

预期 conclusion=`VEHICLE_ODOMETRY_ANGULAR_RATE_ATTITUDE_HISTORY_SOURCE_NOT_SUPPORTED`，exit code=`0`。P0 必须精确复现 endpoint RMSE/P95=`0.167836/0.283222 m/s`；R0 `980/980` origins 可用、angular-rate support failure=`0`、current-anchor mismatch=`0 rad`，但 pooled relative-rotation RMSE 从 P0 `0.0020593 rad` 恶化到 R0 `0.0025310 rad`（ratio=`1.2291`），oldest-frame RMSE 从 `0.0029826` 恶化到 `0.0036602 rad`（ratio=`1.2272`），因此 source gate FAIL，R0 CA 按规则不运行且 rigid held-out 不得读取。禁止通过 angular-rate gain/bias、timing offset、integration horizon、smoothing 或 production source switch 对该负结果进行同数据救援。

Velocity-assisted CA attitude anchor/history oracle decomposition 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_velocity_assisted_ca_attitude_anchor_history_oracle.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

预期 conclusion=`VELOCITY_ASSISTED_CA_HISTORICAL_RELATIVE_ATTITUDE_DOMINANT`。B0=`0.167836/0.283222 m/s`；H1 固定 production current attitude、只替换 GT historical relative rotation 后=`0.087603/0.146596 m/s` 并 PASS；C1 只校正 current absolute attitude、保持 production relative history 后=`0.167769/0.285369 m/s`、FAIL；A1 full GT=`0.086700/0.147286 m/s`、PASS。共同 cohort=`980` 且 construction invariant全 PASS。该命令只允许读取 combined design；rigid held-out、GT runtime correction、production source switch均禁止。

Runtime historical-relative-attitude source inventory audit 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/audit_runtime_historical_relative_attitude_sources.py \
  results/raw_visual_safe_altitude_capture_20260901/combined_s1
```

预期 conclusion=`RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ALTERNATE_SOURCE_NOT_RECORDED`。当前 recorder rotational contract 和 frozen Bag 都只包含 `/fmu/out/vehicle_odometry`；`VehicleAttitude`、`VehicleAngularVelocity`、`SensorCombined` 均未录制。VehicleOdometry baseline 为 `4679` records、sample timestamp coverage=`100%`、P50/P95 period=`8/16 ms`、approx rate=`125 Hz`、invalid quaternion/nonfinite rate=`0/0`，但已评估 family 不计 alternate source。该命令不加载 GT、不得打开 rigid held-out，也不得据此修改 production subscription。

当前 recorder 已新增只读 `/fmu/out/vehicle_attitude` 与 `/fmu/out/sensor_combined` 录制，未新增 production subscription。正式 runtime attitude-source design capture 已从 clean commit `b4925f1` 按下列命令唯一执行一次；该命令保留作复现合同，禁止用新 seed/阈值重跑救援：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
python3 scripts/run_deck_motion_shadow_experiments.py \
  --output results/runtime_attitude_source_capture_20260902 \
  --environment marine \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --gnss-profile ideal \
  --record-camera-debug \
  --require-clean-git \
  --velocity-ff-gain 0.25 \
  --prediction-reference-lookahead 0.45 \
  --scenarios combined \
  --seeds 1 \
  --record-duration 30
```

该 capture 已生成 `results/runtime_attitude_source_capture_20260902/combined_s1`，raw sensor-input validator=`PASS`；rotational inventory=`RUNTIME_HISTORICAL_RELATIVE_ATTITUDE_ORIENTATION_SOURCE_AVAILABLE_FOR_QUALIFICATION`。VehicleAttitude=`2346 @50 Hz`、timestamp/quaternion coverage=`100%`，SensorCombined=`11731 @250 Hz`、gyro clipping=`0`；no descent/contact/NAV_LAND/Disarm。runner 顶层 exit 1 仅来自单 episode marker-count `{2,4}` 未覆盖 matrix aggregate `{2,3,4}`，episode hard gates 全 PASS，未重跑。不得在 capture 命令中启用 fixed-lag control authority、relative/final descent 或 terminal contact。

VehicleAttitude historical-relative-attitude design qualification 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_vehicle_attitude_historical_relative_attitude_ca.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

预期 conclusion=`VEHICLE_ATTITUDE_HISTORICAL_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。P0/V1 runtime windows=`981/981`、V1 coverage=`100%`，VehicleAttitude causal mapped=`2310`、timestamp/quaternion validity=`100%`、reset crossing=`0`、current-anchor/non-attitude invariant全 PASS；但 pooled relative-rotation RMSE ratio=`0.999207`、oldest ratio=`0.999433`，未通过冻结 `<=0.75×` material gate，因此 evaluator 必须在 source gate 后返回，不能运行 V1 CA、打开 rigid held-out 或切换到 SensorCombined rescue branch。禁止 timing-offset search、bias/gain fit、smoothing、source blend或修改 CA window。

SensorCombined gyro historical-relative-attitude source qualification 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_sensor_combined_gyro_historical_relative_attitude.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

预期 conclusion=`SENSOR_COMBINED_GYRO_HISTORICAL_RELATIVE_ATTITUDE_PROVENANCE_MISMATCH`。raw SensorCombined=`11731`、valid timestamp/finite gyro=`100%`、clipping=`0`、calibration count恒定、`gyro_integral_dt=4 ms`；但 current odometry-timing mapping 后 gyro endpoint spacing P95=`4.110 ms`、max=`8 ms`，P0 windows=`981` 中 G1 accepted=`0`、support-gap rejected=`981`。因此 evaluator 必须在 physical GT source score 与 CA solver前返回。该结果不能解释为 gyro value accuracy FAIL，也禁止直接增大 interval tolerance、搜索 timing offset、调 gain/bias 或切 production source。

SensorCombined gyro PX4-native-time / image-time consistency diagnosis 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_sensor_combined_gyro_image_time_consistency.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

预期 conclusion=`SENSOR_COMBINED_GYRO_ANCHOR_MAPPING_DISCONTINUITY_DOMINANT_NATIVE_QUERY_SUPPORTED`。native `11730` interval pairs 中仅 `1` 个真实 `4 ms` gap；mapped domain 正 gap=`2245`，其中 anchor-jump attribution=`2244/2245=99.9555%`。P0 frame queries=`4904/4904` 可因果映射回 PX4 native time，native continuous windows=`977/981=99.5923%`，通过冻结 `>=99%` structural gate。该命令不加载 GT、不积分姿态、不运行 CA；禁止 free timing offset、gap tolerance扩张或 source blend。

SensorCombined native-time gyro physical source qualification 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_sensor_combined_native_time_gyro_relative_attitude.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

预期 conclusion=`SENSOR_COMBINED_NATIVE_TIME_GYRO_RELATIVE_ATTITUDE_SOURCE_NOT_SUPPORTED`。G2 coverage=`977/981=99.5923%`、query mapping=`100%`，4 个 window 跨真实 native gap而 fail closed；pooled RMSE ratio=`0.857372`、oldest ratio=`0.855291`，P95均改善但两个冻结 `<=0.75×` material gate失败。因此不得运行 CA、打开 rigid held-out、调 gyro gain/bias/timing/gap tolerance 或做 source blend。

`VehicleAngularVelocity` upstream provenance / information-independence audit 复现命令：

```bash
/usr/bin/python3 scripts/audit_vehicle_angular_velocity_upstream_provenance.py \
  --px4-root /home/j/PX4-Autopilot \
  --output /tmp/vehicle_angular_velocity_upstream_provenance_audit_20260902.json
```

预期 conclusion=`VEHICLE_ANGULAR_VELOCITY_INDEPENDENT_SOURCE_SUPPORTED_FOR_EXPORT_CAPTURE_PLAN`。当前 PX4 source 证明 `VehicleAngularVelocity` 直接来自 `sensor_gyro/sensor_gyro_fifo`，包含独立 notch/low-pass filter state、Gyroscope calibration、runtime `estimator_sensor_bias` subtraction 与 direct gyro `timestamp_sample`；它不同于 `SensorCombined.gyro_rad` 的 `vehicle_imu.delta_angle/dt` 路径和 `VehicleOdometry.angular_velocity` 的 EKF delta-angle accumulator。

acquisition checkpoint 已完成：PX4 commit=`2ba5840a19ab00f92ce66ee5c09060745d3c6725` 已启用 uXRCE-DDS `/fmu/out/vehicle_angular_velocity`，baseline recorder 同步加入该 topic。PX4 `modules__uxrce_dds_client` 与 `px4` target build PASS，baseline recorder regression=`8/8 PASS`。

首次 clean capture 仍使用原 frozen project output path，但因 `/home` ENOSPC 导致 rosbag SQLite `database or disk is full`，该 attempt 未完成且不评分。storage-recovery plan 在重试前单独提交，保持所有实验参数和 source gate不变；唯一授权 retry 改为物理输出 `/tmp/vehicle_angular_velocity_source_capture_20260902`。完成的 retry 命令为：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
python3 scripts/run_deck_motion_shadow_experiments.py \
  --output /tmp/vehicle_angular_velocity_source_capture_20260902 \
  --environment marine \
  --tracking-mode PREDICTION_INFORMED_REFERENCE_MPC \
  --gnss-profile ideal \
  --record-camera-debug \
  --require-clean-git \
  --velocity-ff-gain 0.25 \
  --prediction-reference-lookahead 0.45 \
  --scenarios combined \
  --seeds 1 \
  --record-duration 30
```

retry episode hard gates 全 PASS；runner exit 1 仅来自单 episode marker-count `{2,4}` 未覆盖矩阵 aggregate `{2,3,4}`。source qualification 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_vehicle_angular_velocity_historical_relative_attitude.py \
  /tmp/vehicle_angular_velocity_source_capture_20260902/combined_s1
```

预期 conclusion=`VEHICLE_ANGULAR_VELOCITY_DESIGN_CAPTURE_SOURCE_CONTRACT_FAILED`。VehicleAngularVelocity=`11426 @250 Hz`、timestamp/xyz/derivative=`100%` finite/valid、P95 period=`4 ms`，但 max period=`1.016 s`，违反 frozen `<=20 ms` capture source gate，因此 evaluator 在 physical GT score 前早停；不得以 `938/939=99.8935%` runtime-window coverage 为由绕过该 gate。现有 PX4 rotational-topic 枚举已关闭，后续必须转向 higher-level historical attitude / visual-inertial relative-rotation architecture。

Framewise Board-orientation runtime-quality discrimination 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/diagnose_framewise_board_orientation_runtime_quality.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

预期 runtime provenance 为 historical occurrences=`3907`、unique frames=`982`、duplicates=`2925`、duplicate mismatch=`0`；camera-relative PnP duplicate invariant 使用已有 `1e-12 m / 1e-7 rad` 数值容差，而 raw intrinsics/object/image evidence仍要求 exact equal。expanded physical orientation-error P95必须精确复现 `0.007280286890194448 rad`。五个预注册 feature 的 pooled/worst-block AUC分别约为：reprojection=`0.2823/0.1044`、fronto-parallel=`0.7084/0.3862`、IPPE ambiguity=`0.3987/0.2548`、inverse corner spread=`0.8036/0.6202`、marker scarcity=`0.7100/0.5000`。虽然 inverse corner spread pooled AUC 超过 `0.80`，worst chronological block 未达到冻结 `0.75` gate，因此预期 conclusion=`FRAMEWISE_BOARD_ORIENTATION_RUNTIME_QUALITY_SIGNAL_NOT_SUPPORTED`。不得据 pooled 结果事后选择 scalar reject/downweight threshold、组合 feature 或访问 rigid held-out rescue；下一方向只能先预注册 causal multi-frame raw-image Board-orientation estimator design。

Causal multi-frame raw-image Board-orientation estimator 复现命令：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  src/aruco_precision_landing_cpp/test/test_causal_multiframe_board_orientation_estimator.py

PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_causal_multiframe_board_orientation_estimator.py \
  results/runtime_attitude_source_capture_20260902/combined_s1
```

Design 预期 candidate raw-image coverage=`982/984=99.7967%`；historical Board RMSE/P95=`0.00322967/0.00512933 rad`，相对 raw RMSE ratio=`0.72256`；unchanged G2/VI0 后 pooled/oldest RMSE=`0.00178452/0.00255825 rad`，相对 B0 ratio=`0.42166/0.62993`；5-block worst ratio=`0.46272`。design conclusion 应为 `CAUSAL_MULTIFRAME_BOARD_ORIENTATION_DESIGN_SUPPORTED_FOR_HELDOUT`。

预注册旧 held-out 路径为：

```bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/evaluate_causal_multiframe_board_orientation_estimator.py \
  results/runtime_attitude_source_capture_20260902/combined_s1 \
  --held-out results/raw_visual_sensor_input_heldout_20260902/rigid_body_motion_s1
```

该旧 Bag 的 raw-image candidate coverage=`540/546=98.9011%<99%`，且缺 `/fmu/out/sensor_combined`，因此 downstream frozen G2/VI0 不可评分；evaluator 必须 fail closed，最终 promotion 为 `CAUSAL_MULTIFRAME_BOARD_ORIENTATION_HELDOUT_NOT_SUPPORTED`。不得把 design PASS 写成 held-out/production PASS，也不得在该旧 Bag 上调 W/loss/weights/threshold 或更换 seed rescue。

## 5. 下降和接触安全门

相对下降必须显式启用：

```bash
./scripts/start_sitl.sh \
  --scenario static \
  --enable-relative-descent \
  --descent-test-height 0.50
```

最终下降还必须额外启用：

```bash
./scripts/start_sitl.sh \
  --scenario static \
  --enable-relative-descent \
  --descent-test-height 0.50 \
  --enable-final-descent
```

固定正 `+2°` 倾角终端稳定化：

```bash
./scripts/start_sitl.sh \
  --scenario tilt_roll_pos_2deg \
  --enable-relative-descent \
  --descent-test-height 0.50 \
  --enable-final-descent \
  --enable-terminal-contact-stabilization
```

该命令仅限已经白名单的正固定倾角。负倾角、`rollpitch` 和 `combined` 会被拒绝；`--environment marine` 对所有 scenario 都额外拒绝 relative descent、final descent 和任何 terminal-contact stabilization 模式。

以下行为始终保持关闭，除非未来有独立授权：

```text
NAV_LAND
Automatic Disarm
动态姿态下降或接触
Ground Truth 控制
```

## 6. Bag 录制

```bash
./scripts/start_sitl.sh \
  --scenario constant02 \
  --record \
  --bag-output bags/constant02_tracking
```

`bags/` 默认不进入 Git。成功批次可使用轻量 Bag，失败批次应保留诊断话题和参数快照。

## 7. 离线评测

```bash
python3 scripts/evaluate_horizontal_tracking.py bags/<bag>
python3 scripts/evaluate_landing_window.py bags/<bag>
python3 scripts/evaluate_relative_descent.py bags/<bag>
python3 scripts/evaluate_vertical_estimation.py bags/<bag>
python3 scripts/evaluate_touchdown_evidence.py bags/<bag>
python3 scripts/evaluate_final_descent_touchdown.py bags/<bag>
python3 scripts/evaluate_heave_touchdown.py bags/<bag>
python3 scripts/evaluate_tilted_deck.py bags/<bag> \
  --scenario tilt_roll_pos_2deg
```

固定倾角安全下降评测：

```bash
python3 scripts/evaluate_tilted_deck.py bags/<bag> \
  --scenario tilt_roll_pos_2deg \
  --fixed-tilt-safe-descent
```

固定倾角触地与终端稳定化评测：

```bash
python3 scripts/evaluate_tilted_deck.py bags/<bag> \
  --scenario tilt_roll_pos_2deg \
  --tilted-deck-touchdown \
  --terminal-stabilization \
  --terminal-stabilization-mode active
```

Ground Truth 只在这些离线 evaluator 中用于误差和接触几何比较。

## 8. 单轮与批量实验

单轮 dry-run：

```bash
python3 scripts/run_single_experiment.py \
  --scenario static \
  --seed 1 \
  --dry-run
```

预置批次：

```bash
python3 scripts/run_batch_experiments.py config/experiments/touchdown_smoke.yaml
python3 scripts/run_batch_experiments.py config/experiments/heave_h1_smoke.yaml
python3 scripts/run_batch_experiments.py config/experiments/paper_evaluation_smoke.yaml
python3 scripts/run_batch_experiments.py config/experiments/paper_baseline_20x20.yaml
python3 scripts/run_batch_experiments.py config/experiments/paper_ablation.yaml
```

恢复未完成批次：

```bash
python3 scripts/run_batch_experiments.py \
  config/experiments/paper_ablation.yaml \
  --resume \
  --batch-id <existing_batch_id>
```

`NOT_APPLICABLE` 组合不执行，也不计入失败分母。真实失败不得通过换 seed、删除轮次或放宽门槛覆盖。

## 9. 聚合和论文结果

聚合批次：

```bash
python3 scripts/aggregate_results.py results/<batch_directory>
```

从三个冻结输入重建论文结果：

```bash
python3 scripts/finalize_paper_results.py \
  --smoke results/paper_evaluation_smoke_20260803 \
  --baseline results/paper_baseline_20x20_20260804_71af1cc \
  --ablation results/paper_ablation_20260804_71af1cc \
  --output results/paper_results_v0.1
```

脚本只读取结构化证据，不运行 SITL、不改控制器参数。结果摘要见 `docs/results/PAPER_RESULTS.md`，来源和哈希见 `docs/results/DATA_PROVENANCE.md`。

## 10. 结束和清理

前台运行时按 `Ctrl-C`，启动脚本会按记录的 PID 清理子进程。若异常退出，先检查：

```bash
pgrep -af 'px4|gz sim|MicroXRCEAgent|ros2 bag|aruco|moving_deck'
```

不要使用宽泛的递归删除或对整个工作区执行 `pkill -9`。只终止本轮明确记录的进程。

### Simulator-native GT velocity capture qualification

当前唯一 usable formal design capture 保存在：

```text
/tmp/simulator_gt_velocity_capture_20260903_retry/combined_s1
```

该路径属于 2026-09-03 storage-recovery provenance，不是新的默认输出目录。禁止为复现该结论再次运行 capture；只允许读取既有 Bag：

```bash
source /opt/ros/humble/setup.bash
source ~/ws_sensor_combined/install/setup.bash
PYTHONPATH=scripts:$PYTHONPATH /usr/bin/python3 \
  scripts/validate_simulator_gt_velocity_capture.py \
  /tmp/simulator_gt_velocity_capture_20260903_retry/combined_s1
```

当前 frozen 结果为：Bag 可正常打开，但 `/simulation/uav/ground_truth_odometry` Count=`0`，validator 在任何 frame/time/derivative/accuracy score 前返回 `RuntimeError: GT odometry topic contains no samples`。因此正式结论是 `EXPLICIT_SIMULATOR_GT_VELOCITY_CAPTURE_CONTRACT_NOT_SUPPORTED`，含义仅为 simulator-native source existence/capture contract 失败，不是 GT twist accuracy FAIL。

只读检查可用：

```bash
ros2 bag info /tmp/simulator_gt_velocity_capture_20260903_retry/combined_s1/bag
```

应保留以下事实：Safety/Planar/GT false-open/raw-sensor-input 全 PASS，descent/contact/NAV_LAND/Disarm=`0/0/0/0`；GT bridge 与 recorder subscription存在，但目标 topic消息为0。不要调 100 Hz plugin rate、frame、30 ms derivative span或 frozen gates，也不要将该 GT topic接入 production。下一步见[下一步计划](../plans/NEXT_DEVELOPMENT_PLAN.md)中的 zero-sample publisher-chain diagnosis。

## 11. 常见问题

### 找不到 OSQP/OsqpEigen

确认：

```bash
test -f "$RELATIVE_MPC_PREFIX/lib/cmake/osqp/osqp-config.cmake"
test -f "$RELATIVE_MPC_PREFIX/lib/cmake/OsqpEigen/OsqpEigenConfig.cmake"
```

### PX4 ROS 话题未就绪

确认 MicroXRCEAgent、PX4 SITL 和 `px4_msgs` 版本匹配，并检查：

```bash
ros2 topic list | rg '^/fmu/'
```

### ArUco 长时间不可见

检查相机桥接、`/camera/camera_info`、`/aruco/debug_image`、仿真时间和 Marker 尺寸配置。不要用 Ground Truth 绕过视觉问题。

### 动态场景无法下降

这是当前安全门的预期行为。`rollpitch`、`combined` 和 `rigid_body_motion` 只允许安全高度 shadow，见[下一步计划](../plans/NEXT_DEVELOPMENT_PLAN.md)。

### 相机线速度外推离线资格化

此检查只读取既有 combined design Bag，不运行 SITL、不访问 rigid held-out，也不授权 production 或下降。先按第 1 节配置 ROS、`PX4_MSGS_WS` 和 `RELATIVE_MPC_PREFIX`；`EPISODE_DIR` 指向既有 `simulator_gt_velocity_capture_requalification_20260903/combined_s1`（含 bag、manifest 和配置快照）。

```bash
python3 src/aruco_precision_landing_cpp/test/test_causal_vehicle_odometry_linear_velocity_extrapolator_qualification.py
python3 scripts/qualify_causal_vehicle_odometry_linear_velocity_extrapolator.py \
  "$EPISODE_DIR" > /tmp/causal_velocity_extrapolator_result.json
```

预期 provenance=`PASS`、982 origins、结论为 `CAUSAL_VEHICLE_ODOMETRY_LINEAR_EXTRAPOLATOR_NOT_SUPPORTED`、`selected_candidate=null`。算法未过精度门是完整负结果，不是脚本执行错误。固定数据与评分见 [结果及结构化 JSON](../results/CAUSAL_VEHICLE_ODOMETRY_LINEAR_VELOCITY_EXTRAPOLATOR_QUALIFICATION.md)。

全新构建目录验证（不复用项目 build/install 缓存）：

```bash
VALIDATION_DIR=$(mktemp -d /tmp/aruco-velocity-validation.XXXXXX)
colcon --log-base "$VALIDATION_DIR/log" build \
  --build-base "$VALIDATION_DIR/build" --install-base "$VALIDATION_DIR/install" \
  --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
source "$VALIDATION_DIR/install/setup.bash"
colcon --log-base "$VALIDATION_DIR/log" test \
  --build-base "$VALIDATION_DIR/build" --install-base "$VALIDATION_DIR/install"
colcon test-result --test-result-base "$VALIDATION_DIR/build" --verbose
```

本次验证为三个包构建成功、568 tests、0 errors/failures/skipped；其中外推测试为七项边界与数学检查。

### 因果相机线速度平滑与融合离线资格化

环境、固定 design Bag 的 `EPISODE_DIR` 和隔离构建方法沿用上一节；不需要新依赖或新 SITL 数据。此实验冻结 M3/M5/M9 算术平均与 F0 等权 VO/VLP 融合，仅 source gate 通过者进入下游评分。

```bash
python3 src/aruco_precision_landing_cpp/test/test_causal_camera_linear_velocity_smoothing_fusion.py
python3 scripts/qualify_causal_camera_linear_velocity_smoothing_fusion.py \
  "$EPISODE_DIR" > /tmp/causal_smoothing_fusion_qualification.json
```

输出包含 H0/L0 replay、source/deck gate、平均历史年龄、VO/VLP 配对误差相关性和选择结果。`NOT_RUN_SOURCE_GATE` 表示源精度未通过，下游未运行；不能解释成下游成功或零误差。provenance 失败返回 exit 2，其余完整结论返回 exit 0。计划见 [平滑与融合资格化](../plans/CAUSAL_CAMERA_LINEAR_VELOCITY_SMOOTHING_FUSION_QUALIFICATION.md)。

### 瞬时视觉相对速度离线资格化

此检查使用同一固定 design `EPISODE_DIR`，输出为deck-minus-body相对速度，不是absolute deck velocity。候选只使用瞬时相对光流、姿态/角速度和相机杆臂；GT仅作独立评分，不能将此检查通过视为下降授权。

```bash
python3 src/aruco_precision_landing_cpp/test/test_instantaneous_visual_relative_velocity.py
python3 scripts/qualify_instantaneous_visual_relative_velocity.py \
  "$EPISODE_DIR" > /tmp/instantaneous_relative_velocity_qualification.json
```

输出包含B0/L0绝对速度回放、R0=S0消去误差、明确的relative velocity主评分、固定lag诊断及source gate。lag诊断同时移动deck/body GT查询，主精度始终在原始图像采样时间评分。环境、隔离colcon构建/测试和退出码约定沿用前两节；计划见 [瞬时视觉相对速度资格化](../plans/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_QUALIFICATION.md)。

### 瞬时视觉相对速度 held-out 模式

独立采集必须先按 [采集与资格化计划](../plans/INSTANTANEOUS_VISUAL_RELATIVE_VELOCITY_HELDOUT_CAPTURE_QUALIFICATION.md) 完成干净worktree的rigid_body_motion seed1安全高度实验。评分显式启用：

```bash
python3 scripts/qualify_instantaneous_visual_relative_velocity.py \
  "$HELDOUT_EPISODE_DIR" --held-out > "$HELDOUT_RESULT_JSON"
```

入口先检查manifest，再调用既有raw sensor/native-GT validators；失败即停止source评分。合格数据至少500个accepted origins，上游retention>=99%，再检查逐origin消去恒等式和原relative source精度门。新场景不要求回放design的固定982个origin或绝对误差，原design默认模式保持不变。capture/support/provenance失败exit2；完整支持/不支持结论exit0。R0公式、KLT和参数均不修改。

持久归档：`results/instantaneous_relative_velocity_heldout_20260906.tar.gz`（1397346916 bytes，Git忽略）。SHA256=`7f5bd032691d2a5e0a5f36b833796cff22a9f947a046a8a6c5bc138ee8202b5e`。压缩后完整读回并逐一核对9个采集文件哈希，全部一致；归档包含validation日志与PX4参数快照。

在仓库根目录核对归档后解包到新目录；解包后的episode可直接用于上面的评分命令：

```bash
sha256sum results/instantaneous_relative_velocity_heldout_20260906.tar.gz
RELATIVE_RESTORE_DIR=$(mktemp -d)
tar -xzf results/instantaneous_relative_velocity_heldout_20260906.tar.gz -C "$RELATIVE_RESTORE_DIR"
```

### 视觉相对 twist C++ 核心等价性

此核心只处理已建立对应关系的角点，不改变 detector 回调或控制路径。C++17 使用已有 OpenCV 4.5.4 core；测试回放入口复用既有离线资格化模块，其测试依赖现已在 detector/package.xml 显式声明。Ubuntu 22.04 的已验证版本为 Python 3.10.12、NumPy 1.21.5、OpenCV Python 4.5.4、SciPy 1.8.0、PyYAML 5.4.1；均来自系统软件包，不新增 pip 环境：

```bash
sudo apt-get install libopencv-dev python3 python3-numpy python3-opencv python3-scipy python3-yaml
```

先按第1节设置并加载 ROS、PX4 messages 和 solver 前缀。从仓库根目录使用新建的隔离构建目录：

```bash
TWIST_VERIFY_ROOT=$(mktemp -d)
colcon --log-base "$TWIST_VERIFY_ROOT/log" build \
  --build-base "$TWIST_VERIFY_ROOT/build" --install-base "$TWIST_VERIFY_ROOT/install" \
  --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
colcon --log-base "$TWIST_VERIFY_ROOT/log" test \
  --build-base "$TWIST_VERIFY_ROOT/build" --install-base "$TWIST_VERIFY_ROOT/install"
colcon test-result --test-result-base "$TWIST_VERIFY_ROOT/build" --verbose
TWIST_PROBE="$TWIST_VERIFY_ROOT/build/aruco_detector/visual_relative_twist_replay"
```

预期产物为原三个包及 test-only `visual_relative_twist_replay`。探针仅在 BUILD_TESTING 时构建，不安装为 ROS 节点；传输格式为每origin的track数、dt、camera系deck-center三个数，随后每track的米制位置三个数及前后归一化像点各两个数。测试传输最多4096 tracks；解析或长度失败exit2，数值拒绝输出INVALID，成功输出OK及w/gamma/rank/condition。

`DESIGN_EPISODE_DIR` 指向冻结 combined design，`HELDOUT_EPISODE_DIR` 指向 generation commit 23325f5 的prospective rigid episode。必须顺序执行，design失败不得执行held-out：

```bash
python3 scripts/qualify_visual_relative_twist_cpp_parity.py "$DESIGN_EPISODE_DIR" \
  --probe "$TWIST_PROBE" > "$TWIST_VERIFY_ROOT/design.json" && \
python3 scripts/qualify_visual_relative_twist_cpp_parity.py "$HELDOUT_EPISODE_DIR" \
  --probe "$TWIST_PROBE" --held-out --design-result "$TWIST_VERIFY_ROOT/design.json" \
  > "$TWIST_VERIFY_ROOT/heldout.json"
```

评分器先检查冻结manifest和原资格化回放，再检查982/994个原始origin。held-out入口在读数据前要求design通过且probe/evaluator哈希未变。C++候选固定后才加载GT评分；成功exit0、数值门失败exit2，其他契约失败抛错并非零退出。保存两份JSON、构建/测试日志和探针输入哈希；不得将数学等价性解释为完整视觉前端实时性或控制收益。

2026-10-16离线计时回归补充：原27物理fixture按原输入/模型/三步长实际重跑，84数字文件加golden共85字节同原完整独立资格数据，逐成员实际恢复留证。完整controller/连续条件和原窗口、82ms任务FAIL仍未闭合；未见/非对齐/完整上游及公平比较继续，禁令保持，GOAL ACTIVE。

2026-10-16：持久存储恢复后，原静态/FULL controller的共享计时完整回归及15550步新全量独立重放完成；原Tc外接触/反弹/82ms驻留FAIL保持。缓存清理、档案原路径/SHA和数据恢复见[报告](../results/CONTACT_EVIDENCE_STORAGE_RECOVERY_VALIDATION.md)；未见/非对齐/完整上游与公平contact仍待验收，GOAL ACTIVE，禁令保持。

2026-10-16：原窗口采样评价漏检已反例修复；两套14+2检查、原15550步实际/726恢复/当前独立重算通过，原窗口外首触与82ms驻留仍FAIL。仅已见静态离线，不含连续证书/完整观测或上游资格；当轮物理接触合同选择待明确；当前已获批准，见SYSTEM §14.60。详见SYSTEM §14.59及CONTACT_ORIGINAL_WINDOW_ACCEPTANCE_VALIDATION/EVIDENCE_INDEX，GOAL ACTIVE，运行禁令保持。

### 2026-10-19 后验乘积源及成本诊断

原product完整3005数学/后置GT均已终态0，原PID885020/tool69309不再等待或重启；GT3005_after_math_actual标签已使用，不能覆盖。先读CONTACT_POSTERIOR_PRODUCT_SUPPORT_VALIDATION/EVIDENCE_INDEX及REPLAY，使用交付vendor和新的输出目录复现。83 C++/16读者、两个完整3005冷重放、原20/额外194前缀及实际数据恢复记录分列。当前H0、完整时限FAIL，没有实际控制/接触证明。

两份成功的cold_actual_restored临时副本已按base/overlay/恢复收据校SHA后回收；原raw/精确时钟overlay及失败均在，恢复到不存在的新路径，勿盲重跑会写exclusive receipt的旧一次性helper。194前缀使用final_prefix_bundle_manifest/restore_audit，首封存活stdout更正记录保留。

成本诊断采用已冻结普通/插桩ELF及同194输入，原物理输出字面相同；见CONTACT_CAUSAL_SOURCE_COST_PROFILE_VALIDATION。不能以CPU时间替代包含实际记录的wall时限，也不按优化gprof循环图的次数认定真实递归。对偶缓存已拒绝/回退，当前主源码不支持该实验CLI。当前状态Taylor源已接线并完成3005执行、94 C++/25读者及隔离构建测试；两条3005字面冷重放及精确冷流恢复均通过；静态194前缀数学/GT和619成员实际恢复通过，但source延迟后Tc剩余0；完整3005数学/后置GT均通过，完整发布H0审计通过，源时限/可采用窗口仍失败，见CONTACT_CURRENT_STATE_TAYLOR_SOURCE_VALIDATION/EVIDENCE_INDEX及SYSTEM14.117–14.120；ready均值106.973ms仍FAIL/H0；不生成新cal/test/controller、不注册源，不改任何原门/噪声/预算。SITL、在线接管和实机仍不在本Goal范围。

2026-10-19交付补充：当前Taylor源879成员闭合，874份55.51MB metadata及交付ELF194/37112重放/精确冷流恢复通过，见CONTACT_CURRENT_STATE_TAYLOR_SOURCE_REPLAY。源仍H0/时限和实际窗口FAIL；同基逆实验因无成本收益已拒绝，根C++未推广。该旧交付不含后来的无损日志增量，以下段最新结论为准。

2026-10-19无损日志增量：显式 --current-state-taylor-cbor-proof 已接test-only完整证明记录，默认JSON入口保留。核/隔离105 C++、25+6读者、14故障检查和194全记录/数学/后置GT及精确数据重建通过；完整3005执行、386263非计算时间字面同原和H0发布审计通过，完整新流数学/后置GT与最终闭合仍以最新索引为准。新完整非初始化ready均值79.278456ms、1152/2184超50ms，仍FAIL/H0，未赋可采用窗口或控制资格。见CONTACT_LOSSLESS_PROOF_JOURNAL_VALIDATION/EVIDENCE_INDEX/REPLAY与SYSTEM14.121；完整观测接触、未见controller/失配/公平和全上游50ms仍未验收。

2026-10-19联合支持核：Bernstein连续支持数学核两构建各15 C++/3读者、133数学输入独立Fraction及251成员实际恢复通过；仅核与解析关联例，实际193开发构造/窗口和source资格仍待验证。见SYSTEM14.122及CONTACT_BERNSTEIN_SUPPORT_KERNEL_VALIDATION/EVIDENCE_INDEX/REPLAY；未改变旧模型、观测、原门或控制入口。

2026-10-19最终补充：无损源完整数学2875.102s/后置GT48.947s均exit0，6597+8020点五场景零违反；1344成员主交付和21成员修复恢复补充均实际写/fsync/重读核SHA/mode。首次tar硬链接恢复拒绝及部分目录保留，正确入口看最新REPLAY。所有旧worker终态，不重启；source时限/实际窗口仍FAIL/H0。下一按已冻结CONTACT_BERNSTEIN_DEVELOPMENT_PROBE协议做原193实际构造，尚未实现；全离线其余验收不变。

2026-10-23离线增量：原193完整行方向匹配支持与连续数学已核验，但理想窗仅130ms、50ms后80ms不足原Tc100ms，已停止推广，H0/未注册。见 CONTACT_DIRECTION_MATCHED_SUPPORT_VALIDATION；唯一下一工作以NEXT开头为准。未开放SITL/在线接管/实机能力。

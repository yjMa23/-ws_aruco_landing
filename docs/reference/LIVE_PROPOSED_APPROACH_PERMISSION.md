# 当前 STATIC proposed 接近许可与采用合同

2026-11-07实现前冻结的理论与构建规格；consumer及独立全轨迹审计已通过本轮fresh检查。修复版0—390（391观测）Source已由producer、完整独立reader及worker/supervisor自然0封口，root也已实际观察工具session61868自然EXIT0并封存observer。reader实际10122.189秒，独立核验391观测、216发布、59400完整当前P、237600端点证书及43200连续cell；receipt SHA `86871ad62f9a9a1b1167b58608d9f6b0c5df2893dafd85679d7da085ebcf9f61`，observer SHA `aecbe148e7d519f51b5a8f8ad87b05c7e5fc857a6f863eee611f3f01152f9b49`。这只授新Source前缀的数学结论，不替代完整任务或50ms资格。新preflight及assembly已实际通过，唯一Full9已在原账本登记第9次并真实运行（root工具session96539）。截至2026-11-08 17:25:25 UTC的只读快照，接近已实际ADOPT/commit至tick305/模型15.25秒，Source记录到tick307；ENTRY、PLAN及终端ADOPT均0。完整功能仍在运行且未经最终独立验收，strict及本次视频尚未执行。本次哈希预检授权112GiB，主监督及Source/receipt使用授权的112GiB配置；harness另有逐周期storage_budget.py CLI检查，仍采用默认96GiB，当前已见检查均PASS且未触限。因此不能称全链所有guard均为112GiB；当前96GiB检查未构成实际容量阻塞，112GiB准入与该额外门的差异保持记录。当前事实见[SYSTEM](SYSTEM_OVERVIEW.md)。仅本次 ROS-free、`controller_development_static_1100000001` 的 proposed 接近接线；不授予来源实时、捕获或着陆资格。复用[已有 proposed 接近合同](CONTACT_OBSERVED_APPROACH_EXECUTION.md)中的“当前来源及完整连续路径许可”，修复当前 proposed 错用冻结 reactive 连续1秒窗口所导致的参考进度限制。原 baseline、全部历史 FAIL、观测/丢失/噪声/seed、约5米初态、30秒模型预算、原数学与物理门不变。

## 问题与边界

修复前第7次 generated harness 的 `feedback` 忽略终端 forecast，接入原 WarmupEstimator；该次proposed仍以 `FrozenBaselineVerticalTask::TestHeight` 才进入终端任务。原第7次 tick0—358 有359次 POSITION采用，参考仅下降71次；每次 `.5×.05=.025m`。tick27初始化参考 `5.00103039392288m`，至tick358为 `3.2260303939228687m`。固定phase26的可见性与连续1秒 reactive 窗口，在整个600控制tick最多提供115次开放；除首次初始化，最多114次下降，乐观参考仍为 `2.1510303939228725m > .5m`。实际71次下降逐tick等于前359控制tick的全部窗口机会去掉首次初始化。

该结论仅证明第7次旧参考策略的瓶颈，不是任意控制在原物理合同下不可达。详细原档案SHA、日历和推导保存于 `build/contact_observed_static_20261028/endpoint_recovery_20261107/approach_analysis/analysis.json`。终端NMPC尚未调用，不能归因于其求解器。原 `.5/.3/.12m/s` 和前馈 `.6m/s` 是冻结控制参数；原39维物理约束另限制推力、角速度、增量、足端几何及姿态等。

本修复只给 proposed 使用独立 `RelativeDescentController(frozen_vertical_profiles::descent())`，参数和原内核原样复用。原 `FrozenBaselineVerticalTask`、其持久 `LandingWindow`、原1秒迟滞、原 WarmupEstimator 与 freshness 定义均保持。新参考不改 baseline 的内部参考或状态，baseline输出保留为诊断及未修改的水平 primitive 输入。

## 坐标、时间与允许输入

- 位置、速度为 Local NED，单位米、米每秒；高度 `h=p_D,z-p_B,z` 为正向上离板距离；下降的NED参考速度为正。
- `p_B,v_B,a_B` 来自当前执行器的 body-origin 对齐里程计，仍使用原 COM→B 杆臂转换。姿态为 body-FRD→NED Hamilton四元数。不得把COM位置当body位置。
- diagnostic 使用原 `t_k=1000+.05k`、`k=0..599`；计算暂停模型时间的假设与实际计算耗时分开。当前执行hold为 `[t_k,t_k+.05]`，不是新建更短任务。
- 来源只接受本tick已独立验证的完整 receipt/packet：同epoch、sequence、origin、observation、generation、完整P/证明前缀、artifact身份和真实交付时刻。`Source ready` 或文件SHA本身不是数学许可。
- Source仍完成原1秒/201节点/200cell证明；不减源计算、删源点、延长H或重标旧时间。当前hold必须整体落在原共同可信覆盖内。GT只在原传感器和独立物理评价侧存在。

`available=false` 是每tick保存的当前观测不可用记录。原合同要求当前visual_fresh同时满足available与接受更新；它不能被改解释成“虽然缺图但仍fresh”。H0也不能伪造成来源有效。原 WarmupEstimator 的测量age、状态age、短/长失效边界保持。

## 即时条件及候选参考

用**独立、临时** `LandingWindow(frozen_vertical_profiles::window())` 检查本tick，仅读取其 `conditions_currently_satisfied/reject_reasons`；不读取其 `window_open` 作为proposed许可，也不reset或修改baseline原对象。临时实例始终以关闭态的enter门检查，避免借baseline已打开状态的exit迟滞：

- 原Warmup反馈的visual_fresh为真，测量age有限、非负且不超过原 `.20s`；估计和原MotionPredictor均有效。
- 原反馈的水平位置误差不超过 `.15m`、水平相对速度不超过 `.15m/s`、合成倾角不超过 `5°`；所有有限性、姿态age及原高度范围检查保持。
- 新Source相对高度还必须独立满足原 `[.08,6]m` 区间及有限性，不能用另一个估计通过高度门。

临时对象的 `required_duration_s` 仍为原1秒；这里读取的是“条件本tick满足”而不是声称连续1秒已经满足。新阶段许可是既有proposed的来源/路径许可，不能把它输出为baseline reactive窗口已开放。

设本次已验证receipt的tau0平移为 `p_D,0,v_D,0`，则

```
h_current = p_D,0.z - p_B.z
trial_descent = proposed_descent                # 复制当前已提交状态
trial = trial_descent.update({h_current,true,true,false,.05})
z_sp = p_D,0.z - trial.height_reference_m
vz_sp = clamp(v_D,0.z + trial.vertical_reference_velocity_ned_mps, -.6, .6)
```

这是[既有实现](../../src/aruco_precision_landing_cpp/test/contact_observed_approach_offline/observed_approach_test.cpp)的tau0定义，不引入新的预测lead、速率、阈值或参数。首次有效更新只按当前高度初始化，不先下降；后续每50ms按原 `2/.8/.5m` 阈值选择 `.5/.3/.12m/s`，原 `.5m` 跟踪误差暂停条件保持。

即时条件或当前来源无效时不调用proposed下降试算；缺Source不是新的 `window_open=true`。生成试算不改变已提交参考/native状态。候选垂直目标仅替换本次proposed的z/vz；水平控制仍复用已有primitive及允许反馈。

## 投影、完整50ms路径与采用

先在native副本上计算 `native_requested`，严格依次调用 `observed_approach_control(previous,native_requested)`（原current/previous控制球和正余量投影），再调用 `bounded_actual_position_control(previous,projected,.05,true)`，得到**最终将采用的** `u_governed`。最后一个true必须来自原owner已确认POSITION可用，不能绕过owner检查；未确认时拒绝。保留实际previous/cache/owner身份。不能先证明requested或projected再让governor改命令；完整Coverage只证明最终 `u_governed`。

复用现 `ContactCandidateRollout` 和 `ContactApproachCoverage`，对 `[now,now+.05]` 构造一个完整ZOH hold：

1. 使用本receipt前11个原dense节点 `tau=j/200.,j=0..10`，形成10个 `.005s` cell。实际控制时钟与Source节点相加的二进制表示差，照原规则完整计入原时间半径，不加新匹配容差。
2. 左端为当前实际state、实际previous及最终 `u_governed`，误差球沿原规格：UAV四球各`.0001`，当前/previous控制球为`.001N/.0001rad/s`，原whole-motion界与33物理参数保持。先验不能仅靠声明一个数便合格。
3. 同一最终控制rollout全部11个状态；各端点、左右极限、hold序号、Source索引、原时钟/控制/状态误差、全部10cell均完整核验。`path_feasible` 须按原 `1e-9+2e-12*abs(lower)` 分辨门对39维全部通过。42维终端结果原样保留为诊断，不要求其通过以进行接近，也不称捕获。
4. 不必先计算“1秒恒定同一控制”再截前缀；计划本来就是实际将采用的一个完整50ms hold。原1秒Source证明和30秒任务完整保持，未检查的未来控制不获得资格。
5. 只有来源、即时条件、完整路径、owner/实际previous及采用时效均通过，并且实际 `ADOPT` 成功，才提交 `proposed_descent=trial_descent` 与相同native副本。失败/拒绝/超时不提交试算状态，不产生该候选的实际推进；完整失败记录保留。

必须把试算/native记录与实际采用关联。若候选拒绝后同tick走原独立POSITION持位，后者是新的明确fallback请求；它可以按原POSITION路径更新自己的native状态，但不得提交被拒绝的proposed参考。每个实际hold仍只有一个采用控制及一个独立plant推进方。

## H0、独立POSITION与终端入口

保留原 STATIC tick0..99 的已有 bootstrap：原 baseline/原 native 行为、原 reactive 参考及其日志均不变；此时 proposed 独立参考始终为未初始化0，不产生 Source/P 下降许可。每 tick 仍记录同 schema 的 `UNQUALIFIED_ORIGINAL_BOOTSTRAP`、`permission_stage=BOOTSTRAP` 决策，实际位置/速度目标与原 `OBSERVED_INPUT.position_sp/velocity_sp` 绑定，native 从任务初始状态顺序积分。该显式未资格阶段只覆盖原0..99预热；第一次当前 Source100 的 P 试算后锁定 proposed_started，随后不能回退到 bootstrap 来绕过下述持位合同。它不引入旧独立 approach 实验的另一套时限或状态重置。

H0、当前来源未ready、即时条件失败或完整路径拒绝时，proposed参考原值保持；立即使用当前runner已有独立POSITION路径持位，目标为最后已实际采用的位置目标，速度/加速度前馈清空。首次proposed采用前用原初始POSITION/rendezvous目标，不从未接受的试算构造“最后目标”。原已有明确恢复路径及其有限budget可继续使用，不新建GNSS或观测，不自动爬回5米并重新初始化proposed进度。

该模式必须标记 `UNQUALIFIED_POSITION_HOLD`（或原独立恢复身份），由实际body状态/旧控制/原governor生成命令，接受原独立物理评价。它**不是** Source鲁棒缓存资格；长2.35秒缺图超过旧H1时仍不得消费过期Source、重标时间、延长H或声称旧certificate覆盖整个缺口。当前STATIC runner已有H0 POSITION分支及对应功能读取语义，本修复不导入旧独立approach实验的另一套bootstrap时限。

新终端入口只读**此前实际采用后已提交**的proposed输出 `reached_test_height && height_reference<=.5`。最小替换是：observed STATIC proposed分支不再以 `position.after==FrozenVerticalState::TestHeight` 设置 `entered`，改用该已提交输出；baseline及其他用途仍走原条件。试算到`.5`但尚未采用、路径拒绝或fallback都不能设置entered。

进入标志在下一控制tick供原 `refresh/owner/ContactWindowTask` 消费，保留原two-confirm、fresh POSITION anchor、actual previous、窗口搜索/剩余100ms、NMPC、COMMIT和交接过程。避免刚采用proposed POSITION后同tick又采用另一条terminal命令。不能直接切BODY_RATE、捏造capture_Tc，或跳过原39/42/5mm/首次触地/连续驻留验收。

## strict实际时刻与失效边界

新路径的Source、即时检查、native、governor、10cell证明、日志及真实提交成本全部计入原完整50ms。diagnostic暂停计算时的可行计划不能直接赋予strict资格。

strict采用前必须证明实际wall时刻状态仍位于本计划执行球，且actual previous/cache、时刻、hold支持与计划相同；没有该证明就明确拒绝。可沿原continuation的保守stale规则：实际snapshot时刻不等于计划请求时刻时返回明确 `STRICT_PROPOSED_APPROACH_PLAN_STALE`，不提交参考/native、不采用候选、不重标状态。不能冻结strict物理线程来伪造条件。将来若使用已有执行球admission，也必须实际核球及整段支持，不能仅检查API耗时。

锁外snapshot检查不能替代原子采用门：物理线程可在检查与commit之间推进。当前新P路径只证明请求锚点，故将原四球和可选精确锚点时间一起交给 `StrictPlant::commit`，在同一互斥锁的两次核验及最终gate时刻均要求 `requested.time==actual.time==anchor_time && wall_time==anchor_time`；任一不符以 `STRICT_COMMIT_PLAN_ANCHOR_STALE` 拒绝且cache不变。该可选时间仅用于新P路径，旧终端球默认无此新增限制；原50ms、box/slew、二次推进和最终墙钟状态证明全部保持。若未来允许正延迟，需要另行验证延迟期间旧命令及计划执行管，不得仅凭请求状态球省略该证明。

非有限/非法高度、Source失败/身份变化、H不足、缺cell/错索引、任一39维不通过、old-cache变化、owner拒绝及deadline失败均拒绝本候选。Source数学失败仍按原runner立即封口，不能以POSITION fallback掩盖数学失败。functional与strict两个结论仍分别报告。

## 日志与独立核验

保留全部原事件/native/Source/物理记录，新加每tick或每次试算的 `PROPOSED_APPROACH` 证据，至少包含：

| 字段组 | 内容及用途 |
|---|---|
| 身份/模式 | tick、now、request/adopt时刻、mode、实际adoption序号、owner、previous/cache身份；明确试算/qualified proposed/未资格POSITION/原recovery |
| 来源 | 本次receipt路径/成员SHA、epoch、原sequence/origin/observation/generation、artifact及proof-prefix身份、原H；不可凭自报verified授予许可 |
| 即时门 | 原Warmup输入、独立enter条件结果/reject mask、Source相对高度；baseline reactive窗口结果单独标记 |
| 参考 | 是否已初始化、reference_before、current_height、原profile身份、trial输出/phase/vref、reference_after、commit bool、对应实际ADOPT、已提交entry flag |
| 实际候选 | body state/omega、最终选用setpoint、requested、governed、native试算所需输入；与实际native CSV行关联，失败试算记录不能冒充已采用行 |
| 路径 | 实际hold起止、完整11点/10cell/Source索引、最终控制与previous、原误差/运动界、逐cell39下界及42诊断、完整拒绝原因 |

旧 `OBSERVED_INPUT.position_sp` 若继续表示baseline输出，必须明确保留为baseline诊断；另记录实际选用proposed/hold setpoint并与native CSV逐值核对，不能让日志把两者混为同一命令。

proposed证据的 `requested` 为原raw native，`projected` 为第一级控制球投影，`governed` 为最终命令；原 `POSITION_ACTUATOR_CONTROL.requested` 必须记录第二级governor真正接收的 `projected`，使原governor核验式保持。native CSV的原始T/rate则绑定proposed的raw `requested`。两种requested的作用域必须显式区分，H0独立POSITION仍走原请求含义。

原reader现对POSITION仅核confirmed、实际previous、原governor、同刻ADOPT与控制一致（`evaluate_full_static.py:469-473,536-538`）；Source读者允许未ready但未failed帧（194-196）。`native.csv`当前主要被原始case身份绑定，原full reader未重建其参考/native决策，不能把这一旧边界当新策略证明。

只新增proposed许可审计，保留原Source数学、物理积分/触地/capture/continuous函数及门原样：

1. 从原独立Source结果集合重建本tickreceipt/完整前缀，Source H0不得出现新proposed许可；核即时原enter阈值、Source高度范围及输入有限性。
2. 用原参数和binary64操作顺序独立重建reference试算，首次初始化、跟踪误差暂停、分段速率、floor和采用后commit；H0/拒绝时reference不变。参考输入的z/vz直接来自已验证receipt tau0，body来源随后与原独立物理/sensor绑定合取。
3. 复用 `contact_native_offline/test_native_float_reference.py` 的float32 scalar-order内核重建native请求及状态；复用现 `actual.governed` 重建最终控制，提交native状态仅对应实际采用。候选拒绝后的hold单独重建，不能误提交trial integral。
4. 复用 `contact_rollout_offline/test_contact_rollout_reference.py` 及coverage独立参考，从本receipt、当前state/previous、最终governed控制重建全部11点、10cell、Source球/运动界及39/42。只要求原39分辨门，42负值保留；不信producer的path_feasible布尔。
5. 新P事件与POSITION_ACTUATOR_CONTROL、ADOPT、ACTUAL_HOLD及物理步逐一绑定，核无重复采用/孤儿证据/缺失失败。入口必须来自此前提交的`.5m`参考。原末端求解、5mm、首触窗口和100ms连续驻留仍独立全部通过才可functional PASS。

## 实现落点、构建和量化验收

拟新增 `test/contact_observed_static_offline/proposed_approach.hpp`、普通GTest及独立Python许可核验；生成层仅对当前observed STATIC proposed启用，原normal/common和baseline默认路径保持。无新依赖、配置项、消息或数学求解器；复用既有依赖版本/原C++17/原PX4 native参数。新公开C++接口遵循中文Doxygen及异常/副作用说明。**本规格完成前不得编码；本文不表示实现已完成。**

构建前保留当前Source前缀、ELF/源冻结、dirty和全部FAIL。本次仅consumer接线变更时，若封口Source前缀的源/输入/reader身份及新旧 `libobserved_static_source.a` 逐字节一致，可明确复用该组件已完成的数学证明，不无依据再运行同一两小时Source数学；完整新ELF、consumer和新实际轨迹仍须各自验证，不能复用旧trajectory通过结论。隔离新build目录，依据本轮 `endpoint_recovery_20261107/build_processes_reconfigured.json` 原完整configure argv：只替换新 `-B`、`ACTUAL_CONTACT_RUNTIME_DIR`，原PX4、TERMINAL_LANDING_DIR、CMAKE_PREFIX_PATH、ACADOS/HPIPM及NORMAL_SLEW_FROZEN_INPUT逐字面保持。示例操作顺序（新target仅在实现后存在）：

```bash
# 在仓库根目录，NEW是全新且未存在的本轮证据/build子目录。
python3 -B -m unittest discover \
  -s src/aruco_precision_landing_cpp/test/contact_observed_static_offline -p 'test_proposed_approach*.py'
# 保存上述固定configure argv到NEW并执行，随后构建：
cmake --build "$NEW/integrated" --target observed_proposed_approach_test \
  contact_observed_static_test observed_static_source_test observed_normal_slew_test \
  observed_body_measurement_test observed_strict_plant_test \
  observed_static_warmup_test observed_static_receipt_guard_test -j2
ctest --test-dir "$NEW/integrated" -R observed_proposed_approach --output-on-failure
python3 -B -m unittest discover \
  -s src/aruco_precision_landing_cpp/test/contact_observed_static_offline -p 'test_*.py'
```

按AGENTS继续原ROS环境的 `colcon build --symlink-install --cmake-args -DCMAKE_EXPORT_COMPILE_COMMANDS=ON`、`colcon test`、逐包 `colcon test-result --verbose`；这只做构建/单测，不launch ROS节点或仿真。全部argv、依赖/源码/ELF/日志SHA、退出码、新reader版本及独立审查保存后冻结，重新生成本次准入；不复用前一版本的prerequisites身份。

生产落点使用同目录的 `proposed_approach.hpp`、`proposed_evidence.hpp`、`proposed_approach_reference.py` 与 `proposed_approach_audit.py`；C++/Python测试及固定完整局部夹具位于同目录/`fixtures`，不读取旧build目录作为运行依赖。共享Python核心复用既有float32 native与原rollout参考；完整审计从任务初始native积分顺序重放bootstrap、P、H0、recovery，并将P的水平位置/速度及有效性掩码绑定原 `OBSERVED_INPUT`，只允许z/vz替换，原yaw0、yawspeed/acceleration NaN保持。

每个新实际case保存 `native_parameters.json`，从同一ELF编译的24个原PX4 float默认值及原推力比例29.43直接导出。独立reader按原固定默认值的float32精确值逐项核同；该文件纳入原始case有序SHA身份。不得用任意case自报参数定义另一套native内核。完整functional是原六阶段与新增proposed因果审计的合取；strict accepted P还必须在同采用序号的原子commit中保存并核验精确锚点和完整四球，删掉ball/anchor不能退回旧NATIVE规则。

小测先RED后GREEN，必须覆盖：baseline1秒/所有参数与fresh不变；enter/exit区分及各即时门反例；Source H0/错身份/不足`.05s`拒绝；初始只初始化、原跟踪误差/分段速率；任一10cell失败/缺点/错previous/用requested而非governed证明均拒绝；拒绝trial及H0不提交reference/native；独立POSITION last-target清FF；只有真实采用后的`.5m`才在下一tick进入原握手；strict延时/状态球未证明拒绝。独立Python必须检出伪造reference、重标Source、缺失败记录、错最终控制、漏cell、提前entry及未采用trial提交。

先做无Source/无plant的参考预算试算：固定原可见性及yaw重获历史、假定未来Source数学/即时/39全通过且实际高度理想跟踪。保持原速率，初始参考5米时条件性到`.5m`约tick436/21.8秒；这只说明该参考策略的30秒时间预算未被排除，不证明实际trajectory、路径许可或terminal可达。实际控制不能读取这个未来日历。

小测、独立审查、身份冻结和完整资源预检通过后，才按新账本/预检允许一次实际STATIC诊断及独立完整评价。任何新阻塞按实际证据定位；完整功能PASS后才运行同版本strict并另报原50ms资格。Source H1以外的未资格POSITION段和所有42负结果均显式报告，不以局部通过替代完整降落。

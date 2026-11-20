# 观测窗口与控制模式交接的流水线合同

2026-11-09，编码前登记。当前只授权 ROS-free `KnownSynthetic` 模块反例；
observed harness、独立整任务读者和 live 控制代码尚未接线。
本合同不增加 Source 资格、路径许可或实际降落结论。

## 问题、输入和边界

原协调顺序为：首帧真实 Bound → 下一 20Hz 帧再次真实 Bound/COMMIT →
请求 BODY_RATE → 下一帧独立反馈 → 再次实际求解后才能采用。
同一固定 actual401 初态的已保存反例中，.55s 和下一帧 .5s 均 Bound，
但再保持实际旧控制 .05s 后，原 .45s 必要垂向可达界排除约 2.308mm。
这是该固定状态和缓存路径的协调延迟证据，不是整个场景物理不可行证明。

输入保持原 COM NED 状态、FRD→NED Hamilton wxyz、实际上一次推力 N/体轴率
rad/s、独立控制姿态 reference、33 物理参数、201dense/21coarse/完整 H1
和严格 Source 数学证据。候选仍执行原39条路径、42条终端约束、5mm物理门、
原100次迭代上限和NMPC四项1e-8 NLP容差保持。Source原HPIPM四项1e-9、四组全P上下界及1e-9认证门也均保持；不能将两类设置混称。
实际 observed 使用时仍须真正当次有效 receipt；本模块试验绝不伪造它。

## 最小协调变化

令控制网格 `t_k=t_0+.05k`，固定候选接触时刻为 `T`。
仅当本帧原 `ContactWindowTask::evaluate` 返回：

1. `WAIT`，有本次新生成的 pending `T`，没有 command；
2. 当次原 binder 实际得到 `kBound`，其私有 witness 经 Window 真实消费，
   不从数值 primal、必要 screen 或历史诊断制造 Bound；
3. 原 owner 仍 `TERMINAL_READY`，实际缓存和独立 reference 已按原门冻结；

外部协调器才调用原 `owner.request_handover`。这个调用重新检查原 readiness、
缓存、reference、时序及所有权门；失败不产生新控制。
不修改 `ContactWindowTask` 或 `RuntimeControlOwnershipStateMachine`。

原本地 `ACCEPTED` 仍在请求 tick 的 `t_k+.001` 独立记录；它不确认模式。
原20Hz模型在 `t_{k+1}` 才提供严格 post-request 的独立 rates/status 反馈，
不使用同帧 `.002s` 快速反馈，不预先确认 owner，不重标 source 或反馈时刻。
严格实时运行仍受实际 release/采用时钟约束，不能用此功能时钟替代50ms资格。

从 `t_k` 到 `t_{k+1}` 完整保持已经实际采用的旧 Native 缓存 `u_prev`。
必须标为 `UNQUALIFIED_HANDOVER_HOLD`，没有新的 terminal ADOPT。
首 Bound 对应另一条 `u0` 路径的证书、旧 Proposed50ms hold 证书以及旧 Source
资格都不能授权这段不同缓存路径。此段的真实物理合格性仍须原独立整任务评价，
本流水线不新授 Source、连续路径或长缓存持有资格。

在 `t_{k+1}`，用真正的新实际状态、实际 previous、当次有效预测和新的序号，
再次调用原 Window。原同 `T`、不同物理 tick 的第二 Bound 才使 COMMIT；
只有原 owner 已由独立反馈成为 `HANDOVER_CONFIRMED`，且原首命令连续性门通过，
才可返回当前私有 witness 的 `u0`。唯一外部采用方实际缓存该 command 并推进 plant。
request、ACCEPTED、模式确认、COMMIT、command资格化与实际 ADOPT 分别记录。
首 Bound、ACCEPTED 或 COMMIT 单独均不得产生 ADOPT。

## 失败和原API边界

第一帧无 Bound 不请求交接。H0、非法/失效 Source、原预测硬失败均由原 Window
进入 RECOVER；第二帧同类失败也必须无新 command、清原 binder/history，再走原
独立 POSITION 请求、受理、反馈、恢复确认流程。
原 `.5s` WAIT、`.8s` RECOVER、max2搜索、固定任务截止和模式 watchdog 不延长。
缺独立模式反馈时，即使第二 Bound/COMMIT 也不得输出 command；保留原超时/恢复。
恢复运动只能由原独立恢复执行者授权，不能由失败候选代替。

原 WAIT 的“第二帧 soft noBound/机会缺失”只清 pending 并继续 WAIT，未暴露外部
`recover()`；同物理 tick 重复 `evaluate` 会 ABORT。最小协调策略在已提前请求
交接而本次确认失败时，直接调用现有 public `task.abort`，明确记录
`SAFE_ABORT_NOT_RECOVERY`，撤销 binder/history/owner 输出并停止该终端任务。
它不声称已经进入 RECOVER、恢复确认或可以继续推进旧缓存。该分支是明确的安全
停止边界，不要求新增共享API或第二个恢复计时器；若真实任务在此停止，再按其
实际证据定位后续必要修复。不能通过预确认、造 Source 失败、改 clock 或伪造恢复绕过。
原 `BLOCKED_NO_PUBLIC_SAME_TICK_RECOVER_API` 阴性证据保持原值；选定的安全停止
行为以同源原 public abort 的新实际阴性回归另存。

## 模块构建、验收与后续生产边界

构建数据流和可复现命令见[构建说明](../guides/OBSERVED_WINDOW_HANDOVER_PIPELINE_BUILD.md)。
使用已封64外包和 exact fullH1 rebase 的同两个数学 packet；KnownSynthetic 仅是原
模块 fixture 渠道，不宣称第二帧完成了新 Sensor/Source/reader。
原 actual401 状态/previous/physics逐值绑定；`.05s` 旧缓存推进采用原10D
`window_test::advance`，不是整任务13D actuator/contact plant。

正例必须实际完成 first Bound/WAIT、此后请求、本地受理、下一网格独立反馈、
第二次实际求解/Bound/COMMIT、原 owner 首命令资格化、唯一模块缓存 ADOPT，
再以原模块 plant 推进 .05s；独立解析 ZOH/数值核验必须绑定同一实际 command。
保留原完整请求、所有真实后端attempt、private accepted result和采用/状态事件。
负例至少覆盖 first H0/坏Source、second H0/坏Source、ACCEPTED无模式反馈，
以及原 soft noBound API边界。数值/物理门不因失败而改变。

正例模块通过也不构成 observed Source、完整接近/捕获/首次接触/连续驻留、
完整功能 PASS 或原50ms实时资格。生产接线仍须由原
独立评价器读取新事件、未资格 hold 和实际采用数据；之后重新跑真实 Source前缀、
完整离线任务及同版本严格时序，历史失败保持原判。

## observed 反馈原值日志补充合同（2026-11-09）

本节只把已接线的外部协调调用原值写入 observed 生成器日志，替代首段“harness尚未接线”的旧范围描述；不增加状态机、反馈来源或控制行为。完整任务与物理评价尚未由本补充取得资格。

原 `refresh(now,position,ready)` 先按相同顺序观察 vehicle/state、heartbeat、recovery source，再恰一次调用 `observe_feedback`。现只把该次原 `RuntimeClock` 和 `ownership_test::feedback(position,clock)` 存为局部值；调用次数、`at(now)`序号、原 `now-.001` sample time和feedback flags均不改。仅实际 `position=false` 的rates分支在该调用返回后发 `BODY_RATES_FEEDBACK`，先记原返回值再执行原ASSERT。主20Hz调用显式传本次cycle供日志，恢复POSITION调用不产生此事件。它仍是现有ROS-free独立模式反馈模型，不是实机PX4反馈。

事件schema为 `observed_body_rates_feedback_v1`，含该次clock的now_s/epoch/event_sequence/reset，原status的message_version/nav_state/arming_state/failsafe及完整六字段timing，原control的message_version/所有13个flag及完整timing，owner_before/after、request_generation、requested_mode、observed_mode、request_result、accepted与terminal_output_eligible。另保存实际10D state、四维cache/old、cache_time、adoption_sequence、producer和task_generation；不刷新或重标缓存时间。独立读者须从rawflags解码、检查sample/receive序号严格在真实请求后并绑定下一实际20Hz tick，不能相信after标签本身。

`EARLY_HANDOVER_REQUEST` 与原 `BODY_REQUEST_ACCEPTED` 补同一次实际API的clock、原返回值、owner前后和generation；请求仍为t_k、受理仍为t_k+.001，各自原API与at调用仍恰一次。本地ACCEPTED不确认模式。`HANDOVER_HOLD`补实际cache/old/state/producer及generation，明确整个原[t_k,t_k+.05]保持旧已采用控制，Source/Proposed资格仍false。独立评价必须结合原 ACTUAL_HOLD_BEGIN/END 和逐5ms step中的真实u、adoption和cache_time，证明首Bound另一条u没有在ADOPT前被消费。第二次Bound、原owner资格化与actualADOPT仍完全由原接口和事件认定。

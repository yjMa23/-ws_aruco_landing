# 有限接触机会选择与离线四态任务契约

日期2026-10-11。实现前契约；仅明确合成输入、ideal-rate离线验证。真实联合prediction/execution资格EMPTY、真实H=0，禁止由本模块宣称安全概率、PX4采用或实际触地。

## 输入输出、依赖与假设

ROS-free C++17 ContactWindowTask独占已验ContactTerminalCandidate；不修改point/guard/coverage/rollout/solver及冻结baseline。调用者串行传入共同预测packet、当前COM NED p/v及FRD→NED Hamilton wxyz、实际上一控制及误差球、physics、whole运动界、dense时间索引；以及最多20个严格递增的绝对候选T(s)。求解网格原0.05s，T必须精确等于某个active coarse endpoint，不能吸附时间、更换当前状态或重标预测来源。任务生成严格递增request_sequence，source_sequence由packet保持；代入fixedT并截取dense prefix，保留原source packet全部字段。

输出四态WAIT/COMMIT/RECOVER/ABORT、原因、锁定T、当次候选逐条status/request_sequence/完整evaluate耗时及无candidate诊断；只有真实同请求正witness、当前完整context、ownership和连续性门通过时才返回可消费的物理[N,FRD rad/s]命令。不会返回零推力/hover假fallback，失败当次没有命令，调用者不得推进plant。WAIT和恢复运动归独立approach/position接口，任务只输出意图，本文不资格化其真实控制效果。

依赖唯一现有RuntimeControlOwnershipStateMachine，外部独立提供state/heartbeat/recovery source/readiness、冻结实际上一normalized输出与独立姿态reference、request受理报告和PX4 flags/status DTO。本任务不构造这些feedback，不将ACCEPTED或COMMIT当BODY_RATE确认。thrust N→normalized仅使用显式正有限scale与synthetic来源标签，不能称实际推力标定；独立姿态reference必须REFERENCE语义，不能把measurement冒充reference。首次调用绑定owner实例，owner必须存活到任务结束，更换实例锁存ABORT并撤销原/新两者；新任务不能接用已有TERMINAL_CONTROL。传入owner只能串行唯一消费本模块输出；本地单对象契约不证明进程/publisher唯一性。

## 窗口与选择推导

每候选T计算必要可达球screen，再对同当前输入实际solve，并将真实controls送入完整refined rollout。候选集合为
F(t)={T_j | source/time/H合法 ∧ not_excluded ∧ raw0/VALIDATED及原KKT/closure门 ∧ path39与terminal42严格正coverage}。
必要球通过仅避免提前排除，不能晋升候选。选择min F(t)，在首次正witness停止，避免后续evaluate清掉所选witness。不插值两个可行T，不把离散候选集宣称连续可行区间。空集合返回WAIT并撤销未commit候选；输入/预测硬失败直接RECOVER，不能用迟滞掩盖。

等待confirmation_count个**不同物理时刻**，同绝对T每次都重新有正witness才COMMIT；无窗口、T变化或失败立即清pending count。重复物理时间/事件序号、回退/错epoch/reset/非有限clock锁存ABORT。COMMIT后T不可更换；每新tick以当前反馈重新求解该T（原N递减）。其失效、solver失败、ownership失效、T耗尽立即撤销witness/history→RECOVER，无命令。候选N<1或>20、未覆盖dense endpoint等走原门。扩大初始/预测/控制球不会改变原constraint门；测试同mean/candidate大球的拒绝，不能依必要球扩张宣称更可行。

## 四态、计时与恢复

WAIT入口固定wait_start，有限max_wait；全任务有固定mission_deadline绝不被无窗口、重复request或恢复刷新。COMMIT只是固定T的计划；owner TERMINAL_READY时才发REQUEST_BODY_RATE意图；HANDOVER_REQUESTED等待独立post-request反馈；HANDOVER_CONFIRMED资格首命令，TERMINAL_CONTROL资格后续命令。其他非法owner状态或owner已有ABORT/EXIT失效进入RECOVER。首命令的normalized/rate/独立reference/时序跳变仍完全由原owner门检验，原名义u slew也不改变。

RECOVER从当次失败时刻固定recovery_start，清binder并增generation。该次只owner.abort，不尝试失败结果fallback。后续独立事件若有新鲜恢复源，调用原begin_recovery产生POSITION意图；反馈确认后仍RECOVER，只有显式acknowledge_recovery事件调用原ack才回WAIT，必须重新readiness/previous anchor。mission_deadline不变，因此反复恢复不能无限WAIT。缺源等待至max_recovery后ABORT；人工abort/clock故障立即ABORT且不能经普通恢复解除，本模块没有自动reset绕过锁存入口。T截止不等于触地，若无外部触地协议本任务截止RECOVER；完整离线runner在执行到T后独立评价actual precontact并停止，不能宣称DONE/碰撞。

整个evaluate含候选复制、选择、solver、coverage、owner门和输出准备，沿原1.0s开发deadline；最多20候选且每条后检查总wall budget，超时撤销无命令。异常同样fail closed。constructor不在request计时；内部elapsed在返回前采样，完整调用耗时由外部在evaluate返回后单独测量并按原1s门核对，记录50ms错期。输出移动避免最终审计数据深复制。此门不证明50ms实时/WCET。紧急撤销owner可复用当前clock（原abort即使clock非法也撤销，可能额外锁存clock fault），不可伪造新反馈/事件来掩盖超时。

## 实现验收与独立验证

1. 实际backend搜索：短T原solver失败后继续另一真实T，只消费最终正witness；无窗口、原infeasible/大球/H0/OOD/stale/非法T/过20/空列表，保持无command/no plant。
2. 同T两不同tick迟滞，失效清count、COMMIT固定T、source变化不伪造seq；后续同T完整重求解。禁止使用fake callback/result证明选择器。
3. request与feedback分离、首命令连续性/measurement reference拒绝、owner已故障、不一致/旧反馈，clock/mission/wait/T/recovery timeout、独立恢复必须显式ack、人工abort锁存。失败清history用真实相邻有效warm control对照与reset后cold证明。
4. 新完整离线实际plant任务：原五可行场景及infeasible，逐tickWAIT/意图/COMMIT/控制实际记录；每终端命令来自本tick真实witness。独立连续plant 0.005s小步与独立解析ZOH核对，actual path39/terminal42、p/v/R/omega及impulse/energy/separation原门；不以预测x_N替代actual。失败tick不推进plant；独立恢复仅另事件后才可行动。
5. Python独立读取完整原request/result及任务trace，核对T/时序/候选排名/状态/command=NMPC u0/feedback门，并重放实际plant，不重新求解或复用历史positive witness。若首次失败保留原sources/日志并先记录修复证据，不放宽旧门、不删除失败请求。
6. 原binder23+point12/guard25/coverage23/rollout18、ownership70及原NMPC22门（固定ROLL/冻结HEAVE/六场景/消融/warm/cold/reset/失败清history）、安全包565/33回归。文档与源码hash、11历史树/范围外dirty/index/HEAD/branch保护一致后仅声明本轮实际范围。

冻结baseline公平对照、必要消融、真实联合校准与完整碰撞/rebound/settle仍是独立后续验收；上述新runner不是其替代。旧threshold、库与失败输入只读。

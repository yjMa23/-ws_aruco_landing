# 实际恢复后再次提交的离线执行契约

2026-10-13，编码前冻结。仅 ROS-free、explicit known-synthetic 模块资格；原所有 FAIL、baseline、core、门限和旧实验输入保持。接触前固定终端时刻称捕获时刻，不称着陆成功。

## 输入、输出与假设

输入是原共同任务五 canonical motion 的 600 个 immutable forecast（每包 21 coarse/201 dense、33 物理/几何参数），原 COM(.04,−.025,−5)、Rx(.005)Ry(−.007)、零速度和 hover14.715N；共同 absolute epoch1000s，30s mission deadline1030s。每次消费时仅将本执行器的实际 x、实际上一采用 cache、binder generation 和实际命令 reference 写入原请求。GT 仅为显式离线源/plant/独立评价；无 nominal endpoint 或恢复状态重置。

原 20 future coarse endpoints 逐点枚举、较长时域优先、two-confirm、WAIT≤.5s、RECOVER<.8s、完整 controller/native/owner/adoption≤50ms、原39/42、原100迭代/KKT/容差保持。复用已资格化 FULL 库、默认OFF nominal FIXED/refinement、原 candidate reservation，不注入外部 primal。每次 COMMIT 选择的新绝对 Tc 在命令采用前确定，随后保持不变；不得延长旧 Tc、复活旧锁/失败 candidate 或用新结果重分类旧 FAIL。

输出包括所有 plan/attempt/accepted request/result、owner generation 和握手事件、唯一 ADOPT、actual x/cache/old/reference、每个 .005s RK4/ZOH 小步、39/42/几何/误差、未提交碰撞 trial、完整周期及 solver/backend 耗时、失败分类。成功率/actual_touchdown/landing_success 不由本模块产生。

## 原恢复与再握手

原 task 进入 RECOVER 时会清 binder/pending/locked Tc/dispatch/history，并使旧 generation 无效；独立 POSITION 请求仍在 failure+.002s，真实新 POSITION feedback 在+.010s，第一次 native 输出在+.020s。只有这个既有20ms缓存空窗可继续使用实际旧 cache。原 recovery governor 限制实际新控制到原绝对界及 Δu=(3N,.15,.15,.15)×hold/.05，保存原 native 请求，不改 native 内核。首恢复 hold=.03，以后 .05s。

恢复 checkpoint 为从实际 failure x 的上升≥.05m 且实际 vz<0；独立物理进展和新 POSITION feedback 必须同时成立。调用原 `ContactWindowTask::acknowledge_recovery`，owner 必须返回 APPROACH_CONTROL，task 返回 WAIT。ack 不改变 actual x/cache/old/reference/ref_origin/adoption sequence、冻结 baseline 对象、native 对象或参考生成器。原恢复入口的 native reset 行为保留，但 ack/reentry 不额外 reset。

ack 当 tick 不调用 evaluate（原严格 clock 禁止同一时刻再次 new_tick）。继续实际原缓存到下一20Hz tick，刷新真实 POSITION、vehicle/heartbeat/recovery source、新 readiness，再按原 cache/reference 冻结锚点。原 two-confirm 和 BODY request accepted 与后续 BODY feedback 分开；只通过原 owner 门的命令才能再次采用。第二 COMMIT 的 Tc 来自当前20端点，其绑定和缩域 solve 使用新 generation 的实际历史。第二 Tc 后继续原独立恢复并再次实际 checkpoint/ack；模块此处结束，完整30s deadline仍为1030，不增加预算。

## 冻结实验与负例

正例五原 motion、method3 FULL 各完成两个固定 Tc 和两次连续恢复；禁止在新失败后换输入、门、恢复目标或 Tc 以寻优。若不能达到则保存完整失败，不能凭组件 PASS 宣称模块通过。

负例均 STATIC 同初态/原输入：NO_OPPORTUNITY 在首次 ack 后将消费 trusted H 明确设为 .025s，原完整 source/20coarse 不删，原生成器输出 empty，原 .5s WAIT 到 RECOVER，无第二采用；MISSING_FEEDBACK 在首次 recovery 请求后缺少新 POSITION，只执行已授权20ms旧缓存，停止物理、软件 .8s watchdog 导致 ABORT；ACK_TIMEOUT 为明确丢失恢复 ack 的 consumer fault，实际原 governor 恢复持续至原 .8s deadline 后 ABORT，即使 checkpoint 已满足也不伪造 ack；MANUAL_ABORT 在首次实际 ack 后主动中止，没有新 terminal/plant 副作用。观测宽球链负例由独立任务消费，不能在此改成 deterministic 输入。

## 量化验收

五正例必须独立确认每组两次不同 Tc、Tc 前已绑定且跨 tick 不滚动、两个实际终端采用段均到 Tc、两次20ms恢复空窗和 checkpoint/ack、generation 隔离与新 POSITION/两确认/模式握手；实际 x/cache/native 积分状态无跨 ack 复位。每个 adopted/control/step identity 唯一且时序连续，原源 SHA 与旧共同源逐字节相同。

独立 Python 不调用被测 binary/core/solver/plant，重算 source、COM→body、native float≤5e−5、actual RK4/exact ZOH≤1e−10、39/42/全部 metrics≤1e−10、真实 reference 传播、恢复 governor 及几何 interval；candidate原 dynamics≤1e−8/KKT≤1e−7并重算原39/42。恢复和 terminal 实际 path 必须原门通过，正常native既有负样本单列保留。所有 controller/native/owner/deep-copy/小记录写出计入50ms，任务后大JSON导出单列；输出 mean/P95/P99/max/miss，不称 WCET。四负例完整重放、无新第二采用，物理停止与软件时间分别报告。

源/依赖/config/argv/env/exit/log/SHA、所有新失败和原保护 manifest 封存。可执行 build/raw 在 tmpfs；只保存新增差异及完整 SHA manifest，不复制旧共同源、baseline或库。此模块不开放 SITL、在线接管、真实动态接触、正式采集或实机，不 stage/commit/push；GOAL 未 ACHIEVED。

## 首次实际失败后的有界搜索补充（实现前）

原 nine-case 实测四个恢复后确认 tick 在未采用 donor u0 的情况下合法回 cold；N19 raw4 后继续全部候选，累计51–66ms拒绝。HEAVE 第二 COMMIT 尚未采用任何新 terminal 就在 N18 raw4恢复，不能称再次实际采用。raw4不构成物理不可达证明。原失败/原实际输入永久保留。

新 `maximum_opportunity_attempts=2` 与 `opportunity_search_offset` 是显式默认0的软调度输入：0保持原无限尝试（仍最多20）；新协议在 WAIT 每tick按原最长→短排序旋转 offset，优先同 pending Tc 实际重算，最多两次 binder 尝试后回 WAIT。runner按最后实际试过的相对 horizon slot推进 offset modulo20，原全20绝对端点仍逐tick保留并分类 tried/untried/previously_expired。下一tick重读新 source、实际 x/cache，不能保存失败 primal 或 witness；新的机会到来不复用旧 feasibility。COMMIT 仍只有原 locked Tc，不能轮转/延长。

两次限制只是累计开销保护，不承诺单次≤50ms，也不称已尝试全部可行机会；单次超时仍原硬失败。本轮10个50ms WAIT tick最多20次新候选尝试，未试/过期/无H明确报告，既不增加.5s WAIT/.8s RECOVER也不制造静默等待。预算/offset越界输入必须拒绝；默认原输入及行为保持。新实际组须再次完整solve/执行/独立验证；不凭此前数学重放或预算单测宣布通过。

## 延迟再提交补充（实现前）

有界9组真实实测四 motion 达到两个不同Tc和两次恢复，HEAVE仍第二COMMIT之后、首次第二terminal采用之前N18 cold raw4；它是新失败而不是不可达证书，原Tc1015.9/原actual/request/cache/source/诊断固定保留。有界组和首次失败组都不重分类。

默认OFF `CONTACT_COMMON_DELAYED_REENTRY` 只在首次actual ack后的新recommit协议启用原已验证 `prepare_contact_delay_prefix` / `accept_dispatch`，不改变第一捕获和原48路径。创建时 Tc（creation）=当前实际20Hz tick，Ta=Tc+.05，未来初态由原10个真实held-cache前缀cell计算，`initial_node_index=1`、request_time=Ta、origin/source仍原创建时刻，不把future state当实际测量或重标source。原positive prefix和future freshness必须通过，原1s source仍1s、终端绝对T不改，至多19有效OCP interval。

核心生成dispatch时还没有新命令；本执行器只保持原实际cache到Ta，独立BODY feedback/owner允许后，receipt复制原创建身份并明确用Ta的实际执行x、实际cache/control和预登记当前exact-odometry误差球1e−4替代测量字段。包络包含检查、原owner跳变/参考门和完整50ms门通过才唯一采用u0。先前未采用pending候选永不作warm donor，后续真实receipt采用后才允许原合法相邻history。创建时保留source epoch/sequence/point，Ta不改成新source。

独立命令reference在dispatch的held-cache前缀期间也按实际bodyrate传播（包括原缓存生产者为POSITION的首次dispatch）；无dispatch POSITION期间仍保持原native desired reference。这修正的是明确采用协议的参考语义，不将actual attitude重标成reference。末周期复用原qualified-tail前缀到固定T，不构造N0；T到期仍原RECOVER，再真实20ms切换/第二checkpoint。

新五motion+同四负例实际和独立重放须重新完整运行；分别核current→future前缀的每个原39/42、receipt身份/源龄/actual包络、零提前采用、candidate原动力学/KKT/39/42和真实T。失败receipt无plant副作用且清local pending，不撤旧T/FAIL。统计joint age0域在Ta必stale，仍拒绝；本known-synthetic修复不延长任何统计artifact年龄。

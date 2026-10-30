# Observed STATIC 严格运行独立读者

本文件先于读者编码登记。读者仅用于测试证据，不启动 mission、不重放计算延迟、
不改写原 case。入口为 `evaluate_strict.py --case CASE --output NEW_JSON`，Python
入口为 `evaluate(case) -> dict`。输出必须为新文件；所有临时测试目录位于 `/home`。

## 输入与命题

同一目录必须同时存在原 command、process_result、runner_result、GTest、log、
全部 Source frame/timing/proof、全部 request/result、原 contact input/steps/summary、
events 和 contact cycle CSV。按有序路径、长度和 SHA256 固定输入身份，评价结束
重新核对。command 绑定通过的同 ELF 功能报告及其 case identity/SHA；此绑定不把
功能结果转成实时结论。功能报告的原 contact input 也按成员 SHA/字节绑定，严格
case 的原13D初态、physical/contact/motion及初始缓存必须相同；同时单独核原
`.005rad X` 后乘 `-.007rad Y` 初始姿态、零速度/omega和原14.715N缓存。
初始producer保留母生成器的`INITIAL_CACHE`；它不是一次POSITION采用。
功能报告的`stages.continuous.trajectory_proof_reference`同时绑定case内完整无损的
`functional_acceptance.trajectory.json.gz`。strict读者先复用准入函数核普通文件、
实际bytes/SHA、完整解码proof的内部canonical hash、case和packet/完整proof SHA；
这些证据来自完整功能读者已实际执行的数学验证，不在strict前重新计算trajectory。
最终封口再核同一reference文件的普通文件身份、bytes/SHA，并保留原功能报告SHA
不变；即使报告未变，证明文件缺失或被修改仍不得授予strict完成。

`strict_timing_run_complete` 的命题是：确实从原始 1000 秒状态启动独立 StrictPlant，
持续采用原真实 cache 推进，同一实际进程自然返回且完整封口，物理和时钟证据可核。
自然失败、Source 超时、物理 trial 失败不等同于证据截断；失败原因必须保留。
进程被杀、缺原始成员、诊断模式、延迟重放、状态重置或非法采用均不得授予完成。

## 独立检查

使用 NED COM、FRD 到 NED 四元数、FRD 实测角速度；时间单位为绝对模型秒。
逐原宏步检查连续 13D 状态、原 `.001 s` 最大步长、实际 adoption/cache_time/
producer、原 grid 边界 `old=cache`，并复用原 postcapture 独立自由飞行、接触
RK4、首触及力/积分公式。失败 trial 不施加其候选终态；保留同刻 ideal-rate
变化和实际失败。summary 的历史 `first==Tc` 布尔值不作为接受条件。
同刻成功commit与下一次失败trial属于两个阶段：commit快照和50ms历史sample保留
trial前omega，失败trial记录独立保留已实际采用的新omega。只有同刻已停止且原
failure匹配的快照使用失败后omega，FINISH和summary必须保留它；不得改写先前
commit或丢弃失败trial的ideal-rate副作用。失败trial的冲量/功沿原Trace不计入
成功宏步累计量。

STRICT_START/FINISH 保存 snapshot；STRICT_COMMIT 保存 requested、actual、candidate、
deadline/end、gate_wall_time 和可选 terminal_ball。snapshot 的 state 为10维，omega
为3维，cache/old各4维。采用必须绑定真实当前身份，gate wall 不晚于 deadline 且
严格早于 end，剩余 hold 在 `(0,.05]`。逐分量增量上界为
`[3,.15,.15,.15]*(end-gate_wall_time)/.05`，原推力/rate box 保持。
accepted事务还必须精确满足`adoption.time == actual.time == gate_wall_time`；不得
把新控制用于真实gate之前的物理追赶。`STRICT_ADOPTION_STATE_UNPROVEN_AT_WALL`
拒绝须有严格正的cursor到gate差、未变的cache/old/adoption且无Trace failure。
该拒绝可成为自然完整运行的真实结果，不代表合法采用或实时通过。当前C++真实
wall下无法证明该采用点状态；reader同刻采用正例是合成测试，不能冒称实测成功。
TERMINAL 四球独立检查实际位置/速度范数、SO(3) 最短角和实际 omega 范数；
球中心必须为 requested 的实际状态/omega，半径逐字保持当前冻结生成器原四个
`.0001`，不得扩大。终端计划须与同周期、同请求时刻的唯一原PLAN匹配。
按2026-10-30用户明确澄清，100ms只用于本任务首次新窗口的实际TERMINAL采用。
读者从有序真实accepted事务及ADOPT身份推断首次，不信事件自称的first布尔值；
首次须满足`selected_time-gate_wall_time>=.1`。之后selected Tc锁定不变，原N递减
及最后50ms控制保留，每条实际hold仍须完整落在固定Tc前，并满足原Source新鲜、
覆盖、当前四球、box/slew和真实deadline。该尾段规则沿
`CONTACT_WINDOW_TASK.md`与`CONTACT_WINDOW_OFFLINE_PROTOCOL.md`，没有延长窗口。
首次剩余时间及来源/NMPC数学分别报告，缺证据保留 UNRESOLVED。

Source 输入按同刻历史 sample 绑定实际 state/cache/omega，独立重算 COM 到 body
换点。请求、producer返回、证明完成返回、物理返回与其 wall 采样点分别检查；
`physics_lag_s=physics_sample_wall_time-physics_return_time`，不能要求 lag 为零，
不能拿物理 cursor 代替真实 gate wall。

## 时间门与结论边界

完整 Source、NMPC 请求及 whole 周期分别给出同 case 的 mean/P95/P99/max 和
`>50ms` miss；分位采用 NumPy 默认线性分位，与原结果报告相同。完整 Source
使用LIVE_SOURCE_RESULT的complete_source_through_output_s，包含构造、独立证明及
source frame/proof/timing必要文件flush和fsync；事件自身记账另属whole。独立
请求墙钟先取样，再开始Source计量；取得墙钟时的物理锁等待由whole保留。
绝对complete_source_output_model_time约束实际采用，producer/backend时间另列，
不相加拼端到端时间。已测成本在后续物理拒绝时仍保留。
原 `T_ctrl=.05s`；NEXT_DEVELOPMENT_PLAN §5.5 冻结的 solve 门为
P95≤`.5T_ctrl`、P99≤`.8T_ctrl`、max≤`T_ctrl`、formal miss=0，并要求无非有限
解/unsafe fallback。完整 Source 或 whole 的任何已知50ms miss足以使实时门 FAIL；
未到达 NMPC 或未证明的安全条件保留 UNRESOLVED，不创造新的阈值。

捕获、首触和连续驻留未到达时分别为 NOT_REACHED。到达后使用原完整独立数学
读者；sampled settled 不授予连续100ms证明。source_gate_pass、qualified_adoption、
full_offline_goal_pass 始终 false，实际 strict 命令另计数。

## 构建与验证

无新依赖，使用项目现有 Python3/NumPy 和独立物理模块。只运行模拟证据夹具：

```bash
export TMPDIR="$PWD/build/observed_static_strict_local/tmp"
mkdir -p "$TMPDIR"
python3 -B -m unittest discover \
  -s src/aruco_precision_landing_cpp/test/contact_observed_static_offline \
  -p test_evaluate_strict.py -v
```

验收必须包含完整封口的实际时序失败夹具，以及诊断/延迟重放、原状态重置、
错误 actual_previous、迟到 ADOPT、缺 process seal、末行截断、跨版本和统计漏计
等拒绝例；还须包含非零rate提交后同刻trial失败的前后阶段正例、篡改旧commit/
丢弃失败后omega的反例，以及首次不足100ms、锁定Tc后合法50ms、变更Tc三类。
夹具不登记、不执行实际功能任务或 strict 任务。

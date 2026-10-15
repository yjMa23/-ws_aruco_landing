# 单周期延迟排队、独立接收与完整物理时段

本合同在实现前登记；结果另见实际报告。仅明确合成、ROS-free、单线程 ZOH 数值域。无真实 PX4 采用证明，真实联合资格 EMPTY/H0，运行禁令保持。复用原前缀、binder、owner、continuous plant；原 GN/guard OFF、source age 0.05s、20ms creation/reference 对齐及所有约束门不变。

## 问题、输入输出与身份

使用 NED COM p/v、FRD body rate、Hamilton FRD→NED q；时间为 synthetic epoch 内绝对秒，推力 N。Tc 是当前规划时刻，Ta 是原 coarse node1，固定接触时间 T 不移动。输入为原21 coarse/201 dense/source packet、当前估计及球、实际旧采用记录(control/time/epoch/sequence)、独立控制参考 Tc。延迟只支持原一个50ms周期。原零延迟入口默认保持。

规划只在 Tc..Ta 的旧实际采用控制前缀通过完整 path、同源 Ta 新鲜、Ta..T 实际求解与完整 coverage Bound、owner 合法后产生 pending descriptor。descriptor 为 epoch/binder/owner/request 身份与 creation/adoption/hold-end 时间，没有控制。公开 pending witness 仅审计，不允许反注。保留旧控制证书仅在完整正规划后输出，执行器独立按旧 cache 积分物理时间，规划函数本身不推进 plant。

接收输入包括 descriptor、Ta 当前估计及球/physics、旧 cache 记录、独立 Ta 控制参考与单调 consumer sequence。私有 pending 保存 actual validated witness、Tc 独立 reference 和旧 cache。只有 exact Ta、完整身份、同 epoch/owner、旧 cache 一致及估计球包含于 prepared future 球才可进入原 owner continuity 门。位置/速度采用 ||observed mean−prepared mean||+observed radius <= prepared radius；姿态采用 SO(3) 相对角同式，角速度用 FRD norm 同式。参数逐值相同，所有球有限非负。原数值传播1e−10/cell用于均值算术比较，不扩大控制/物理/覆盖门。

独立 Ta reference 必须等于 Tc reference * Exp(held old omega*(Ta−Tc))，采用原数值传播预算；不能用 actual 测量 q 充当 reference。owner qualify 接收创建时 Tc reference，command.creation=Tc/source=原 Tc，clock=Ta；不伪造 creation=Ta 来绕过20ms门。成功只返回一次原 u0；外部执行器明确 ADOPT 并更新缓存，下周期按反馈验证记录。receipt 是独立 ready-to-adopt 软件事件，不是物理执行后 ACK。

## 状态、末段与失败

WAIT 仍需不同 Tc 确认，COMMIT 锁定 T，handover request/local acceptance/独立 mode feedback 分开。pending 未接收、早/迟/重复/错身份/时钟/缓存/球/reference/owner、过期或 OOD、人工中止都撤销 pending、清 history、无新 command/直接 plant 推进。成功 receipt 后只允许一个相同物理 Ta 的新 planning tick（event sequence 严格递增）；默认重复 tick 仍拒绝。独立恢复沿原 ack/预算。

Ta==T 时不求解 N0：只有上一实际接受命令的 hold_end==T 且 cache 一致、owner 有效、当前新 source 和 held 前缀 path+terminal 都通过才返回 tail retention。helper 的 allow_terminal_tail 默认 false，默认原 N0 拒绝保持。T 到达进入 RECOVER，不能宣布 DONE/触地。Ta>T 拒绝。

新增延迟 planning 完整 wall（前缀、全部 refinement、复制、owner）不得超过 Ta−Tc；超时清一切可消费输出。原零延迟1s development gate保持。actual executor 的时间不是 wall time；精确50ms tick 不证明一般异步抖动、真实执行 lag 或 WCET。

## 验收与独立参考

五原 STATIC/TRANSLATION/HEAVE/ROLLPITCH/COMBINED source/config/T1001 保持，完整1000→1001的20周期/200个实际5ms子区间；初始独立approach保持、17个未来采用事件与最后 tail保持。每步 actual plant/39path/42terminal/足gap/相对速度/姿态/冲击代理、全部原请求/source及 event/clock/owner/cache/solve attempts 记录。独立 Python 重算 RK4、解析 ZOH、甲板/接触指标与区间几何，沿原1e−10 dynamics、1e−8 constraint/1e−7 candidate门；不调用被测 solver/plant。

异常 receipt、人工中止、缺失/过期反馈、source OOD、未来球不包含/非法数值及 owner变更须无命令/无额外物理推进并清 history；warm/cold/reset、原零延迟/前缀/reservation/window/NMPC22/preflight6/冻结ROLL/HEAVE与经审计纯C++包回归保留。原 native double、reset/fresh、cold26、名义恢复和历史50ms FAIL不删除或改预期。实际触地/成功率未测用 null，代理不能称反弹/稳定性，不能以该软件合同称最终 GOAL 达成。

首轮发现新增正例 fixture 的旧 adopted error 默认为0，而 receipt 声明 angular ball=.0001；门正确拒绝。完整测试显式声明旧 cache 推力/角速度误差 .001N/.0001rad/s，使前缀/未来集合按更大误差构造；原 source/state/control/T 与接受门保持，首轮 raw/source 保存。已采用控制的不确定性必须由当前执行输入提供，不能假定新规划误差自动属于旧控制。

WAIT 中 T<=Ta 的机会只作没有正控制区间的排除，不调用 N0 backend；继续同一有限集合的后续 T。COMMIT 的 T==Ta 仅上述已有采用 tail 合同可通过。五正例初始两次同时提供短 T 和原 T1001，检查延迟不可用机会不阻挡正确窗口。

## 原 warm 失败输入冻结后的初始化选择（改 binder 前登记）

空隔离 release 再次失败：STATIC/TRANSLATION/HEAVE 在 Tc1000.6/Ta1000.65/N7，warm raw2/100SQP/600QP，原同请求 cold raw0/6SQP/36QP；COMBINED 在 Tc1000.5/N9，warm raw0但64SQP/384QP超过完整50ms。instrumented audit 保存每个原 source/request/全部实际attempt，失败请求不换值。保护额外唯一落点 contact_terminal_candidate.cpp 的修改前字节。

最小调整仅 binder 的显式 req.initial_node_index==1 域：合法输入/source/可达性检查之后、当次第一 solve 之前清 solver history，以原正常 cold 初始化开始；同请求 reservation 后续仍用已验证 primal。默认 offset0、不变 solver API/生成模型/代价/迭代上限/数值门/既有 warm/cold/reset 全部保持。没有新 cold 候选外部晋升，任何实际失败仍清history。

独立验收：从原 audit 的四个冻结未来请求及当前 Tc/source重建输入，逐值核对 snapshot/full original source，实际冷 binder 检验原完整 coverage；独立 Python 验证新实际 candidate 动态/path/terminal及同输入。然后空目录再次完整五原场景1000→1001，原零延迟五轨迹逐字节/前缀10/2/窗口12/200/NMPC22/冻结ROLL/HEAVE/包571全部回归。原release四FAIL与所有deadline保留；局部 cold 通过不证明实时/WCET或真实接口。

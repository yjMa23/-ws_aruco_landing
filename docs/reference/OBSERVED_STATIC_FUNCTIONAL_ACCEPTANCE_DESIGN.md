# 观测驱动 STATIC 完整功能独立评价设计

2026-10-30，编码前设计。基于 HEAD `0039f75` 的只读核对；本文件不声明实现、功能通过或连续证明成立。构建和准入顺序见 [实施计划](../plans/OBSERVED_STATIC_FUNCTIONAL_ACCEPTANCE_IMPLEMENTATION.md)。旧三次完整任务及其 FAIL 保留，第四次完整任务不能用本设计或局部测试替代前置验证。

## 问题、成功标准和复用边界

目标是对同一个新任务的原初态、完整 Source、实际采用命令、捕获、物理首触和连续驻留给出独立评价。保持原 STATIC 真 plant、质量/惯量/接触 RHS、HPIPM、误差集合、seed/噪声/丢失、30s 任务预算、39/42、5mm、20ms POSITION 握手、固定 `end=Tc+1s`、首触窗 `[Tc+.020,Tc+.900]` 和连续 quiet `D=.100s`。控制输入不增加 GT、Fn、contacted、settled 或评价结果。

当前三处缺口彼此独立：

1. `contact_observed_static_offline/evaluate_static.py` 只接受未捕获、未首触前缀；任何 NMPC 文件只能报告 `REQUIRES_REQUEST_RESULT_READER`，没有完整评价分支。
2. `contact_actual_contact_offline/test_actual_contact_reference.py` 已有完整采用/cache/hold、13D 重积分、首触、摩擦、能量/动量和 sampled quiet 重放，但其 CLI 绑定旧 `common_scene_0_tick_N.json`、旧恢复凭据及严格静止水平控制预测。不能伪造旧输入使 observed case 通过。
3. `contact_normal_slew_mpc_offline/normal_slew_mpc.cpp` 的原 `Controller::request` 要求预测 `v_d=omega_d=0`、法向严格 `-Z`。原 scalar QP、二次首触根和 footprint 极值依赖这些假设。Source 的真 plant 为 STATIC 不意味着其含噪预测均值满足假设。

`contact_static_energy_dwell_offline/energy_dwell_reference.py:calculate` 可保留原样复用，但结论是对末 101 个原宏步、显式局部初值球和实际零 rate 命令的条件定理。完整 13D 数值重积分或步倍增相符不能建立全程 exact ODE 包含关系。

完整功能通过必须为以下独立证据的合取：同一 case 的 Source 数学/身份完整、实际控制链完整、原 NMPC/捕获约束通过、完整实际物理重放通过、原首触窗通过，以及从任务初态到固定结束的连续模型轨迹证明能与正驻留定理复合。strict 必须另用真实计算延迟执行，不由功能评价或历史耗时推出。

## 同一个 case 的 observed 独立绑定

2026-10-30接线核对：COM到机体原点的速度转换必须使用与该状态同刻的实际IMU角速度。触前原ideal-rate采用后它自然等于实际cache rate；触后原13D接触/servo状态的omega通常不同，不能用零rate指令替代。Source仍仅消费转换后p/v，既有模型推算加速度只作为warmup代理量，不能宣称其为触后的真实IMU加速度。strict必须取同一历史snapshot中的state和omega，不能把当前wall的omega配旧网格state。该修复沿用原刚体换点公式和允许IMU域，不读Fn或接触标志、不改变任何Source球。

新增 observed 专用完整读者，复用独立物理公式，不修改旧母 reader 或其结果。输入必须来自本次封存且完整恢复的 case。恢复凭据记录实际写入、fsync、重读、同时存在的全成员与 SHA，不能复制旧 `restore_receipt.json`。

读者先固定 `case_identity`：原运行 manifest、生成源码/二进制/配置、初态/物理输入、事件、全部 contact steps、Source frames、逐帧原始观测/完整证明/独立 receipt、全部 NMPC request/result、结束 summary 和时限记录的完整有序 SHA。摘要只证明身份，不能替代数学检查。数据缺失、截断、跨 case 报告、非法数字或身份不一致均拒绝。

每个 Source 发布以本次 `(epoch, sequence, origin, observed, revision, samples, leaf identities, packet/proof SHA)` 查找，独立重建适配器生成的全部 mean、四球、coverage、motion caps 和坐标。不能用 ready/verified 布尔值证明数学。必须覆盖所执行前缀中的全部帧，包含 dropout、H0、失败和未出版帧；失败不得补旧 forecast。

连续模型的精确身份也须由可信loader闭包持有：`{epoch,sequence,origin_s,observation_time_s,world_mean_pva,proof_prefix_sha256,artifact_sha256}`。`ContinuousForecast`必须同时通过原packet validator和该连续模型validator；verify开始清空，成功后设置。201节点的 `2e-10` 比较只核转录公式，不能代替系数逐字身份；即使只改一ulp且仍在201点转录预算内，也须拒绝。runtime publish/receive从真实delivery保留，不修改这些模型身份；原age0由原guard在真实receive时刻判定，正延迟不得改回origin。

`POSTCAPTURE_FEEDBACK_CONTROL` 通过其 source sequence/origin/point 绑定这个发布的对应 dense 点；独立重建 `p_d,v_d,q_d,omega_D=D^T omega_N`。首次 ACK 的 point 4 是原发布后 20ms 的 suffix，仍记录原 origin 与 observed，不把它改成新 age0 来源。后续每周期绑定当次真正已释放的包，确认全部 horizon/age/purpose/owner 条件。接触状态仅进入评价器，不进入 Source 或控制选择。

物理重放保留母 reader 的实际命令身份、precontact rate adoption 及理想角冲量、13D postcontact 状态、首触事件、完整力/积分/守恒和全部 signed margin 检查。观测输入的绑定与物理 GT 评价分开：独立 plant 可以用原 STATIC 真甲板；控制重算只能用已绑定预测。

NMPC 部分逐 request/result 重建实际 initial/previous、同一 Source、有序候选和 owner/dispatch/cache，沿用既有独立原 39/42、5mm 和求解数学检查。缺一份请求/结果不能把 count 置零或推断捕获通过。保留原进程、GTest、stop reason 和未完成导出；物理后评价不能覆盖上游失败。

结果分别给出 `PASS/FAIL/NOT_REACHED/UNRESOLVED` 及证据 SHA；完整功能布尔值只由完整证据合取计算。旧固定 false 的 reader、run summary、旧证书不改写；新读者输出的是新结果。

## 可实施的最小控制数学扩展

### 保持原物理模型，扩展原 scalar QP 的预测坐标

推荐扩展已有零 rate 法向推力 QP 的适用域，不引入新物理模型或 6DoF controller。原静态入口、类和默认行为保持；新的 observed 入口必须显式消费经过验证的完整 forecast，不能只传当前一个 `TerminalDeckNode` 后假定未来静止。

采用 NED、FRD；`R0` 为当前机体姿态，`r_j=support_j-r_bg` 为 COM 到足端臂，`e3=(0,0,1)`。首次零 rate 命令须经原 rate slew 可达；触前原 ideal-rate 模型随后 `R=R0, omega=0`，真实状态不投影。以当前请求时刻为 `tau=0`，第 j 段开始 `s_j`、时长 `h_j`、推力变量 `T_j`，定义

`H_j(tau)=min(h_j,max(0,tau-s_j))`，

`K_j(tau)=0` (`tau<=s_j`)，`(tau-s_j)^2/2` (`s_j<tau<s_j+h_j`)，其余 `h_j(tau-s_j-h_j/2)`。

同一原自由飞行方程给出精确仿射轨迹

`p(tau)=p0+v0 tau+g e3 tau^2/2-(R0 e3/m) sum_j K_j(tau) T_j`，

`v(tau)=v0+g e3 tau-(R0 e3/m) sum_j H_j(tau) T_j`。

对 Source 连续 mean 的 `D(tau),p_d(tau),v_d(tau),omega_N(tau)`，令 `n=D e3`、`n_dot=omega_N cross n`、`y_j=p+R0 r_j-p_d`。每足

`rho_j=D^T y_j`，

`gap_j=n^T y_j`，

`gap_dot_j=n^T(v-v_d)+n_dot^T y_j`。

这些式子对推力仍为仿射。固定倾斜、平移/旋转预测和它们的非零估计误差都保留在系数中；不能归零。完整 moving-frame 导数为 `rho_dot=D^T(v-v_d)-omega_D cross rho`，原静态式缺少的平移和旋转项由此明确出现。

原增量代价、推力 box/slew、原 16 个 `Tc+.05N,N=3..18` 目标、首次 .03s hold、后续 .05s、最早充分 witness 锁定、有序尾部和每次至多一次原配置 OSQP 均保持。ACK 时确定当前最小 gap 足的索引（并列取原索引最小者），以后不按结果换足。把原单个固定法向 gap/velocity 行改为上述逐足投影：中间四足非负、所选足终端 gap=0、其余足终端非负、所选足终端 `gap_dot=-.005m/s`；原全计划最早首触检查仍决定是否接受。QP 变量数仍不超过 18；节点行的数学含义变化，必须记录四足常数和最小足索引供独立审计。

实现前的等价精简：零rate下同一时刻各足的推力系数完全相同，记 `gap_f=c_f+a^T T`，则四个非负约束严格等价于 `min_f(c_f)+a^T T>=0`。故每节点只需一行，QP仍为原 `3N+2` 行，同时记录全部四个常数与最小足索引，连续检查仍逐足进行。终端锁定足若不是该时刻最小足，则 `gap_selected=0` 与其余足非负矛盾，该固定候选明确拒绝；不改选足或换目标。此压缩避免四个近重复行使原固定OSQP设置达到20000次上限，不修改可行集、代价或求解设置。

此改动是新数学内容，必须先有本设计、构建步骤及相应独立矩阵/KKT/边界验证；不能用删除旧 guard 代替。恒定水平零速度输入时，新公式必须退化到原公式，原入口字节与原失败证据保持。

### 连续预测检查和不确定性角色

原 `first_root` 的二次式及静止 footprint 顶点公式不能用于一般 observed mean。必须从原连续 mean 的定义，在每个已证明的原 5ms cell 上对所有足的 gap、gap_dot 和两条切向坐标作向外区间包络；interval root isolation 给出所有可能最早零点的时间区间，排除更早接触，再核闭首触窗、closing 和原 `.010m/s` 速度门。跨 cell、零点多重/擦触、足索引切换或包络未闭合均保留拒绝，不能以 201 点采样代替。

新代码不得自行发明未定义的 Source 插值。独立读者必须先确认 Source 已定义的连续 mean 及导数在完整 horizon 上可用；如果只有有限节点，连续检查需先补同一 Source 的原模型连续求值接口及独立恒等验证。这是接口/证明扩展，不可用直线或新 CV reference 静默替换。

2026-10-30 接口核对：当前 `verify_source.py:forecast_nodes` 已明确提供原六轴二次 mean，receipt 的 `world_mean_pva` 顺序是 `(x,y,z,yaw,roll,pitch)`，每行为 value/d1/d2。故连续求值直接用 `a0+a1 tau+a2 tau^2/2`；姿态为 `D=diag(1,-1,-1) Rz(yaw) Rx(roll) Ry(pitch)`，不是节点插值。空间角速度为 `B[e3 yaw_dot+Rz e1 roll_dot+Rz Rx e2 pitch_dot]`，角加速度为此式的时间导数，其中 `B=diag(1,-1,-1)`。新适配须逐201点核 p/v/a、D、omega、alpha 与原packet的一致性（沿用原 `2e-10` 转录预算，仅作模型转录检查），并持有不变四球及完整receipt身份；原loader validator仍负责来源数学准入。interval求值复用父 `joint_strip_offline::Interval` 与其 Machin/Taylor `sine_cosine`，不得换成libm数值采样界。

连续计划的区间求值用同一精确ZOH方程的局部积分形式避免重力/推力抵消造成的依赖膨胀：在cell左端a以向外算术求精确仿射 `p(a),v(a)`，令 `A` 为该cell全部相交原hold的 `g e3-T R0 e3/m` 的分量包络，则对 `s∈[0,b-a]`，`v(a+s)∈v(a)+s A`、`p(a+s)∈p(a)+s v(a)+s² A/2`。积分权重非负，故跨hold边界也成立；没有改变控制、实际步长或ODE。若细分仍未闭合，最多4096个证明区间后明确拒绝，不省略失败记录或以采样替代。根隔离只能在整个父cell的所有可能零点足严格closing、左端全足正gap及右端至少一足负gap的证明下收缩；收缩前父cell的单调证据必须保留。

若潜在零点恰在原5ms cell边界，右端向外区间可能跨零而无法证明负号；此时按原连续mean连入相邻cell直到取得严格右侧负号或原首触窗终点，再作上述隔离。相邻cell的函数和控制保持原值，最终根区间仍必须完整落在原物理窗内；不能将待定端点直接当零点，也不能增加首触窗。

原 Source 四球及 UAV/control/clock/contact-time 误差集合不修改，原 upstream 39/42 和捕获必须继续完整消费它们。上述续控计划仍是与旧策略同级的 `NUMERICAL_NOMINAL_WITNESS`，不能因实际单轨迹通过宣称所有观测不确定性都触地成功。若要求续控本身对完整集合普遍保证，则必须另外做 set-valued 首触时间和速度包含；非零误差下不能同时强迫每个真实对象在一个精确 `T*` 具有 gap=0，需证明整个不变首触窗覆盖。该普遍鲁棒性不是删 guard 的结果，也不能由本次单轨迹证书推出。

### 接触后控制与能量证书的接口

仍用原 `.1N` 预载、零 rate、原 box/slew 和固定结束。每个当次有效预测和实际测量 `R` 产生

`T_pre=(m g n_z+.1)/(n^T R e3)`，要求原安全推力方向和有效域。

此式在原 STATIC 水平域退化为旧式；对变化的预测法向，它仅是新的 mean 驱动预载请求，不是 moving-deck 稳定性定理。触后的实际 omega 完全由原接触 RHS/servo 演化，不用自由飞行模型覆盖，也不使用 Fn 反馈。全程证据记录真实受限 T，而非请求 T。

完整 tail 的实际 `T_min,T_max`、实际零 rate 和原 STATIC 真 plant 可以进入原能量定理；其强凸域、`Ecap`、比较式及全部 quiet 门原样重算。若倾角、命令变化或全程误差使能量 bootstrap 不闭合，应报告真实失败。本设计不增加 PD、调预载、调频率、缩球、换时窗或延长任务。

## 从原初态到尾段的连续包含证明

### 需要证明的精确命题

对原模型、原初态和本次实际采用的完整 ZOH 命令，构造连续 tube `X(t)`，覆盖 `t_origin` 至固定 `Tc+1` 的每一时刻，包含 exact hybrid ODE 解和所有合法事件分支。数值重放记录只用于构造候选中心，不是包含证明的公理。该命题是本次 synthetic 模型和实际命令时间表的连续执行证明，不是模型失配或所有未知观测/反馈扰动下的普遍安全结论。

初值按原已冻结 initial packet 定义。四元数若语义要求单位化，精确归一化映射须向外包络，不能假定四个 binary64 恰好单位范数；不能改写记录的状态。若结论要覆盖原已有 UAV/执行初值集合，`X0` 必须包含完整原集合，不能改成点初值。点初值结论必须在新报告明确标成该实际 synthetic trajectory 的命题，不授予该完整集合的保证。

同理，Source 的观测误差球和全程数值 ODE 误差是不同对象：不得以小的 numerical tube 重新标定 Source 四球。若把连续物理轨迹和 exact-image-time-odometry 联合解释为一个闭环实现，还必须核每个 sensor query 的位置/速度/姿态包含关系与原测量误差合同；固定命令 shadow 证明本身不能默认为另一个反馈轨迹的重执行证明。

### 最小可复现证明策略

1. **触前解析传播。** 对每个实际 ZOH 段使用原刚体恒 rate 方程的闭式传播：`R(t)=R_i Exp([omega]t)`，积分其推力方向得到 p/v；零 rate 用上面的多项式极限，非零 rate 用同一 Rodrigues 积分并对小角做有界余项。全部算术、sin/cos 和归一化向外舍入，原 rate adoption 的重置映射及理想角冲量精确传播。这样避免在整个 5m 自由飞行段重复累加 RK4 的未证明误差。
2. **首触隔离。** 在每个触前 tube 上，对原真 STATIC 甲板全部四足 gap 及 closing 条件作区间根隔离；严格排除较早首触并包围真正最早事件。若多足同时接触或接触时刻与命令边界重合，保留所有合法分支；事件时间区间的漂移进入 postcontact 初态，不把记录的单点事件时间当 exact 值。
3. **触后 validated ODE。** 复用原 13D RHS 的独立数学表达，新增向外区间 Taylor/Picard 验证器。每段固定 actual u，先证 tube 自包含 `X_i+[0,h]F(Y_i,u) subset interior(Y_i)`，再用带严格余项的高阶 endpoint enclosure 得到 `X_(i+1)`；所有步覆盖且连接。RK4 step doubling 的 local ratio 仅作原数值检查，不能替代余项界。步长/阶数/终止规则必须在局部验证前登记，不能对完整任务结果临时搜索。
4. **模式和非光滑边界。** 原 `gap<=0` 激活、`max(0,-k gap-c vn)`、四足 footprint 和 contacted 历史都保留；tube 跨这些边界时分模式包络原 RHS 或隔离事件。接触激活在 closing 速度非零时不能假定 C1，不能跨边界直接用一个未验证 Jacobian。刚体四元数几何与归一化也在 tube 中，不重置实际姿态。
5. **避免不受控膨胀。** 在每个已固定模式内可用 defect 传播或 QR/Lohner 包络减少区间依赖，但其变换、Jacobian/余项和舍入都必须独立验证。允许缩分验证网格，不改变实际 plant 步长/状态/控制；包络失效即 proof FAIL。不能由稳定接触的直觉把误差衰减当作已证明事实。

这是新的数学验证器，不是旧 reader 加几个比较。现有代码没有完成上述严格余项、事件时间或 wrapping 控制；因此本设计不承诺它会在当前资源/期限内闭合，也不以文档代替证明。

### 与现有尾段能量定理复合

### 逐足事件约束的具体保持规则（2026-10-30 局部实现细化）

首次完整旧物理fixture的保守实现已保留失败：首触足1的时间区间为
`[1015.05,1015.0500000000058]`，事件盒丢失了真轨迹上的 `gap_1=0` 约束。
随后一个100us跨模式Picard步把该足约0.175N阻尼力的开/关都当作整步选择，
`omega_x` 宽从约 `1.09e-11` 变为 `9.67e-5`，2ms后超过登记的1e-3停止宽。
这属于包含算法丢失事件关联，不是Source误差或真模型初值不确定性。

最窄细化仍为原计划的逐足根隔离，不改变物理RHS：保存“某足在这个已隔离
事件时刻确有gap=0，且其后已激活”的单侧约束。若候选Picard tube上该足
`gap_dot<0`、footprint严格在内且原 `-k gap-c gap_dot>0`，由积分恒等式
`gap(t)=gap(t_event)+integral gap_dot` 得到该整段 `gap<=0`。此时足端力
必须使用原激活分支；不能再为该已证轨迹引入未激活分支。区间盒可以仍含
正gap，但它只是同一有约束集合的外包盒。若整体tube已严格 `gap<0`，则直接
使用原模式guard；若上述两种充分条件都未成立，拒绝持续激活推断。

对其他尚未接触的足，先验证原当前光滑模式的假想延拓tube与Taylor系数。
该延拓不声称跨事件等于真解；独立核验所有其他模式guard未变，并对所有
可能首个下降穿越的 `gap_j=0` 作区间二分。每个查询点用相同已验证Taylor
系数及全tube严格余项重算。严格排除更早根，时间宽仍不超过1e-11s。
在根区间内用原新接触分支或全部合法分支的Picard tube传播时刻漂移；仅在
一个足确定触发或所有分支均能证实的足上更新单侧激活约束。多足候选不得
静默全部设为已接触。Fn零点、footprint边界、上升脱离或分支歧义若不能由
现有全部模式包络闭合，保留具体失败；不以新阈值、QR或未登记网格消除。

事件桥的固定右端使用缺陷积分恒等式，避免把同一个未知事件时刻独立加减
两次。令旧光滑延拓为 `z(t)`、真事件时刻 `tau in [l,r]`，二者在tau相等，
则 `x(r)=z(r)+integral_tau^r [F_new(x(s))-F_old(z(s))] ds`。已验证的新分支
Picard tube `Y` 与旧延拓tube `Z` 给出严格包含
`z(r)+[0,r-l]*(F_new(Y)-F_old(Z))`。该式保留全部事件时刻与分支；不是把
事件设为r。位置/四元数中共同自由演化项在同一固定右端相消，时间不确定性
通过原13D RHS差完整保留。旧/新RHS及两tube必须随桥段保存、可独立重算。

原fixture第二次验证推进至 `1015.092018841481`，四足均为原ZERO力模式，
足2回弹tube的gap上界为 `5.85020188e-9m`，而四足整tube的未截断法向力
上界分别为 `-0.01419231,-0.00937745,-0.01449885,-0.00968399N`。
此处原公式有精确代数同一性：若 `-k gap-c vn<=0`，无论gap是否激活、
footprint是否在内，原截断法向力与摩擦均恒等于零。因此该ZERO光滑延拓
只需验证未截断力上界非正，不需附加gap负侧条件。此规则不近似零力，
不改原分支或阈值。若ZERO tube可能到达正gap，撤销该足的负侧历史约束；
后续正力不能沿用旧触地记录强制激活，仍须重新隔离下降根。测试必须包含
零力上升跨界正例，以及跨界后错误复用激活约束的拒绝反例。

沿用原规则：固定取完整成功轨迹最后 101 个原 1ms 宏步，不按 quiet 采样挑更好区间。设其开始 `a`、结束 `b=Tc+1`、记录初态 `x_num(a)`，旧显式半径 `r=2e-9`、时间半径 `c=1e-10s`。

新全程证明必须给出 `X(a) subset product_k[x_num,k(a)-r,x_num,k(a)+r]`，且包含原时钟假设的全部 `a`；或者按原规则把半径**增大**到已证明包含 `X(a)` 的值，再对这个更大球重新核原能量式。不能减小原 r/c。通过相同实际命令覆盖、原实际 contacted 历史和全程事件身份，才可将旧条件结论复合成当前实际模型轨迹的连续驻留正证明。

若采用直接覆盖 tail 全区间的 validated tube，也可逐项严格证明原 quiet 门及最短连续长度 `b-a-2c>=.100s`，但这是另一个需独立审计的证明分支，不能在失败后临时改门。报告保留所有完整 tube/事件/能量式的可重算区间、有符号余量及 SHA。

旧能量报告中的 `full_5m_exact_ODE_proven=false`、`observed_initial_ball_proven=false` 保持原义。新报告使用 `full_model_trajectory_enclosure_proven`、`tail_initial_set_included`、`continuous_dwell_pass` 表达本次实际得到的新定理，不通过改旧固定布尔值授资格。特别是 numerical tube 纳入尾球不能把观测估计误差球也宣称纳入该球。

## 可直接完成与必须另行准入的边界

可直接实现：同 case 身份/恢复与 observed 绑定、完整独立物理重放接线、NMPC/捕获证据接线、原物理窗函数复用，以及拒绝跨 case/缺证据/局部证书冒充全程的测试。这些工作不改变控制数学、Source 或物理门。

可以在同一物理模型和不变误差集合下推进、但须先完成本理论与构建审查的数学扩展：上述 observed scalar QP、原连续 mean 求值和全足首触包络、全程 hybrid ODE 包含验证、与原能量定理的集合包含复合。它们属于新公式/验证策略，须明确纳入第四次前置；局部 fixture 可以检验实现，不能授权额外完整任务。

需要重新提出具体方案而不能静默采用：允许非零 rate 的新 controller、把当前节点冻结成静态 reference、对预测做静态化投影/滤波或缩球、改变 target/窗口/预载/quiet、改实际 RHS/积分器/seed、用任意新的执行初值集合替代原集合，或把单轨迹执行保证升级成全观测集合/模型失配保证。本设计均未授权这些替换。

## 独立续控证据的交叉字段约束（2026-10-30 审查补充）

独立矩阵正确并不充分：顶层锁定足、实际首项 hold、矩阵 hold 和连续证据必须指向
同一个控制计划。初次 ACK 独立按当前 `state` 和原连续 mean 在当前时刻计算四足
`n^T(p+R arm-p_d)`，按原严格小于扫描规则选择最小索引；顶层锁足及全部候选/
当前矩阵的 `selected_foot` 必须一致。非 PRELOAD 计划满足
`abs(time+sum(holds)-target)<=1e-10`，`holds[0]==hold`，SOLVE 顶层
`holds==problem.holds`，连续证据的原计划前缀 `holds` 与请求逐值相同。候选亦
具有相同的时长/矩阵/连续前缀绑定，不能用另一个可行计划的证明替代当前命令。

PRELOAD 独立按当前完整 mean 重算
`T=(mass*gravity*n_z+0.1)/(n^T R e3)`；连续计划在原请求结束后追加的每项预载
也在各自起始时刻重算此式，并核到 `Tc+0.900` 的原 hold 划分。该检查增加身份
与原公式的交叉验证，不改变原物理模型、门、QP 或控制请求。

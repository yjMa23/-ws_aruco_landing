# 观测驱动 STATIC 完整功能评价实施计划

**目标：** 在第四次完整任务前补齐独立读者、原 scalar 续控对 observed forecast 的适用性，以及全程连续包含与固定末 101 步能量定理的复合；保持旧失败和全部物理/误差/时间门。

**理论：** [完整功能独立评价设计](../reference/OBSERVED_STATIC_FUNCTIONAL_ACCEPTANCE_DESIGN.md)。本计划截至 2026-10-30 尚未实现；不是任何 gate 的 PASS，也不是启动完整任务的凭据。

**架构：** 直接复用原独立物理公式、约束评价、governor 和能量式。新代码落在现有 `test/contact_observed_static_offline/`，旧母 reader、原静态控制入口、旧证书和旧归档保持。新数学部分须先通过以下局部正反例及独立数学审核，再接本次实际完整轨迹。

**依赖：** 沿用 Python/NumPy、C++17/Eigen、已冻结 OSQP/OsqpEigen 和原构建 manifest；不安装或升级新依赖。validated arithmetic 的具体实现和已安装可用性必须先登记；没有经过独立验证的有向舍入算术时不能开始证明实现。

## 执行保护和审查重点

仅在 `/home` 的本次 run root 下创建 build、TMP 和新证据，不删移动覆盖旧数据。原三次 FAIL 保留；只有一项新增完整任务额度，局部测试不计完整但也不授予完整资格。全部新命令/源码/二进制/配置/返回码/证据 SHA 保存；本计划不运行第四次任务或 strict。strict 原时钟接线另由主任务负责，须在本计划功能前置完成后真实执行。

重点反例：跨 case 正报告拼接、丢帧或 Source receipt 不匹配、命令边界/多足同时首触、含噪预测被归零、将 RK4 重放预算/局部能量证书冒充全程包含。所有原 signed margin、未到达、失败与 proof 不闭合原因均保留。

## 任务一：完整独立 observed reader，可直接实施

文件：新增 `contact_observed_static_offline/evaluate_full_static.py` 及 `test_evaluate_full_static.py`；读取现有 Source/事件/steps/NMPC 导出格式，不改旧母 reader。

接口：`evaluate(case: Path) -> dict`，CLI `--case CASE --output NEW_JSON`，输出独占创建。`case_identity` 包含理论指定的全部有序成员 SHA 和真实恢复身份；各子报告明确绑定该身份。完整成功必须覆盖从原 initial 至 `Tc+1`，未完成前缀保留独立前缀结果。

- [ ] 先写最小失败用例：原 tick131 前缀即使数值重放成功，仍未捕获/首触/驻留；另一 case 的正报告、少一 request/result 或假恢复凭据拒绝。
- [ ] 独立按实际 Source sequence/origin/point 重建 POSTCAPTURE 输入，核 point4 的原 20ms suffix；非零 v/omega、倾角原样保留。核全部 request/result/owner/采用/cache/hold 的一一对应。
- [ ] 复用原独立 13D 公式重放；同旧完整 case 的相同物理数据须重现原事件/守恒/失败结论。observed binding 专用测试不借旧 common_scene。
- [ ] 用 unchanged `sampled_window_accepted` 的零时钟误差规则做物理窗必要检查；有时钟区间时按窗口最坏边界检查，不能扩大原窗。完整 continuous 结果只接任务四的实际证明，缺证据明确拒绝。

验证：`python3 -B -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_observed_static_offline -p 'test_evaluate_full_static.py'`；另执行原 `test_evaluate_static.py`、母 actual/normal/physical reference 的原受影响回归。保存全部退出码。

## 任务二：原 scalar QP 的 observed 坐标扩展，先审公式再编码

文件：新增 `contact_observed_static_offline/observed_normal_slew.hpp/.cpp`、`observed_normal_slew_test.cpp` 和独立 `observed_normal_slew_reference.py`；在本目录 CMake 链接现有依赖。原静态 `normal_slew_mpc.cpp/.hpp` 保持默认入口，不删除 guard。最终 harness 接线由主任务统一，避免并行修改生成器。

接口：observed 请求显式接收整个已验证 forecast/连续 mean 及其身份、当前 measured/IMU、实际 previous、当前 time/Tc/hold 和 POSITION 确认；返回原始 scalar 推力+零 rate 或明确拒绝，完整 evidence 保存逐足投影矩阵、全部16候选、目标/足索引、KKT、真实 governor 计划和有序尾部来源。

- [ ] 先以理论中的一般 `H_j,K_j` 构造独立解析矩阵，测试水平静止严格退化、匀速平移、固定倾斜、非零角速度和足索引切换；对非零输入断言导数中的 `-n^T v_d` 与 `n_dot^T y` 实际存在。
- [ ] 原增量 Hessian、box/slew 和 OSQP 配置保持；原16目标不增删，不因失败换时间。新增逐足行的索引写入 evidence，独立80位 Decimal KKT/可行性/对偶/互补核验，不硬套旧3N行号。
- [ ] 核原 Source 连续 mean 是否有独立可用的求值接口；有限节点不能默认为连续。如果需导出原连续模型，其公式/参数必须逐值绑定原 Source，不另造 reference。
- [ ] 实现逐cell全足 gap/derivative/footprint interval 以及最早根隔离。测试跨cell根、擦触、同时根、root在原窗两端及两端外、sample正但cell内负反例；保存全部拒绝。
- [ ] 测原previous/rate可达性、ACK、年龄/coverage、缺尾部/错来源/预测更新后的尾部身份。触后仍原预载和零 rate，不接 Fn/contacted；对实际T包络独立核原能量式的支持域，不能以 controller 自报成功代替。

验收：新普通 C++ GTest 和独立 Python 数学回归全部通过；复用既有等效隔离构建树完成一次构建，严格使用原冻结配置与必要源码入口，原静态入口及原fixture输出身份不变。此阶段只运行局部 fixture，不运行完整任务。

## 任务三：从原初态传播的 validated hybrid ODE，先审证明策略再编码

文件：新增 `contact_observed_static_offline/continuous_trajectory_reference.py`、`test_continuous_trajectory_reference.py` 和独占 proof 输出；如需 C++ 候选生成器，须另列准确源码/编译选项，不能调用同一实现自证。原 numerical plant 与 Source/verifier 不改。

接口：输入原 initial/完整 actual ZOH schedule/physical/contact/motion 和冻结的验证网格/阶数/终止规则；输出覆盖 `[origin,Tc+1]` 的有向包含 tube、事件时间集合、模式分支及失败原因。纯局部 ±2e-9 不得作为全程假设。

- [ ] 先验证独立 outward arithmetic：exact rational 基本运算、有理平方核 sqrt、sin/cos 余项、归一化与零角极限；边界/溢出/非法数必须拒绝。浮点 `nextafter` 一个最终输出不是整段公式的有向舍入证明。
- [ ] 触前闭式 ZOH 对零/非零 rate 与原RHS导数恒等；长自由飞行、rate adoption、原初态q归一化及命令边界反例覆盖。证明初值采用原点/完整集合中哪一种命题，二者报告不得混同。
- [ ] 首触对原真STATIC四足做 interval root isolation。没有严格早期无根和 closing/事件初态包含时拒绝；多足/边界保留所有分支。验证 root时间误差不能被重置为记录值。
- [ ] 在固定原postcontact RHS模式内构造 Picard tube 自包含及高阶严格余项；跨 gap/Fn/footprint 模式边界须分支或原RHS全包络。用可独立解析的零力、弹簧/阻尼局部子问题和故意低估余项反例验证。
- [ ] 连续连接全部段到固定end，保存未截断的每段初末tube/余项/模式/时长。若区间膨胀，先记录失败；QR/Lohner或其他收紧必须有额外公式和独立测试，不能静默升级/搜索。

验收：解析正例被严格包含；缺模式、丢段、缩半径、改初态/控制/事件时间和余项低估反例全部拒绝。原有限步数值路径落在tube只是必要检查，不能作为证明本身。接触完整fixture用于证明实现回归，不冒充本次未生成的完整 observed 轨迹。

## 任务四：全程包含与原能量尾证书复合

文件：新增 `contact_observed_static_offline/verify_full_dwell.py` 与 `test_verify_full_dwell.py`。原 `energy_dwell_reference.py`、旧候选和旧 false 字段保持。

接口：输入同case完整数学重放、任务三连续proof、固定最后101宏步及实际命令；输出新 `full_model_trajectory_enclosure_proven`、`tail_initial_set_included`、`continuous_dwell_pass`，全部绑定相同case_identity。结论范围明确区分固定实际命令、原执行初值集合和观测集合。

- [ ] 固定尾段时长和原 `Tc+1`，完整proof严格覆盖全部尾段时钟不确定时刻；证明 `X(a)` 落入旧显式球，或只增大球后重算旧定理。
- [ ] 核实际contacted历史、完整原零rate命令覆盖和T包络，独立重建原全部能量/强凸/支持/quiet公式及严格余量。
- [ ] 原强制 false 的局部证书即使qualified，也不能单独通过新全程字段；缺全程/事件分支、跨case、未覆盖时钟、tail球未包含和gap/force/姿态一项违规均拒绝。
- [ ] 只有前述全部实际证据完成，独立完整reader才可计算本次功能通过。同步实际已验证事实至SYSTEM，未完成项留NEXT；根README/包README/OPERATIONS/HANDOFF按实际能力检查，不以本计划文字提升能力。

## 第四次完整任务的准入交付

先交主任务审查：本设计/计划、任务一读者正反例、任务二公式/KKT/连续检查、任务三全程验证器正反例、任务四集合复合正反例，以及原受影响回归/全部SHA。还须由其他工作项完成 tick114/131数值反例和保存的完整Source前缀独立数学验证。

上述局部完成只证明实现具备检查能力；第四次新实际轨迹生成后，仍必须完整封存/恢复并实际执行其全量Source、NMPC、物理及连续证明。若原误差集合导致capture不可行、observed续控不可行或证明不闭合，应保留真实FAIL；不能为了耗尽最后一次额度直接启动，也不能以历史完整case替代本次轨迹。

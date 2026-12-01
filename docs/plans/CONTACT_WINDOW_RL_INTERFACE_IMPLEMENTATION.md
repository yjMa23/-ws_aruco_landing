# 窗口接口与动态接触配对实施计划

> 本机Codex是唯一实现者；ChatGPT负责规划与独立阶段验收。用户已指定执行方式并要求本轮立即执行。
> 执行适用 superpowers:executing-plans 的逐任务验收原则，保留现有本机独立review接续。
 
**目标：** 交付可复现的最小窗口调用入口，尽力取得第一组首触后动态配对；不可用能力须精确暴露。
**结构：** 复用现有窗口与两臂同版TerminalNmpcSolver，用新ROS-free JSON/JSONL CLI持有episode；共用独立plant/评价器，不复制窗口判据或重建NMPC。
**技术：** C++17/GCC11、现有Eigen/nlohmann-json/acados；Python标准库作解析对照与绘图(优先无新依赖)。
**合同：** docs/reference/CONTACT_WINDOW_RL_INTERFACE_CONTRACT.md。
**全局约束：** 用户新指令、原安全/资源/GT/Git边界；完整窗口未有证据不得用终端Tc冒充；所有新算法先精确写明方程再编码。

## 文件职责

- 新增 src/aruco_precision_landing_cpp/test/contact_window_interface_offline/：CMakeLists、CLI、定向contract测试、解析对照/运行配对与绘图脚本、冻结example input/expected output及scenario JSON；保持少量用途清晰文件。
- 新增 docs/guides/CONTACT_WINDOW_RL_INTERFACE_BUILD.md：参数、精确新增续控理论、依赖/命令、版本化示例、能力缺项与跨机复现。
- 新增 docs/reference/CONTACT_WINDOW_RL_INTERFACE_RESULTS.md：只放真实软件/实验结果与失败、表图和证据位置/哈希。
- 同步 docs/plans/NEXT_DEVELOPMENT_PLAN.md 与 docs/reference/SYSTEM_OVERVIEW.md；检查根README、包README与OPERATIONS，仅必要变化。
- 原始新证据 build/contact_window_rl_interface_20261201/，显式manifest；不改旧run或源checkout。
- 原solver、窗口、接触参数、冻结A/B库保持不变。若直接依赖有新发现缺陷，保留复现并交回，不擅自扩allowed_paths。

## 任务一：能被真实调用的接口

- [ ] 阅读同版窗口task/candidate、solver、plant和capture的public接口，形成最短调用链并在build指南写清支持边界/时间语义。
- [ ] 先编写有意义的query幂等、original deadline、真实WAIT演化、过期decision/forecast、非法状态和解析材料点回归。
- [ ] 实作init/query/execute，保留private witness/确认状态；支持范围内COMMIT真正调用原solve与plant，WAIT推进50ms并再观测。未支持分阶段拒绝。
- [ ] 隔离构建并运行定向测试，提供一份input/expected output和库/源码/配置manifest。不能从旧预接触证据推出物理window。
- [ ] 接口可用即写清真实命令及缺项；本机review可直接continue任务二，不需等待下一小时。

## 任务二：第一组动态配对推进到终态

- [ ] 在首次运行前冻结scenario/seed、原状态、同Tc/窗、deadline、落点、plant/接触/驻留判据和A/B定义。
- [ ] 复用原两冻结库；捕获支持不足时按合同在新wrapper内先写精确有界当前测量反馈方程及增益来源，再实作最小动态续控，不用固定命令尾段冒充闭环。
- [ ] 两臂各自独立完整闭环，保留全部失败，预接触后继续到终态。留存事件左态、接触/离面/支撑/连续时长，并清楚标记样本分辨率及预测量。
- [ ] 从原记录生成配对表和时序图，100ms/1s分别标记。缺输入/控制能力则输出确切缺项而非占位结果。
- [ ] 独立复核同案输入/时间/配置与原统计；只做解决具体风险必要的重跑。
- [ ] 真实事实进SYSTEM、剩余工作进NEXT；ChatGPT独立阶段验收后显式清单commit/push/远端读回。Git受阻则保留未交付状态。

## 重点审核

- query重复调用不得代替多tick确认或改plant。
- 原绝对任务deadline与steady求解时限、终端Tc与物理触地窗不得混淆。
- 控制forecast的available_at不得晚于决策；完整波列不穿透给控制。
- 偏置材料速度含omega×r；A/B从相同状态独立推进且失败不跳过另一臂。
- 新捕获使用当时反馈而非记录回放，有限样本驻留不冒称严格连续/真实力。

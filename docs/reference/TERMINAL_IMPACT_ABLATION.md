# Tracking-only 与 Impact/capture-only 终端 OCP 消融

2026-10-12，实现前登记。只限 ROS-free SYNTHETIC_DEVELOPMENT；原 full 模型、冻结基线、门限、生成入口默认输出与全部 FAIL 保持。

## 定义与假设

复用原14D增广状态 z=[COM p/v、FRD→NED四元数、前一实际thrust/rate]、4D u、54D deck/physical/原variant参数。local NED、body FRD、deck-up、秒/米/牛顿/弧度，原0.05s RK4、N20、T=epoch_origin+1、同6个reference_scenario/first request不变。原rigid-body接触运动学、四足几何、平滑J/E/separation不另建模型。GT仅为原显式offline known trajectory与独立评价；不引入真实安全概率。

原stage residual20按[ep3/ev3/phi3/eomega3/effort4/slew4]排列，terminal residual15按[ep3/ev3/phi3/eomega3/J/E/separation]排列；原path39、terminal42索引沿冻结模型。

三个独立生成臂：

| 臂 | stage residual | terminal residual | terminal constraints |
|---|---|---|---|
| FULL | 原20维 | 原15维 | 原42维 |
| TRACKING_ONLY | 原20维 | 12..14置零 | 24..41恒1；0..23原四足几何与gap≤.01保持 |
| IMPACT_CAPTURE_ONLY | 0..11置零，effort/slew保持 | 0..11置零，J/E/separation保持 | 原42维完整capture集合 |

零残差是关闭对应成本及其梯度/Hessian，不是重新调整权重。TRACKING_ONLY关闭normal/tangent、xy/姿态/相对角速与J/E/separation capture硬门，只保留原physical path和terminal接近几何。IMPACT_CAPTURE_ONLY是不使用mean tracking objective的capture/impact目标；capture集合本身仍要求接触位置/姿态/角速，明确承认与tracking变量重叠。阈值/参数/尺度/原权重不改；原两个runtime变体参数保持0。以上是inner OCP消融，不放宽full外层安全门。

原cost为 dt/2 Σ r_kᵀWr_k + 1/2 r_NᵀW_Nr_N；选择对角mask M 后 r'=Mr，cost/导数按同一式构造。tracking-only终端h'=[h0..23,1..1]；其禁用通道Jacobian/Hessian为0。动力学、path39与未禁用通道必须逐值一致。新专属入口只调用原canonical builder后应用mask，原generator文件不改；生成同名terminal_landing符号但三臂必须独立进程与独立目录链接，不能同进程混载。

## 输入输出、失效与门

输入为原config/pinned acados、臂名与全新输出目录；输出独立generated C/共享库/manifest/导数资格，以及新独立六scene实际fixed-T请求/诊断/执行轨迹。inner候选只由本臂actual raw0且原KKT≤1e-7、x0/动态/四元数/控制记忆、path39和本臂terminal约束通过。raw非0不能推断物理不可行，不允许用失败末态作初值/命令。

实际调用者完整复用现有TerminalNmpcSolver curvature guard和TerminalNmpcFullDuration.run，不修改它们。该调用者仍按原full39/42验证后才暴露candidate/执行u0；因消融松约束而full拒绝时无candidate、无新control、无直接plant推进。独立参考可对raw0实际末态赋inner数学验收，单列full外层拒绝，绝不晋升原RejectedCandidate。每步执行原.005s ideal plant、.0025s与解析重放、原数值几何区间/实际path39/terminal42门；失败保持原首失败停止/保存语义。

这是known-synthetic有限接触前OCP对照，不是一般窗口或上游任务对照。原full-duration的1s离线开发门保持，同时完整报告>50ms次数；包内实际solve/diagnostic复制在solve时限，导出/独立评价单列。不声明完整controller50ms、WCET、PX4执行或真实触地成功。

## 验收

先在每臂真实新generated库上检查函数/Jacobian/Hessian与canonical masked表达式、原值/通道mask、独立有限差分及原容差，不调用solver；preflight失败阻塞该臂solve，不迭代搜索参数。通过后六scene真实solve/原full外层实际执行，与原first request字节/SHA一致。独立参考重算inner39/42、raw/KKT/动态、原full gate、实际trace/控制历史/数值区间/状态/失败分类/耗时；不因失败方法没有执行而称已完成物理收益比较。必要结果是可复现数据与准确资格，不预设所有臂能通过安全执行。

源码落点和空目录复现见 [构建说明](../guides/TERMINAL_IMPACT_ABLATION_BUILD.md)。SITL、在线接管、动态接触、正式采集、实机与原真实H0/联合EMPTY保持；无stage/commit/push。

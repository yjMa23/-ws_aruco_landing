# 原请求终端 SQP 的显式全步策略

2026-10-12，实现前登记。只用于授权 ROS-free 合成离线实验；所有历史 FAIL、冻结基线和运行禁令保持。

输入仍为原 TerminalSolveRequest（local NED COM p/v、FRD→NED 四元数、前一实际控制、21 个预测节点、物理参数、epoch/sequence/固定 T），输出仍为原严格 validated candidate 或拒绝。新 bool `use_fixed_step_nominal` 默认 false，只改变实际 SQP globalization。没有外部候选、GT 反馈、额外重试、直接 plant 推进或控制 publisher。

原六失败请求表明主要耗时在 nominal MERIT：四 A-UNC 的 24/27/36/44 步、A-ATT 的 75 步和 A-PRED HEAVE N19 的 100 步均有 alpha≈0.057648 的尾段；原同请求 reservation 已使用实际 validated primal 的 alpha=1，通常只需 2 步。这不证明全步一定收敛，但支持预注册一次原输入策略对照。

现有 SQP 子问题仍使用原 OCP、Hessian、QP、物理模型和约束。把 MERIT 的 `z_next=z+alpha*delta_z` 显式设为 `alpha=1`，不改变代价、约束、100 次上限或任何容差。初值仍沿原 cold（重复前一实际控制并 RK4）或原完整身份许可的 validated history 移位/RK4；失败迭代不进入 history。全步没有全域收敛保证，raw 非 0、NaN/Inf、KKT 或原候选门失败仍清 history。每次调用都显式恢复所选 globalization，默认调用不继承新选项。

仅 nominal 调用接受新 bool；原 lower-bound refinement 策略和 `same_request_history` 许可不变。新策略产生的 raw0 仍须通过原 KKT≤1e-7、动态≤1e-8、四元数、path39/terminal42、收紧下界及完整连续 coverage。外层完整 controller/owner/native/深复制/小记录仍须≤50ms；模块 API 通过不等于该完整门通过。

模块固定当前六失败请求及每组原前序请求/实际反馈，state/previous/sequence/预测/参数逐字节不改。新策略只在目标请求打开；前序原策略保留，重建实际 history。独立 Python 重算原 OCP 变体的 path39/terminal42、RK4、KKT/raw、source/request SHA 和全部下界；原失败结果不重分类。通过后由主共同任务在新独立 RUN 显式打开，保持原 48 输入、执行模型、50ms、固定 T/30s 预算，完整真实采用与独立重放另验。

构建和量化验收见 [构建说明](../guides/CONTACT_NOMINAL_FULL_STEP_BUILD.md)。真实安全概率、WCET、SITL、在线接管、动态接触、正式采集和实机不在本能力验收内。

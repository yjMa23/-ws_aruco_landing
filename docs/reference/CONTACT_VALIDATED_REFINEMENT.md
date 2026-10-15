# 同请求已验证 primal 的显式收紧步长策略

2026-10-12，实现前登记。仅已授权ROS-free known-synthetic；原command-boundary所有阶段/8完整超时/28恢复负样本及冻结基线、模型/库/100迭代/容差/输入不改。

证据：原HEAVE tick285/N8 nominal从实际N9 donor移位后2步raw0；同请求收紧使用该实际验证primal、cold dual，MERIT步长.05764801，100步后res_stat2.9314e−7/raw2，完整76.797ms。失败不是首个nominal不可行，也不以raw2推出物理不可行。

现有solve_with_lower_bounds已有显式FIXED_STEP alpha1，仅same_request_history完整身份/验证primal存在才使用，当前被use_delayed_validated_history接口限定offset1。新增独立默认false use_fixed_step_validated_refinement，仅reserve开启且reservation构建时允许；只传入原同请求收紧调用。原delayed_history策略继续保留，offset0/1不改变history许可，nominal仍原MERIT，失败迭代/history不能复用。模型/Hessian/codegen/库/所有原门不变，不预设FIXED一定收敛。

输入为原request/packet/initial/control-error/预留参数；输出仍原Bound/witness或拒绝，无publisher/新fallback/直接plant。成功必须actual raw0、原KKT/动态/四元数/39/42/完整覆盖与时限全通过；无候选或时限失败清history，禁止把非成功或外部候选晋升。初始nominal未验证时新flag不能触发FIXED；非法未预留/未编译输入提前拒绝。

模块先固定原HEAVE ticks273–285的13份真实request/state/previous control，按原顺序实际求解，策略仅最后N8开关对照；前12步原MERIT保持以再现实际N9 donor。比较导出request与原JSON逐字节/逐值，保存每次actual诊断。新开关必须实测raw/耗时，独立重构candidate动力学原1e−8、source/坐标1e−12、actual/39/42 1e−10。失败/reset后的fresh行为及非法flag拒绝单列，不删原MERIT raw2。

通过模块后，以新的显式test-only CONTACT_COMMON_FIXED_STEP_REFINEMENT=ON在同原48源/初态/物理/执行模型/T1014.65/误差/30s/.05/.005/50ms运行完整共同任务；默认OFF原入口保持。不得只验证冻结N8就宣称完整方案完成，后续N变化/其他消融/恢复失败照实保留。独立重放真实命令/候选/plant/参考/恢复与全部指标；若新的实际控制改变后续反馈，记录因果而不替换原失败输入。

构建及验收在指南§31，新增refinement standalone只链接原window数学/backend，系统Python/Eigen/GTest与原pins。相关窗口/owner/延迟/默认策略回归、原ROLL/HEAVE/六scene/消融/warm/cold/reset/history/NMPC22及安全33纯C++包继续；所有argv/env/exit/log/source/依赖/raw SHA及旧dirty/index/HEAD/PX4保护。真实H0/联合EMPTY，未运行/未解除SITL、在线接管、动态下降/contact、采集或实机；无stage/commit/push。

## 本轮实测

原N8 MERIT继续raw2，新flag仅该同请求收紧实测Bound约5ms，warm/cold/reset/非法输入及原请求identity通过。独立380候选状态最大1.923e-13；新48 full五运动各18实际采用到原T，全组115采用/1,213候选状态/174,517小步通过原独立门。6完整超时及42原native恢复负样本保留，不是最终着陆/实时通过；详见[验证报告](../results/CONTACT_VALIDATED_REFINEMENT_VALIDATION.md)。计时汇总新增拒绝事件按period_time合并，原只计CONTROL_PERIOD汇总保持不改物理数据。

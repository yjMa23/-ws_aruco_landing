# 预测不确定性感知 6DoF 动态着陆窗口与接触点终端 NMPC 开发计划

## 2026-12-01 当前优先：固定截止下的离线动态首触可达性

接口和冻结包的有限软件验收见[独立验收摘要](../reference/CONTACT_WINDOW_RL_INTERFACE_ACCEPTANCE_20261201.md)。两臂同窗、同初态/扰动/contact 模型及绝对截止，均在首触前超时。下一阶段先由封存证据分析正 gap 闭合预算、切向速度、时间基准和控制交接，核对偏置材料点速度/加速度及法向输运；明确因果后才批准有界控制修正，不更换 seed、截止、阈值或冻结基线。RL 仅辅助 COMMIT/WAIT 一个周期，MPC 保留全部可行性、恢复、中止及控制权；物理窗口、预测校准、指定首触脚冲击约束尚未合格。VRX 正式源供给等依赖延期，不作为当前普通离线分析前置，原正式运行禁线保持。真实实验结果须交真实仿真画面，或以封存数据绘制期刊级静态图；无新运动数据不重复绘图。阶段独立验收后须 commit、push 并独立读回远端 SHA，才进入后继。

系统现状和已通过的功能验收见[系统总览](../reference/SYSTEM_OVERVIEW.md)。历史计划中的授权和预算仅适用于原记录。参见[历史计划](NEXT_DEVELOPMENT_PLAN_HISTORY_20261118.md)。

## P0 原观测 STATIC 实时资格

获独立授权后，以第 12 次功能验收对应的冻结版本和已登记个案通过原 strict 准入门，再执行一次实际 strict。启动前核对同版审查、资源、账本、独立评价及封口预算。参见[操作入口](../guides/OPERATIONS.md)。

按原 `50 ms` 控制周期核验 solver P95 ≤ 25 ms、P99 ≤ 40 ms、最大值 ≤ 50 ms。Source、控制 API、整周期和证据记录均须零超时，同时核对安全 fallback。功能结果与实时结果分别记录。参见[独立时序评价](../../src/aruco_precision_landing_cpp/test/contact_observed_static_offline/evaluate_strict.py)。

## P1 安全接触与驻留覆盖

复用 P0 已通过的状态、控制及独立评价链，依次验收静止、水平匀速、升沉、动态滚转/俯仰和组合运动。将合成调试与实际物理 plant 结果逐条绑定输入来源，运动场景同时报告甲板姿态/速度、足端误差、首触冲击/速度、滑移、反弹、驻留及恢复。每级至少 3 seeds smoke，通过后至少 10 seeds promotion。动态滚俯及至少一个组合或刚体场景 nominal 成功率 ≥80%，unsafe contact、false-safe commit、未授权命令、deadline miss 和非有限值均为 0。只推广到验证通过的运动包络。参见[冻结触地安全包络](../reference/TERMINAL_TOUCHDOWN_SAFETY_ENVELOPE.md)。

## P2 预测不确定性感知的 6DoF 动态窗口

让完整 6DoF 估计、各预测量的可信时域和误差覆盖与窗口/候选消费使用同一时基、运动条件及原不确定集。按独立 held-out 报告目标和实测覆盖率、界宽、尾部违规、各量的 trusted horizon、可用机会保留率及失效时承诺/恢复行为。标记未校准量及空时域，实证无系统性覆盖不足、false-safe commit 与 GT 泄漏均为 0。动态 Source 超期、域外或未校准须进入守门和恢复。参见[窗口理论合同](../reference/UNCERTAINTY_AWARE_DYNAMIC_LANDING_WINDOW.md)。

## P3 公平基线、消融与鲁棒性

冻结 Rule-based、Relative MPC、PIRMPC 和 proposed 配置。统一场景、seed、初态与运动相位、感知条件和评价器。主对照目标每组合 20 seeds，窗口/不确定性/接触状态与冲击约束消融和鲁棒性每组合至少 10 seeds。预注册视觉噪声、延时、丢帧、预测偏差、模型扰动和风扰，保留 `SAFETY_GATED` 与全部失败。主表给成功率及 Wilson 95% CI，连续指标给 P95、配对统计及接触/驻留、安全恢复和求解时序。

## P4 PX4/HIL 与目标计算平台

完成终端命令映射及符号、坐标系、body-rate/thrust 单位、实际模式反馈、首命令连续性和独立退出验证，再在获授权的 PX4/HIL 与目标计算平台上资格化。交付至少 30 分钟稳定运行、静止及至少两类动态重复验证、完整 50 ms 资格以及传感、窗口、NMPC、发布链分段延迟、抖动、资源消耗与丢包记录。RL、完整 CFD 和真实海船试验为独立扩展。

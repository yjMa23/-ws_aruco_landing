# 第5次观测驱动STATIC验收执行计划

## 当前实际结果与执行范围（2026-11-09）

第9次实际STATIC已自然结束，原独立评价完成且完整功能FAIL；不是仍在运行。Source全部411观测/234发布数学PASS，359及390已在这次真实闭环中通过，proposed接近PASS。首次ENTRY之后仍无终端命令采用、捕获、首触或驻留；strict未运行，本次目标视频尚未生成。当前已接入构建fail-fast及存储I/O组件，137项受影响Python检查通过；新预测精度数学仍在build目录研究，尚未接入或重新完整运行。详见[SYSTEM当前事实](../reference/SYSTEM_OVERVIEW.md)及[NEXT剩余工作](NEXT_DEVELOPMENT_PLAN.md)。

以下完整保留先前文档及历史快照；其中旧的“当前”、运行中、预算、次数或暂停状态只适用记录当时，不覆盖本节。


> **For agentic workers:** 使用superpowers:executing-plans在当前会话逐项执行；用户已明确批准追加并运行。
**Goal:** 原账本追加且仅追加第5次完整STATIC，功能通过后同版本运行唯一actual-strict并独立封口。
**Architecture:** 复用现有runner、证据读者、固定ELF和控制器；只为获准的第5次增加严格准入分支。保留第4次原合同，不能用新授权重置账本。
**Tech Stack:** 原Python3.10/C++17、固定HPIPM/ACADOS/PX4依赖；无新依赖。
**Spec:** 本聊天2026-11-05的明确批准；现有NEXT和第148帧修复报告。

## Global Constraints

- 原run root、4条FAIL、1e-9、100次换基、50ms来源门、原约5m/30秒初态及种子保持。
- 新预检起最多6小时，持久12GiB、scratch2GiB、磁盘余量2GiB；失败即停，不开第6次。
- 不运行硬件/SITL/Gazebo/Arm/Land/Disarm。

## Review Focus

旧授权冒充第5次、删改账本、把131帧证据冒充149帧、未通过功能便运行strict、换版本后继续strict：均在准入及runner测试中拒绝。

## Task 1: 绑定获准次数与完整证据

Files: 修改contact_observed_static_offline下run_static.py、acceptance_admission.py及对应test_runner.py、test_acceptance_admission.py。
Interfaces: verify_prerequisites(..., attempt=4)、verify_functional_case(..., attempt=4)，仅允许4或5；原调用默认4保持。

- [x] 先增加第5次正例与第6次、错误计数/期限、131帧旧证据、错账本/strict案例反例，保存旧实现RED。
- [x] 最小增补明确第五scope、固定原4行SHA、149观测/38发布/10450问题/7600cell及148数值反例，不改变物理/数值准入。
- [x] 运行runner/admission及相关Python测试GREEN；按现有ROS构建/测试命令验证并单独核三包结果，保留历史RED。
- [x] 独立代码审查后冻结版本，记录新证据与未受影响旧证明的源码身份；实际准入通过才提交/启动。

## Task 2: 执行已批准的完整验收

Files: 原run root新增acceptance_fifth_20261105和diagnostic_5；更新SYSTEM/NEXT及入口文档。
Interfaces: run_static.py --mode diagnostic；仅功能独立通过后同binary/prerequisites运行--mode strict --functional-case diagnostic_5。

- [x] 保存新资源预检和6小时绝对截止；所有记录在原12GiB总cap内。
- [x] 保留并复用已完成149帧独立复核、未变的旧完整连续fixture；不重新运行未受影响数学证明。
- [x] 准入前检查完整依赖、真实测试日志/身份、原账本与独立审查，封存prerequisites。
- [x] 运行第5次并保存原预算内自然失败：tick262、axis2/group3/τ0.16，gap=1.5714773171984775e-9>1e-9；263请求/95发布/262诊断命令、无NMPC，strict未启动。原失败后独立评价已自然完成，诊断complete=true、功能false；总驱动exit1。
- [x] 独立读者自然exit0，最终重核4,543冻结依赖、2,547原始成员及旧4行账本身份；更新SYSTEM/NEXT/入口及结果报告。功能FAIL、strict NOT_RUN、完整研究Goal未完成；按失败停止，不追加第6次或自动修复。

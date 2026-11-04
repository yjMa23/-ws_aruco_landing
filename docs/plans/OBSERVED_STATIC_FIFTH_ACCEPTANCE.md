# 第5次观测驱动STATIC验收执行计划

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
- [ ] 运行第5次、持续监督原预算/容量并保存自然结果；功能失败停止，成功才同版本strict。
- [ ] 独立读者封口，按真实功能/实时结果更新文档和Goal边界，不把局部通过当作完整研究目标。

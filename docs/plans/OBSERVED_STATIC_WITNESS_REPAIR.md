# 观测驱动STATIC见证残差修复执行计划

> **For agentic workers:** 使用superpowers:executing-plans在当前会话执行；用户已明确批准局部复现、必要最小修复和针对性验证。
**Goal:** 复现并修复262帧MIX下界因残差保守量导致的原1e-9失败，保持全部原约束和证书合同。
**Architecture:** 只收紧共享见证器的raw/center逐行残差外包；与原区间取交集，非有限时保留原算法。入池、solver、控制器、门限不变。
**Tech Stack:** 现有C++17、FMA、GTest、nlohmann_json及Python Fraction，无新依赖。
**Spec:** [见证残差理论和构建](../reference/WITNESS_RESIDUAL_CERTIFICATION.md)，本聊天2026-11-06用户明确批准。

## Global Constraints

原run root总12GiB、scratch2GiB、free2GiB；从UTC2026-11-06T10:01:18.568117起最多3小时，截止UTC13:01:18.568117（北京时间21:01:18）。原5条账本和全部FAIL不改判，不启动第6次、strict、SITL/Gazebo/硬件。

## Review Focus

外向残差不能变成普通近似；subnormal不能被当作精确0；新运算非有限不能绕过原失败；单位盒/原行不能遗漏；局部green不能代替完整任务。

## Task 1: 原反例及最小修复

Files: witness.cpp、CMakeLists.txt、witness_endpoint_test.cpp、witness_residual_test.cpp、witness_certificate_probe.cpp、test_witness_certificate.py及fixtures/near_boundary_witness.json（均在contact_square_root_joint_support_offline）；共享primitive_test.cpp保持原样。
Interfaces: WitnessBank.offer(center)、bound(q,raw,deadline)及LowerWitness保持原样。

- [x] 新资源预检，冻结原源码与输入，原单见证逐值复现CPJ的tau/U/L/gap并定位row406。
- [x] 写完整P固定反例测试，原U减新严格L必须≤1e-9；保留旧实现实际RED。
- [x] 按理论文档仅新增内部残差交集计算；保留原点入池和全部门。
- [x] 运行完整primitive测试GREEN；独立精确算术核验全部行和反例边界。

## Task 2: 相关验证与交付

Files: 现有consumer测试/构建，docs/results/OBSERVED_STATIC_WITNESS_REPAIR.md及SYSTEM/NEXT、两README/OPERATIONS。
Interfaces: 原测试入口及独立证据格式，旧历史case只读。

- [x] 运行共享调用者测试、保存见证对照与工作区要求的构建测试；新失败必须报告。
- [x] 在剩余原预算内用diagnostic_5保存的0—262观测做Source-only同序重放及完整独立数学核验；保持失败即停，不推进plant或开启新完整任务。
- [x] 独立代码/数学审查及文档同步，复核原账本、资源与证据身份。
- [x] 本次相关源码/测试/新文档及五份入口文档的本轮段落已准备独立提交；旧dirty内容单独保留，最终提交身份写入同轮evidence/delivery_audit.json。

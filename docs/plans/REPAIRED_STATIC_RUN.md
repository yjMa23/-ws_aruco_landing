# 修复版本完整 STATIC 运行计划

> 执行方式：按 superpowers:executing-plans 在当前会话连续执行。用户已明确要求重跑一次并提供视频。

**Goal:** 原账本追加唯一第6次，实际运行修复后的完整离线闭环并交付真实新轨迹视频。
**Architecture:** 复用现有 runner、控制器、plant、独立读者和视频脚本；只扩展本次次数准入及已批准容量，不改变算法或验收门。
**Tech Stack:** 现有 Python/C++17、固定求解器及 ffmpeg，无新依赖。
**Spec:** 本聊天2026-11-07明确重跑请求、原第6次6小时/16GiB授权、OBSERVED_STATIC_WITNESS_REPAIR.md。

## 约束与审查重点

- 原run root、五条FAIL、种子/约5m初态/30s模型预算、1e-9和物理门保持。
- 本次新预检起6小时、持久16GiB、scratch2GiB、磁盘余量2GiB；第6次失败即停，不追加第7次。
- 第6次绑定263观测/96发布/26400当前问题/19200连续cell和第262帧修复，旧149帧证据不能准入。
- 功能通过后才运行同版本actual-strict；本轮不启动SITL/Gazebo/硬件。
- 未推进plant的Source回放不能当作完整降落；视频如实标明时序假设及失败位置。

## 执行与验证

- [x] 新资源预检、保存原工作区差异和原账本SHA，记录绝对截止。
- [x] 先增加第6次正例、第7次/旧scope/不足前缀/错误账本/strict反例，观察RED；最小修改run_static.py、acceptance_admission.py、storage_budget.py、sensor_source.cpp，GREEN后继续。
- [x] 复用已验数学证据并核身份；隔离构建当前完整ELF，执行受影响Python/C++及三包要求检查，审查后冻结完整依赖。
- [x] 原runner登记并运行diagnostic_6，失败即停止；tick356存储阻塞，独立评价也在identity阶段被同预算门阻塞，功能false，strict NOT_RUN；自然退出记录已保存。
- [x] 从新物理步生成视频，检查四幅关键帧、24.7秒/741帧参数、全段解码及原数据SHA；更新SYSTEM/NEXT与入口说明，交付结果和视频。

本次只复用已确定的执行方案，无新算法或控制设计。用户要求直接运行，代码修改仅使已授权次数和容量在原入口中生效。

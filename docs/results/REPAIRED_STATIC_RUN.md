# 修复版本完整 STATIC 运行与视频

当前结果：第6次在tick356、模型17.80秒因`BLOCKED_STORAGE`自然停止，完整降落未通过。旧第262帧数值故障已越过；本次停止原因是16GiB总证据预算，不能由此判定修复版的完整降落能力。

- 用户请求：使用修复后的版本重跑一次完整闭环，并提供新结果视频。
- 本次新预检：北京时间2026-11-07 00:32:25；绝对截止06:32:25。沿用此前批准的6小时、持久16GiB、scratch2GiB及可用磁盘2GiB余量，失败即停。
- 原run root和五条旧FAIL保留，追加唯一diagnostic_6；不启动第7次、SITL/Gazebo或硬件。
- 当前ELF SHA256：731110d16b5b22e9a2a039075b8a316e1ee7b2077078f29ac07e219fccec9c5d；版本摘要b5a78713cd4608dbc16d03201ea80f2b7c125e543fcf7c71f7c5b8325c5a07a0。
- 完整准入绑定修复后263观测/96发布/26400当前问题/19200连续cell及原1e-9门。控制器、初态、种子、模型30秒及物理门保持。
- 入口变更仅第6次授权及两处16GiB容量；新增边界RED后GREEN、独立审查PASS。
- 当前隔离完整构建通过，67项受影响C++、207项离线Python及三包791项检查通过。初次207项中2项因历史夹具缺失失败，已按原归档SHA恢复唯一缺失JSON，随后207项全部通过，初始日志保留。
- 源证据、完整历史连续证明和控制适用性证明经身份核验复用。本次实际运行北京时间00:40:50—02:50:54，共7804.175秒，早于06:32:25截止。

## 本次实际结果

- 357次Source请求，183次预测发布完成即时独立核验，356条接近阶段native命令实际施加；最后核验tick355，tick356在输出前因存储门失败。终端NMPC计划/命令均0，捕获、首触和驻留均未到达。
- 保存的17,800个1ms物理步中，最终质心离板3.152730871339184m，最小支脚离板2.955280340058915m；这些是本次原始状态记录值，不是完整独立物理评价通过。
- 原runner正常封口：诊断complete=true、功能false、full_goal=false。独立评价进程exit0但在identity阶段因相同存储门返回FAIL，未出具case identity、未执行完整物理/连续驻留评价；actual-strict为NOT_RUN。
- 评价启动时持久证据17,141,101,392B，已无余量容纳32MiB inflight与16MiB封口预留；上限17,179,869,184B。磁盘仍有62,678,552,576B可用，触发的是预设总证据预算，不是磁盘用尽或1e-9数值门。
- 后置校验4,547个冻结依赖全部身份不变；4,582个case文件共5,487,807,011B已保存完整SHA清单。旧五条账本逐字节不变，账本6/6；未启动第7次或自动修复重试。

## 视频与证据

新视频为本次保存状态的示意几何回放，不是Gazebo录屏；模型时间1×、零计算延迟假设。包含起落架高度、观测缺失区间、接触/驻留状态及停止原因。1280×720、H.264、30fps、741帧、24.7秒；四幅关键帧人工检查及全段解码通过。

- [新轨迹视频](../../build/contact_observed_static_20261028/repaired_static_20261107/video/mpc_current_static_replay.mp4)
- [原runner结果](../../build/contact_observed_static_20261028/diagnostic_6/run_summary.json)
- [独立评价结果（存储阻塞）](../../build/contact_observed_static_20261028/diagnostic_6/functional_acceptance.json)
- [视频来源与SHA](../../build/contact_observed_static_20261028/repaired_static_20261107/video/video_provenance.json)
- [后置身份检查](../../build/contact_observed_static_20261028/repaired_static_20261107/final_identity_checks.json)

视频SHA256：468d7b806d635056701c4bbd3a5a836f2d344212af8cb0971897597aee40952c，599,981B。原数值、物理及50ms门保持；本次不赋予实时资格。

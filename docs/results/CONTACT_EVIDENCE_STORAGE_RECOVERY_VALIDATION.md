# 离线证据存储恢复验证

2026-10-16。用户授权清理后回收约12GB可再生成缓存，并完整核SHA迁移一份2.2GB封存档案，原路径可读。迁移后/home可用约9.8GB，根分区恢复可写；后续统计以RUN中的逐命令statvfs值为准。原staged计划、核心源码、冻结baseline和全部FAIL保持，未stage/commit/push。[恢复说明](../guides/CONTACT_EVIDENCE_STORAGE_RECOVERY.md)及[索引](CONTACT_EVIDENCE_STORAGE_RECOVERY_EVIDENCE_INDEX.json)保存完整命令/日志/退出码/SHA和存储映射。

清理后按原clock索引核112档案、1353源码及810编译依赖全部匹配；原GOAL数据库恢复可用并确认ACTIVE。24份约3.5MB小型元数据恢复为持久普通文件，最新23.4秒视频与临时核验记录转存持久目录；pending RAM证据逐完整成员实际恢复核验。旧0字节写入失败及所有历史FAIL保留，不用新成功输出覆盖。

空间恢复后补做当前共享计时修复下的完整原静态/FULL controller：681文件字节同原，39个完整solver/summary除四项指定耗时键外同原；726文件按全部base/delta实际恢复，当前独立读者重新核全15550步/237触后步。主GTest仍exit1，原Tc外接触/反弹/82ms驻留FAIL保持。312周期API及含plant最大29.717856/35.290356ms、0次50ms miss；不含像素等完整上游，不是WCET或未见测试。具体物理/计时证据见[原计时模块报告](CONTACT_EVENT_SPLIT_DWELL_TIMING_VALIDATION.md)。

源码未因本次清理改变，NumPy/PyYAML/Matplotlib声明依赖导入通过。系统日志管理员权限、无关可选casadi探测及只读探查失败单列记录，不新增依赖；未重复无关包测试。原首触窗口/连续驻留、观测完整联接和独立公平实验仍待完成，完整离线未ACHIEVED，GOAL ACTIVE。

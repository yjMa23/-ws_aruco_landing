# 原生森林目录式交付与实际冷恢复

2026-10-19，交付工具编码前。空间不足以同时再复制两套大原始JSONL，采用manifest约束的普通目录bundle。目录是持久数据本体，不是只有路径的清单：源码/文档/输入/元数据/ELF/消费的vendor头和so独立复制并fsync；已经自然终态、冻结SHA的大型raw .xz可普通hardlink进入bundle，记录同inode和SHA。不得链接未来会编辑的源码，不使用符号链接，不依赖RAM或已删除路径。原FAIL与最终PASS分别保留，源代码的旧失败版本及实际ELF都入bundle。

manifest记录每个安全相对路径、字节、mode、SHA及复制/硬链接方式。实际恢复到新空repo时，每个成员都先独立写出、flush/fsync、重读SHA；只对已证相同的闭合raw .xz回收该恢复副本并改成bundle同字节的只读别名，逐文件记录write-before-share。恢复后的源码必须独立inode。这样完整数据可逐成员恢复，不虚称所有大数据同时独占落盘。

恢复根只从bundle读源码/原输入/vendor，空目录CMake构建，38 C++/5 Python、同20前缀完整重放、独立全数学、非时间逐值比较；冷20新输出不共享原数据。完整实际命令/环境/退出码/log另写open-x文件；任务仍在运行时不得重新启动。source freeze、所有FAIL/原结果不得被恢复操作覆盖。

用新目录运行脚本，验证manifest SHA以及全部成员；不要在原open-x RUN重复执行。系统依赖和版本沿CONTACT_NATIVE_FREQUENCY_FOREST_BUILD及JSON/HASH依赖说明。全离线Goal还必须完成真实观测控制、连续执行、未见与公平实验、最终全仓检查；本目录恢复不能替代这些门。

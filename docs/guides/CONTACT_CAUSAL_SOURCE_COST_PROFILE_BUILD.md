# 因果源成本诊断构建

先核对CONTACT_CAUSAL_SOURCE_COST_PROFILE和已关闭前缀的final_prefix_bundle_manifest/restore_audit。用项目已有CMake/C++17/Eigen/GTest/nlohmann_json和固定acados前缀；gprof是本机GNU binutils工具，只用于开发诊断，不成为ROS/控制器依赖。保存实际gprof/CMake/C++版本。

1. 新建独立RUN，保存普通前缀输入/ELF/库快照SHA、诊断脚本变换和运行前协议。复用原run.py记录argv/env/退出码/日志；保持TMPDIR在HOME，防止根分区临时文件耗尽。
2. 对已冻结前缀CMake执行cmake -S原前缀目录 -B新RUN/native -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_FLAGS=-pg -DCMAKE_EXE_LINKER_FLAGS=-pg -DHPIPM_PREFIX=原固定前缀，再cmake --build新RUN/native --target export_capture_probe -j2。完整实际命令、依赖身份和退出码写入RUN，不覆盖原二进制。
3. 复用流式冷比较器，输入相同194帧，比较原前缀raw；只改producer文件名、194计数和cwd=RUN。子进程正常退出后保存gmon.out，分别执行gprof -b -p ELF gmon.out及gprof -b -q ELF gmon.out，保留完整报告和非时间字面等价收据。
4. 根据实际flat/callgraph与既有backend/支持/完整native计时列出占用和未归因范围。真正写出并重读校SHA交付副本，保留所有失败。确认热点后再另写优化理论/构建和实现，不把插桩计时替代完整50ms gate，不生成新cal/test/controller。

原3005数学worker持续原身份；本诊断与其并行时必须记录该背景负载，不能据此做性能优劣统计。根/包README、操作指南、SYSTEM与NEXT在诊断结论明确后同步。当前完整离线目标仍ACTIVE。

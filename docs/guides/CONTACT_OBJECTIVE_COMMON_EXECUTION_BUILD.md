# 三目标共同执行的独立复现

先读[合同](../reference/CONTACT_OBJECTIVE_COMMON_EXECUTION.md)。依赖复用原GCC11/Eigen/GTest/Python NumPy/PyYAML、PX4 native/OSQP1.0.0/OsqpEigen0.11.2、acados v0.4.0及原已资格化三generated库，不升级依赖。三个原configure.process.json来自 `build/contact_observed_execution_20261012`；新完整解析argv写入专属RUN，不依赖未记录手工参数。

```text
cmake -S src/aruco_precision_landing_cpp/test/contact_common_mission_offline -B <新目录> <原该臂全部-D参数> -DCONTACT_COMMON_RECORD_TERMINATION_PERIODS=ON
cmake --build <新目录> --target contact_common_mission_test contact_common_period_recording_test -j2
ctest --test-dir <新目录> -R '^contact_common_mission_test$' --output-on-failure
python3 src/aruco_precision_landing_cpp/test/contact_common_mission_offline/test_common_mission_reference.py --build <新目录> --output <新独立输出> --command-boundary --slew-recovery --general-opportunities --prior-cases <原共同输入目录>
```

full/tracking_only/impact_capture_only各完整48任务，actual计时期间不并行编译/压缩。先核原库/config源码SHA与共同输入，actual输出不存在才运行；每个源600tick/201点原样保留。独立reader不调用tested binary/native/solver，拒绝源时钟/输入/缓存/候选错误；原1e-8候选动力学、1e-10实际/metrics/reference、native5e-5等门不改。完整时限和物理任务失败作为结果保存，禁止以reader退出0称全部任务成功。

保存编译对象/传递依赖与当前source snapshot、three runtime+lib、所有csv/json/jsonl、执行argv/env/退出/log/SHA；比较冻结三个baseline与旧同臂native/step/adoption字节。相关period录制/窗口/solver验证和安全包604的复用必须核源码/对象依赖完全相同；若修复剩余数值逻辑则新执行相关回归和AGENTS要求的独立安全colcon。

空间不足时只从已核SHA的任务归档回收自身输出副本，原FAIL仍在原归档；原输入、源码与档案不得删除。新档案逐文件实际写入/fsync/重读SHA，完整计时汇总、失败分类及SYSTEM/NEXT同步。SITL、在线接管、真实动态接触、正式采集、实机禁令保持，无stage/commit/push。

持久三档案位于 `/var/tmp/contact_objective_common_execution_evidence_20261014/{full,tracking_only,impact_capture_only}.tar.xz`；[实际报告](../results/CONTACT_OBJECTIVE_COMMON_EXECUTION_VALIDATION.md)列出完整SHA、文件数、逻辑大小和剩余FAIL。标准tar含manifest、原build/cases/runtime，无外部成员引用；在新的空目录用标准解包保留全量：

```text
mkdir /absolute/new-full-evidence
tar -xJf /var/tmp/contact_objective_common_execution_evidence_20261014/full.tar.xz -C /absolute/new-full-evidence
```

其他臂同样分别用新目录。解包前核SHA，每臂约2GB空间及目录开销，按manifest逐文件核对；新复现用新build/output参数，不使用解包出的旧CMakeCache绝对路径当新构建。本次实际验收逐文件写入/fsync/读SHA全部通过，没有同时保留全量恢复目录。完整留存方式为标准tar解包，不需要修改源码；源码/解析argv/退出/log/输入/model pins/失败/独立和时间CSV在最终metadata与RUN，实际source快照仅归此次执行，README等随后文档更新另单独记录。

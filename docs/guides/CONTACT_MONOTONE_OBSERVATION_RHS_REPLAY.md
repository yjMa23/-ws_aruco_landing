# 历史观测RHS：复现、版本和数据恢复

仓库=/home/j/ws_aruco_landing，先读[验证](../results/CONTACT_MONOTONE_OBSERVATION_RHS_VALIDATION.md)及[证据索引](../results/CONTACT_MONOTONE_OBSERVATION_RHS_EVIDENCE_INDEX.json)。所有输出排他创建，复跑须新RUN，不覆盖旧成功、失败或协议。未stage/commit/push。

RUN均在build/：contact_rhs_contraction_20261019（算子、回归、缓存复现、资源映射）、contact_rhs_default_20261019（原16080/1680）、contact_rhs_source_20261019（容量FAIL）、contact_rhs_source_complete_20261019（完整生产者）、contact_rhs_source_verified_20261019（修复后全数学及GT）、contact_rhs_delivery_20261019（隔离/冷重放/恢复）。另有contact_derivative_consistency_20261019，仅已合格旧源上的25个数学诊断，不是新运行时源。

每项精确argv/环境/退出码/日志SHA在*.command.json、*.exit.json、*.log。空日志/空脚本exit0不构成通过；empty_auxiliary_script_failures.json明确列出不计入的两项。

完整原raw为240947920B，SHA6adb54d5b986c075b2e8e237f7b58cafc3ae9c6b7fb1caa3a7553b49ff95254a。首容量FAIL raw111892132B，SHA44cb86a57284a6b7b84edd58935780d6bb4c02a22e388da16e7e3c9338b61308。冷重建240977984B，SHAd02fce6bb236fd7fd24b37eedf40a4916bc064c3ff10a147ae1c327d9c0a97d2。它们的路径均在相应RUN，无RAM依赖；bundle可用同设备硬链接保存不可变数据，复制交付时须包含实际内容。

实际调用入口如下；原目录已经有输出，不能直接覆盖重跑：

```sh
cmake --build build/contact_rhs_contraction_20261019/native -j2
ctest --test-dir build/contact_rhs_contraction_20261019/native --output-on-failure
python3 src/aruco_precision_landing_cpp/test/contact_query_slot_offline/verify_rhs_updates.py --run build/contact_rhs_contraction_20261019
python3 src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline/run_stream.py --run build/contact_rhs_source_complete_20261019
python3 src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline/verify_stream.py --run build/contact_rhs_source_verified_20261019 --output build/contact_rhs_source_verified_20261019/independent_report.json
python3 src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline/evaluate_development.py --run build/contact_rhs_source_verified_20261019
```

环境：PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=RUN/tmp。原ELF依赖build/terminal_nmpc_readiness_20260918/deps/acados/lib，隔离ELF用delivery/restored/repo/vendor/acados/lib作为LD_LIBRARY_PATH。依赖仍为C++17/CMake/Eigen/GTest、已有nlohmann_json≥3.10.5、固定HPIPM/BLASFEO和Python NumPy/mpmath；未新增依赖。源码、固定库和输入354成员已分别实际恢复。

隔离构建：以delivery/restored/repo/src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline为-S，新的空构建目录为-B，Release，HPIPM_PREFIX=delivery/restored/repo/vendor/acados。生产者使用冻结的旧读者文件作未执行依赖；实际新数学读者在delivery/independent_reader/repo，不能把当前工作区修改后SHA冒充旧协议。原始生产者ELF另存frozen_original_ELF。

在新目录做全流程重跑时，先从producer快照完成源码冻结和生产者执行，再覆盖independent_reader中的Python依赖、写入本次独立协议并核验；不要先覆盖新读者再用旧producer全文件哈希检查。原20森林的父报告/cases须按外部依赖索引一同恢复。

冷全流使用冻结producer中的replay_cold_stream.py，--base指完整原raw，--frames指完整RUN/inputs/frames.json。新audit目录须有native链接和执行前冻结的cold_protocol.json（新binary SHA、原base/frames SHA、原显式计算时间KEYS）。程序实际执行并逐条比较302318条普通字面量，仅保存计算时间覆盖层；不掩盖物理秒或RHS版本。

恢复调用该冻结脚本的restore(base, overlay, 新目标, expected_sha)，预留cold_xz_bytes+16MiB。当前cold_literal_actual_restore.json对应已经完成的实际写/fsync/重读。冷PASS临时实体可按收据重建，交付核心仍是不可变base、覆盖层、源码/输入及SHA；不要删除唯一输入或历史失败。

最终bundle_manifest.json、bundle_closure_audit.json检查源码/vendor、完整数据及闭合元数据。原始20森林/29数值失败父证明仍按上轮索引单独依赖，不假称已包含。closed_restore_data_dedup_*保存全部旧路径的SHA/权限和硬链接映射；这些数据维持冻结不可变语义。根分区余量波动时，脚本应由文件工具或显式HOME临时目录准备，先确认有效脚本及必要产物，再读取退出码。

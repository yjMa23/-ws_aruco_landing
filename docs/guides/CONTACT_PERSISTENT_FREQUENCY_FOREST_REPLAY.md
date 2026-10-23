# 持续频率森林重放与恢复

工作目录为仓库根。原完整流在`build/contact_persistent_forest_complete_20261019`，容量失败在`build/contact_persistent_forest_20261019`，GT最终评价在`build/contact_persistent_forest_evaluation_20261019`，交付在`build/contact_persistent_forest_delivery_20261019`。原目录全部采用独占输出，历史命令不可直接原地重跑。用证据索引和bundle_manifest逐文件校验SHA/大小/权限后，将bundle恢复到新空目录。该目录为可迁移交付，需整份复制，不能只复制报告。

`bundle/repo`含冻结生产者、独立读者、输入、原始XZ、失败证据和固定vendor。以它为工作根，沿[构建说明](CONTACT_PERSISTENT_FREQUENCY_FOREST_BUILD.md)指定恢复的vendor/acados，新空native目录配置、构建、ctest（预期0/59 C++）；全流运行前须冻结实际消费源和ELF SHA，复制verified_input_receipt与原inputs到新RUN。设置PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=新RUN/tmp、LD_LIBRARY_PATH=恢复vendor/acados/lib。原完整argv/环境在各`*.command.json`，退出/日志在同名exit.json/log。`run_stream.py --run NEW_RUN`预期0/3005帧/20快照，需约160MB原始输出空间及8MiB保留；其native成本不包含整个观测控制系统。

独立核验使用`verify_stream.py --run NEW_RUN --output NEW_RUN/independent_report.json`，其协议需在执行前冻结实际读者及依赖SHA、原输出清单，并提供旧bootstrap合格数据索引；完整数学预期exit0。原始bootstrap证明依赖随bundle保留，不能只取frames。新增`test_verify_stream.py`的4项应通过。GT必须在完整数学后，按评价RUN的evaluation_protocol与canonical_profiles复制至新空RUN，仅原5个development profile；`evaluate_development.py --run NEW_RUN`预期0/6594+8020检查。不得以GT重新调参或当成独立controller测试。

冷流可在隔离构建后使用冻结`replay_cold_stream.py`，实际命令见交付RUN/cold_stream_actual.command.json；它与基流逐字节比较并仅剥离明确列举的计算耗时字段，物理秒量不变。基流+冷覆盖层的恢复方法见[存储合同](../reference/CONTACT_PERSISTENT_FOREST_COLD_REPLAY.md)。调用恢复源中的`restore(base, overlay, target, expected_sha)`即可实际写出冷XZ；现成历史入口为交付RUN/recover_cold_literal.py，原实际执行cold_literal_restore_actual.exit.json为0。该历史脚本记录采用独占文件，新一次应复制入口并修改新收据位置，不能覆盖原收据。恢复大小155341420B/上述SHA，保留基流和cold_timing_literals.xz才能恢复，原成功临时副本已回收。

source_vendor_actual_restore与cold_literal_actual_restore记录实际写入/fsync/重读；bundle及completion清单覆盖后续文档/退出/收据。已登记回收的closed CMake `.o`和自身静态构建缓存可从源码重建；ELF、固定vendor、原始输入、失败和原档未删除。H=0，完整源时限/实际窗口/控制/接触等阶段门仍未通过。

# 完整源耗时账本复现

在仓库根目录使用现有Python3/numpy及冻结literal_codec，不安装依赖、不编译或修改冻结源。新模块test/contact_source_timing_offline，RUN build/contact_source_timing_ledger_20261018；TMPDIR同RUN/tmp，OMP/OPENBLAS线程数1，PYTHONDONTWRITEBYTECODE=1。先读对应reference并运行新单测，再以原完成cohort和index执行timing_ledger.py --parent PARENT --parallel PARALLEL --role calibration|test --output NEW_DIR。两个role输出目录隔离，可并行，原raw-error审计仍继续持有其自身结果；新读者不替代原raw500。

帧账本为xz压缩的原binary64四列，每例/build固定头(role,seed,build,601)及601×4小端浮点；顺序由原index和primary/secondary固定，无任何裁剪。写出记录payload SHA和每例raw chunk SHA。episode_costs.json保留完整成本样本、各archive/receipt/command/log SHA及资源分组。summary.json计算所有明确分组统计，outliers.json保留每个>50ms帧；audit_progress.json只表示账本读者进度，不替代原测试状态。

--verify-only从已生成或实际恢复目录仅读取账本/episode样本，独立重算分组统计与逐chunk SHA，不重新运行模型或读取新观测。先对两个完整cohort实际执行，后把源码及输出封存/实际恢复，再从恢复源码执行verify-only和单测。相关原统计/codec仅在新读者边界需要的case进行，不重复全工作区colcon；所有命令/配置/退出/log/SHA保留。最终同步SYSTEM/NEXT/handoff和结果索引，原protocol184/runtime58/reader9保持不变。

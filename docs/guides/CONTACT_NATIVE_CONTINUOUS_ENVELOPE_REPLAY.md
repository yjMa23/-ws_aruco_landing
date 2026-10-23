# 原生连续包络完整重放

原RUN为`build/contact_native_continuous_20261019`。不要覆盖原RUN或重启原作业。base为original_reference.tar.xz，逐成员SHA/字节/mode见original_manifest.json；metadata为verified_lifecycle.tar.xz，按verified_lifecycle_manifest.json校验后叠加到同一新空根目录。最终completion_receipts.tar.xz再叠加。安全解包仅接受manifest内普通文件，拒绝绝对路径和..，所有成员实际写出/fsync/重读核SHA。原实际恢复见original_actual_restore.json、restored_proofs.json及metadata恢复收据。

归档里的repo是可独立构建ROOT，含完整消费的40父payload和原输入/20输出；父更上游完整证明仍按CONTACT_JOINT_CONTINUOUS_ENVELOPE_REPLAY.md及其父索引，不把本归档当父全部LP证明重算。原/冷身份、命令、环境、退出码和log见各*.command.json/*.exit.json。冷路径叠加为ROOT/build/contact_native_continuous_cold_20261019。

工具链记录toolchain.json：Ubuntu GCC11.4.0、CMake3.22.1、GTest1.11.0-3、Python3.10.12，参考读取器使用NumPy1.21.5/SciPy1.8.0/mpmath1.3.0。新原生算子无新依赖；缺包可按Ubuntu22.04系统源安装g++ cmake libgtest-dev python3-numpy python3-scipy，并在隔离Python环境安装mpmath==1.3.0。若编译器/库版本不同须重新核验，不能复用原耗时。所有构建采用-O2 -fno-fast-math -ffp-contract=off与FE_TONEAREST。

在ROOT创建全新RUN/tmp，设置PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=RUN/tmp、NATIVE_CONTINUOUS_RUN=RUN。复制base原RUN/protocol_before_code.json至RUN。按CONTACT_NATIVE_CONTINUOUS_ENVELOPE_BUILD.md配置/构建/CTest，再运行make_inputs.py与verify_transfer.py。先以原implementation_freeze的源码SHA逐个核ROOT内容，然后记录新构建export的binary_sha256，写RUN/implementation_freeze.json（保留原freeze作为来源，不能覆盖原）。执行run_export.py，冻结inputs/fixtures.json、fixtures.txt、native_raw.jsonl.xz、verified_input_receipt.json、native_wrapper.json的SHA至RUN/output_freeze.json，再执行verify_native_continuous.py与unittest discover -s该模块 -p test_native_continuous_reader.py。期望6 C++/5 Python、20/4000/72000数学通过，退出均0，原/冷非时间记录一致。

完整实际冷脚本为原RUN/archive_replay.py，仅作步骤参考，不能在原目录再次执行open-x归档。父uncertainty参考有独占--output门；相关回归必须使用新路径，不能直接覆盖其CTest原输出。

计时使用完整200区间，不隐藏首次权重构造；complete_timing_samples.csv保存所有原/冷query字段、wrapper和已完成job wall，complete_timing_summary.json给出各范围统计。外层监督archive/finalizer耗时在实际退出收据，不重复解释为实时周期。源更新/名义节点/像素/窗口/NMPC/采用/plant不在此验收范围。

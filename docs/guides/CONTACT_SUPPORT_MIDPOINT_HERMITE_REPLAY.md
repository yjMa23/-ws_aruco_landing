# 支持居中Hermite参考：复现及恢复

仓库=/home/j/ws_aruco_landing。先读[验证](../results/CONTACT_SUPPORT_MIDPOINT_HERMITE_VALIDATION.md)与[索引](../results/CONTACT_SUPPORT_MIDPOINT_HERMITE_EVIDENCE_INDEX.json)。RUN输出使用排他创建；再次执行须建新RUN，不覆盖旧成功、失败或冻结协议。默认分支无需stage/commit/push。

实际RUN：contact_hermite_reference_20261019（120曲线核/旧Envelope回归）、contact_hermite_snapshot_20261019（20快照producer和首次读者FAIL）、contact_hermite_snapshot_verified_20261019（修复后独立数学/GT）、contact_hermite_source_20261019（完整3005）、contact_hermite_delivery_20261019（隔离重建/冷重放/真实恢复）。均在build/。每项命令、环境、退出码、日志SHA在*.command.json/*.exit.json/*.log，不把工具截断或空退出文件当完成。

完整源raw物理路径=/var/tmp/contact_hermite_source_raw_20261019/native_raw.jsonl.xz，107923652B，SHA1625aa6fb4bde6724e4071f1f573579bf4f8f793ef38a7a36b21f0cce4e2f443。delivery的bundle/restored/native实际位于/var/tmp/contact_hermite_delivery_20261019；复制交付数据时必须解引用这些路径。冷实际恢复数据cold_actual_restored.jsonl.xz为107927296B，SHAfaeb8c5dac70f5b6e3a7924246ecae34cec003e3f080b731e13b0426ce51ce68。核/快照raw各有wrapper记录真实路径和SHA。

原实际调用入口如下，精确argv及完整环境以对应收据为准：

```sh
cmake --build build/contact_hermite_source_20261019/native -j2
ctest --test-dir build/contact_hermite_source_20261019/native --output-on-failure
python3 src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline/run_stream.py --run build/contact_hermite_source_20261019 --raw-output /var/tmp/contact_hermite_source_raw_20261019/native_raw.jsonl.xz
python3 src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline/verify_stream.py --run build/contact_hermite_source_20261019 --output build/contact_hermite_source_20261019/independent_report.json
python3 src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline/evaluate_development.py --run build/contact_hermite_source_20261019
```

PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1；TMPDIR=RUN/tmp；原native运行LD_LIBRARY_PATH=/home/j/ws_aruco_landing/build/terminal_nmpc_readiness_20260918/deps/acados/lib，隔离构建用restored/repo/vendor/acados/lib。旧kernel执行时读者版本在其frozen_reader/repo，新仿射读取修复没有追改旧协议SHA。

可从交付的restored/repo重新配置CMake；源码入口src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline，Release，HPIPM_PREFIX=restored/repo/vendor/acados。系统依赖仍是C++17、CMake、Eigen/GTest、Python NumPy/mpmath，无新依赖。配置目标目录必须先存在。实际配置与构建收据、73项测试清单保留。

快速复核完整冷生产者：在仓库build/新建audit目录，native链接到新隔离构建目录，复制delivery/cold_protocol.json并在执行前写入本次新binary SHA；base/frames保持交付文件SHA。调用冻结restored/repo/.../replay_cold_stream.py，参数--run=新audit、--base=bundle/repo/build/contact_hermite_source_20261019/native_raw.jsonl.xz、--frames=同目录inputs/frames.json。此程序实际逐条比较全部非计算时间字面量，保存新的时钟覆盖层、原始耗时样本与冷XZ SHA；不得屏蔽物理H_s或duration。它不执行controller。

真实恢复可调用同一冻结脚本的restore(base, overlay, 新目标, expected_sha)；至少预留cold_xz_bytes+16MiB，程序写出、fsync并重新读取SHA。当前cold_literal_actual_restore.json对应已经完成的实际恢复，不是仅推测可恢复。冷数学与GT复用仅在完整base通过且41782条相同之后成立。

最终bundle_manifest.json与bundle_closure_audit.json索引本轮源码/vendor/输入、完整raw及全部核/快照/全流/失败元数据；旧森林完整20/原29数值失败的父证明仍按原始基索引单独交付，不声称包含于本包。封存后不要原地改bundle文件。空间回收只移除了列SHA的闭合CMake对象/静态构建缓存，ELF、shared/vendor、输入和历史raw/FAIL均保留。

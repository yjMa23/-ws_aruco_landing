# 有界重优化混合支持算子重放

先读理论CONTACT_REOPTIMIZED_HALFSPACE_SUPPORT、NUMERICAL_BOUNDARY、PRICING、BACKEND_FALLBACK及BUILD。新源在test/contact_reoptimized_support_offline；最终RUN为build/contact_support_hybrid_20261019，原两个失败分别为contact_reoptimized_support_20261019与contact_reoptimized_pricing_20261019。旧失败源码/binary位于各自first_row_failure_source/maximum_violation_failure_source，不能用当前最新源码冒充历史版本。原首次CMake imported target exit1、根因用例exit1均原样保留。

original_manifest.json给出345个普通成员与mode；先核original_reference.tar.xz SHA，再安全逐成员解到新空目录并核SHA/mode。物理archive在/var/tmp/contact_support_hybrid_archives_20261019，raw在/var/tmp/contact_support_hybrid_raw_20261019，原实际恢复在/var/tmp/contact_support_hybrid_restore_20261019；RUN中的链接均完整保留。交付打包按索引解析所有外置文件。base literal包含本模块raw/固定backend和两失败数据，冷重放从base自身开始，不使用原外置raw或缓存。

依赖现有GCC11.4/CMake3.22/C++17、Eigen3/GTest1.11、Python3.10/NumPy1.21与pinned HPIPM/BLASFEO（完整头/库已入base）；不新装库。设HPIPM_PREFIX=恢复ROOT/repo/build/terminal_nmpc_readiness_20260918/deps/acados，LD_LIBRARY_PATH显式为其lib，PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、PYTHONPATH=''、TMPDIR=新RUN/tmp。在恢复repo中：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_reoptimized_support_offline -B "$RUN/native" -DHPIPM_PREFIX="$HPIPM_PREFIX"
cmake --build "$RUN/native" --target reoptimized_support_test cached_basis_test native_support_test export_reoptimized -j1
ctest --test-dir "$RUN/native" --output-on-failure
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_reoptimized_support_offline -p 'test_*.py'
```

复制原fixtures.json.xz/fixtures.txt.xz/reference_values.json.xz/verified_input_receipt.json/implementation_freeze.json至新RUN。按archive_replay.py为新binary/输入/source创建benchmark_protocol_before_execution与independent_protocol_before_execution，不能覆盖原RUN/open-x数据。然后：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_reoptimized_support_offline/run_export.py --run "$RUN" --binary "$RUN/native/export_reoptimized"
python3 src/aruco_precision_landing_cpp/test/contact_reoptimized_support_offline/verify_reoptimized.py --run "$RUN" --output "$RUN/independent_report.json"
```

完整可执行复制/冻结/命令和比较均在RUN/archive_replay.py；恢复配置/编译/22 C++/4独立/全cold和数学均实际exit0。预期16120行（40prepare+16080query）、965完整dual、质量门true，NUMERICAL标签965依然存在但最终界取有效证书。原/冷计时不同，按脚本递归排除*_s后比较全部数值；非时间report及quality_samples.csv相同。不得把7/40矩阵批计算超50ms改称完整源通过。

verified_lifecycle.tar.xz按manifest叠加冷raw/费用/新文档，completion_receipts最后叠加。每档案均有逐文件实际写出/fsync/重读凭证，非只列tar或核外层SHA。参考1680值的原full dual来源仍为已交付cached_basis模块；若要重新抽取须按其索引另恢复父artifact，不把本紧凑引用说成重新证明父记录。当前H0，完整offline Goal继续；不启动SITL/在线接管/实机或stage/commit/push。

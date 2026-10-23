# 缓存基有限审计重放

原RUN build/contact_cached_basis_20261019禁止覆盖。先读理论/BUILD/存储修订及VALIDATION；依赖C++17/Eigen3/GTest和已pinned HPIPM/BLASFEO。original_manifest.json给出original_reference.tar.xz所有264普通成员SHA和mode；将其逐成员安全解到新空目录、实际核SHA/mode。原实际恢复在restored链接指向/var/tmp/contact_cached_basis_restore_20261019。原未完成dense reference部分literal不在该小bundle内，保留原路径链接和/var/tmp/contact_cached_basis_storage_20261019/failed_dense_native_raw.jsonl.xz，SHA=1afb58f25fdffd08299f8227df9151f69bde980c4b964ad0f18f7f38dbae543a；交付打包须同时带此外部文件，不能只复制HOME。该部分xz可能不完整，不消费为数值证据。

在新ROOT/repo内，HPIPM_PREFIX取恢复后的build/terminal_nmpc_readiness_20260918/deps/acados，LD_LIBRARY_PATH显式为其lib；PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=OPENBLAS_NUM_THREADS=1、PYTHONPATH=''、TMPDIR为新RUN/tmp。按archive_replay.py完整可执行命令，用新RUN（非原输出）：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_cached_basis_offline -B "$RUN/native" -DHPIPM_PREFIX="$HPIPM_PREFIX"
cmake --build "$RUN/native" --target cached_basis_test native_support_test export_cached -j1
ctest --test-dir "$RUN/native" --output-on-failure
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_cached_basis_offline -p 'test_*.py'
```

复制原fixtures.json.xz/fixtures.txt.xz及protocol_before_code/sparse_implementation_freeze至新RUN；按archive_replay.py为新binary/输入/source创建新的sparse_benchmark和sparse_independent冻结。不要修改旧失败协议充新PASS。然后：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_cached_basis_offline/run_export.py --run "$RUN" --binary "$RUN/native/export_cached"
python3 src/aruco_precision_landing_cpp/test/contact_cached_basis_offline/verify_cached.py --run "$RUN" --output "$RUN/independent_report.json"
```

预期7新C++、7父C++、5读者，16120 journal行/16080稀疏+1680对照证书；全部正常命令exit0。支持紧致性128条>1mm及最差73.761995m失败必须重现，不能声称完整源通过。正常原/冷日志包含不同实际计时，非时间值逐条相同；raw不是直接字节相同。源码/实际输入/原始完整duals均在literal，后续verified_lifecycle叠加冷raw/费用/新文档，completion_receipts最后叠加；每个manifest逐项核SHA，实际恢复凭证独立保留。完整argv/cwd/env和退出/log在原RUN，fault probe预期native -15、wrapper断言，但验证器exit0；禁止把旧存储exit1或构建exit2改写为通过。

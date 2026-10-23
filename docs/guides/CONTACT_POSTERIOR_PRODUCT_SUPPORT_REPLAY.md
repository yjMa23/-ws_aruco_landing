# 后验乘积源复现与数据恢复

先读CONTACT_POSTERIOR_PRODUCT_SUPPORT_VALIDATION及EVIDENCE_INDEX。当前原3005全数学/GT均已终态0，不重启原PID885020或handle69309。源仍FAIL/H0，105ms只限额外前缀的理想几何。

## 隔离构建与原流冷重放

在项目根执行；fresh_product_replay是新的输出目录，不能覆盖已有RUN。系统CMake/GCC、Eigen/GTest、nlohmann_json及Python依赖版本/安装前提沿CONTACT_NATIVE_HALFSPACE_RUNTIME_ENV、CONTACT_NATIVE_FOREST_JSON_DEPENDENCY和原构建文档，实际版本/源码/vendor SHA另存索引。HPIPM/BLASFEO使用交付副本，避免依赖原生成目录。

```bash
cmake -S build/contact_product_delivery_20261019/bundle/repo/src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline \
  -B build/fresh_product_replay/native -DCMAKE_BUILD_TYPE=Release \
  -DHPIPM_PREFIX="$PWD/build/contact_product_delivery_20261019/bundle/repo/vendor/acados"
cmake --build build/fresh_product_replay/native -j2
env LD_LIBRARY_PATH="$PWD/build/contact_product_delivery_20261019/bundle/repo/vendor/acados/lib" \
  ctest --test-dir build/fresh_product_replay/native --output-on-failure
env PYTHONDONTWRITEBYTECODE=1 python3 build/contact_product_delivery_20261019/prepare_replay_protocol.py \
  --run build/fresh_product_replay
env PYTHONDONTWRITEBYTECODE=1 OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 \
  LD_LIBRARY_PATH="$PWD/build/contact_product_delivery_20261019/bundle/repo/vendor/acados/lib" \
  python3 build/contact_product_delivery_20261019/bundle/repo/src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline/replay_cold_stream.py \
  --run build/fresh_product_replay \
  --base build/contact_product_support_20261019/native_raw.jsonl.xz \
  --frames build/contact_product_support_20261019/inputs/frames.json
```

预期83用例、3005帧和386263条非计算时间字面记录相同，保存新的timing_samples及cold_timing_literals。源码/物理字段、H_s/实际时钟不可屏蔽，不能把冷计时作为完整性能实验。实际按此vendor路线构建的RUN为contact_product_portable_20261019；以其真实退出码/冷报告为准。

## 数学与GT

原full_math_actual、GT3005_after_math_actual分别2964.757s及50.249s/0。复验须将已封存RUN元数据和source/reader恢复到一个新项目根，保持其相对路径及父contact_native_forest_equilibrated数学/cases，选择新的progress/output路径；旧文件采用exclusive创建，不能在原RUN上覆盖。独立verify_stream会先查output_freeze及reader协议；不要直接跳过哈希检查。GT只可在新数学明确pass_math后执行，使用冻结evaluation_inputs/protocol，不能从GT结果回调调参。

194前缀只新增193证明与EOF断言，实际变换脚本、普通source/库快照和两个快照见其final_prefix_bundle_manifest。原20案例/29数值失败的父资格、旧RHS-only、旧误差球及全部FAIL由本索引继续指向，不能用本结果覆盖。

## 数据恢复

先逐成员校bundle_manifest的SHA/mode；metadata_actual_restored是实际写出/fsync/重读的元数据副本，不是完整数据源。大raw已通过closed_raw_actual_restore_audit逐份实际恢复；原raw在bundle中可复用关闭硬链接，但恢复验证不以链接代替写出。cold用原base+对应cold_timing_literals，通过既有replay_cold_stream.restore函数向不存在的新目标实际重建，再核cold_stream_report的cold_xz_sha256/bytes。不要向原已回收PASS临时路径盲目重跑会写exclusive receipt的旧单次helper。

只可在实际恢复并核对收据后回收自身成功临时重复副本；原始输入/失败结果/字节、冻结baseline、六份dirty不删除。全仓最终build/test、真实接触和完整Goal均未在本模块完成。

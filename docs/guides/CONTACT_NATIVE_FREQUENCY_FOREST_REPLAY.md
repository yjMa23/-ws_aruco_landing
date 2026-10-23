# 完整原生森林复现

先读[构建](CONTACT_NATIVE_FREQUENCY_FOREST_BUILD.md)、[JSON依赖](CONTACT_NATIVE_FOREST_JSON_DEPENDENCY.md)、[SHA依赖](CONTACT_NATIVE_FOREST_HASH_DEPENDENCY.md)和[目录恢复合同](CONTACT_NATIVE_FOREST_DIRECTORY_DELIVERY.md)。原/最终/连续RUN和delivery不可覆盖或重启；运行中的作业以*.command.json、*.exit.json和实际进程为准，空exit文件不表示成功。

持久目录为`build/contact_native_forest_delivery_20261019/bundle`，同时带走directory_manifest.json、directory_actual_restore.json、continuous_supplement_manifest.json和continuous_supplement_actual_restore.json。bundle内均普通文件，hardlink本身包含原始数据，不依赖符号链接目标。所有成员按manifest校验相对路径/字节/mode/SHA，拒绝绝对路径和..；逐成员写入新空恢复根，flush/fsync后重读SHA。大raw可在独立写验后只读共享，不能只列文件或只信清单。实际实现和回执见delivery/build_bundle.py、continuous_after_cold.py及日志。恢复源必须独立inode，不能链接今后会修改的工作树。

在恢复的ROOT中，使用新RUN，设置PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1、TMPDIR=RUN/tmp。vendor/acados含实际消费头/so；GCC11.4/CMake3.22/GTest1.11/Eigen3.4/nlohmann-json3.10.5/OpenSSL3.0.2、Python3.10/NumPy1.21.5/SciPy1.8/mpmath1.3.0按固定构建说明准备。

```bash
python3 src/aruco_precision_landing_cpp/test/contact_native_forest_offline/cold_replay.py \
  --root "$ROOT" \
  --reference-run "$ROOT/build/contact_native_forest_equilibrated_20261019" \
  --run "$ROOT/build/new_forest_replay"
```

该入口从冻结输入/源码校SHA，空目录CMake构建、38 C++/7 Python、原20完整树和全80位/Fraction证明，再逐非时间原始字段对比；每个命令和真实退出/log单独保存。全部原证明耗时约19min，工具超时不能据此重启。原16080/3005回归收据在最终RUN，旧数值版本在原RUN/frozen_original_source及original_export_forest，不能用新版本替换旧FAIL。

连续核验的精确复制/冻结/调用顺序见delivery/continuous_after_cold.py：先等待同一冷森林restored_proofs.json，再compose_continuous.py传递全20、复用joint_continuous/run_development.py、verify_continuous.py，完整数学PASS才evaluate_development.py。原continuous RUN含独立protocol/output SHA及原profiles，不能生成新cal/test来代替重放。最后原/冷20compact/payload和GT报告/errors须逐字节同一。

计时原字段/范围见最终RUN/complete_timing_*和验证报告。source快照秒级FAIL保留，理想几何区间不构成实际可达窗口、控制或接触证据。最终metadata/收据补充清单若尚未完成，按当前索引明确pending，不推断为通过。

成功冷raw现按cold_timing_overlay_manifest.json存为persistent base+无损token覆盖层；要读取原cold/cases，先物化到空目录（需约177MB）：

```bash
python3 src/aruco_precision_landing_cpp/test/contact_native_forest_offline/restore_cold_cases.py \
  --delivery build/contact_native_forest_delivery_20261019 \
  --output-dir "$NEW_COLD_CASES"
```

该入口逐base/overlay SHA及最终原XZ SHA核验，已存在文件必须原SHA同一。manifest与bundle缺一不可。20个原冷压缩文件已全部实际完整写验才采用此映射，不是去掉时间字段后声称相同。冷输出freeze保持原字节身份；新空重放仍重新计算全部源/数学，不消费旧cold raw作为输入。

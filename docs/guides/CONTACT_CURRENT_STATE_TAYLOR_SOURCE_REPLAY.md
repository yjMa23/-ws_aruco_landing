# 当前状态Taylor源完整复现

本源的原3005 development数学、后置GT、默认及新模式字面冷重放均已通过，但实际源耗时和静态候选可采用性失败，始终H0。不得据此启动SITL、在线接管、实机或新cal/test/controller。详见CONTACT_CURRENT_STATE_TAYLOR_SOURCE_VALIDATION及EVIDENCE_INDEX。

完整交付在 `build/contact_current_state_delivery_20261019/bundle/repo`。source_bundle_manifest.json逐成员列SHA/权限；source_bundle_closure.json区分真正写出/fsync/重读的代码/metadata与共享的大raw。大raw均有另外的真实恢复凭证，链接只用于避免重复占用，不代替实际恢复。编译前和读取原始流前均应核SHA，不能假定缺失/变更文件可用。

依赖沿CONTACT_NATIVE_HALFSPACE_RUNTIME_ENV、CONTACT_NATIVE_HALFSPACE_SUPPORT_BUILD及原已冻结工具链。实际为GCC11.4、CMake3.22.1、Eigen3.4、GTest1.11、nlohmann_json3.10.5、OpenSSL3.0.2；交付vendor/acados含匹配的HPIPM/BLASFEO头/库，不能换成全局其它库。系统C++/crypto等依赖由系统提供，ldd_actual记录实际边界。标准C++17、Release、禁fast-math、禁FMA合并和nearest/渐进下溢假设保持。

设REPO为交付repo的绝对路径，BUILD为一个新的目录：

```bash
cmake -S "$REPO/src/aruco_precision_landing_cpp/test/contact_persistent_forest_offline" -B "$BUILD" -DCMAKE_BUILD_TYPE=Release -DHPIPM_PREFIX="$REPO/vendor/acados"
cmake --build "$BUILD" -j 2
LD_LIBRARY_PATH="$REPO/vendor/acados/lib" ctest --test-dir "$BUILD" --output-on-failure
```

为新输出目录准备同一原始输入和严格字面回归（RUN须是REPO/build下不存在的直接子目录）：

```bash
python3 "$REPO/tools/prepare_source_replay.py" --run "$RUN" --mode current --binary "$BUILD/export_persistent_stream"
LD_LIBRARY_PATH="$REPO/vendor/acados/lib" python3 "$RUN/run.py" cold_actual python3 "$RUN/cold_runner.py" --run "$RUN" --base "$REPO/build/contact_current_state_source_20261019/native_raw.jsonl.xz" --frames "$RUN/inputs/frames.json"
python3 "$RUN/run.py" actual_restore python3 "$RUN/restore_cold_actual.py"
```

mode=default时改用原后验乘积base `build/contact_product_support_20261019/native_raw.jsonl.xz`，原默认字段应仍逐条同一。只屏蔽cold_protocol中的原计算时间白名单；物理时钟、H_s、参考、支持、RHS版本、证书和失败必须保留。--binary省略时使用交付原ELF进行重放；提供新构建ELF时记录其新SHA，任何非计算时间差异必须留档，不调容差。

真实冷流以原始base+逐条原样时间token表示，cold_stream_report记录完整压缩流SHA和bytes；actual_restore必须真正写出/fsync/重读，不能仅在内存算digest。只有通过后的新重复副本可回收；原base/overlay、输入和全部FAIL保留。上述重放全部保持development数据身份，不是新的独立测试。

完整独立数学的入口为verify_stream.py --run原交付RUN --output新文件；输出和independent_progress使用排他创建，重新运行须复制到新RUN并排除新副本中的旧生成结果，保留原目录。code/protocol绑定196个原源码依赖，父bootstrap证明位于交付build/contact_native_forest_equilibrated_20261019。GT只在完整数学通过后用已冻结evaluation_protocol和evaluate_development.py运行，也须新输出目录，不覆盖旧证据。

原source_actual为253.520s，完整数学2972.527s、GT49.082s；这些是已完成运行记录，不是预计耗时。当前ready非初始化仍106.973ms均值、1294/2184次超过50ms，静态193的110ms理想段计入363.566ms source后剩余0。没有完整观测/执行误差、实际控制/接触驻留、未见controller、全上游50ms或公平接触矩阵验收，最终全仓构建/测试仍属完整Goal待办。

# 延迟行族与无损权重现场事务构建

编码前先读[理论](../reference/CONTACT_DEFERRED_SUPPORT_TRANSACTION.md)。依赖/版本/安装沿[就地稀疏构建](CONTACT_PURIFIED_SUPPORT_TRANSACTION_BUILD.md)和原native/physical BUILD，无新增第三方依赖；原pinned HPIPM/BLASFEO、C++17、Eigen/GTest/nlohmann、Python Fraction/NumPy/mpmath保持。

最小共享范围：Frame.solve默认eager、显式deferred；Writer默认dense、显式无损sparse_f64_v1；physical.solve显式组合执行模式及默认空读者记录展开，旧调用者行为保持。新test/contact_deferred_support_offline复用现有实际provider和完整物理probe/读者，不改Backend/solver/控制器。没有线程/模型/噪声/物理门或日志字段丢弃。

RUN=build/contact_deferred_support_20261025 → /var/tmp/aruco_deferred_support_20261025/retained_evidence/run_index，CACHE=/var/tmp/aruco_deferred_support_20261025，所有大文件外置保留，不清理旧证据。

```bash
CACHE=/var/tmp/aruco_deferred_support_20261025
HPIPM_PREFIX=$PWD/build/contact_current_state_source_20261019/frozen_source/repo/vendor/acados
export LD_LIBRARY_PATH=$HPIPM_PREFIX/lib:${LD_LIBRARY_PATH:-}
export OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 PYTHONDONTWRITEBYTECODE=1
cmake -S src/aruco_precision_landing_cpp/test/contact_deferred_support_offline -B "$CACHE/development" -DHPIPM_PREFIX="$HPIPM_PREFIX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
cmake --build "$CACHE/development" -j2
ctest --test-dir "$CACHE/development" --output-on-failure
```

先GTest调度反例/全证书/旧eager/失效门与无损编码边界，Python展开/来源/全部合成/异常/因果时钟，原raw只读重编码往返而非重跑数值事务。复制全部contact源码/小fixture到CACHE/isolated/source，空build按同命令构建/验收；显式新worker/codec跑全部旧模块、共享默认旧raw同SHA和全仓三包791零跳过。理论、源码、库/ELF/flags/link、原同输入/保护身份及全部前置结果冻结后才唯一新24/1100/550必要实际试验。读者在新格式验收/无损展开后用原Fraction/80位数学完整独立重核；所有实际成本/失败/超时保留，不只报内核。

门是原完整core25ms/外450ms、同参考/物理5mm/.5mm改善、全局1e−9/连续50e−6，不用已付档案point/λ或删必要编码/输出改判。任一门失败STOP不调参数重跑；通过仅可继续完整窗及原因果全源50ms，非controller/接触成功。原初态/物理/安全/离线边界保持，同步SYSTEM/NEXT/HANDOFF/两README/OPERATIONS及结果索引后精确本地提交，不push。

2026-10-25已终态：唯一原275实际数学/必要几何通过，但完整core55.477420ms>25，固定候选STOP、run.py主入口锁定，不再启动或调参重测。冻结执行前runner仅为证据保留。两树27CTest/264GTest、新最终23Python/旧26+20+20+27及11模块/全仓791零跳过均通过；初GTest同一行宏标签冲突、一次CTest缺LD_LIBRARY_PATH加载BLASFEO失败留档，修正后完整通过。

```bash
export DEFERRED_BUILD=$CACHE/development
python3 -m unittest discover -s src/aruco_precision_landing_cpp/test/contact_deferred_support_offline -v
python3 src/aruco_precision_landing_cpp/test/contact_deferred_support_offline/verify_deferred.py --root "$PWD" --input "$CACHE/retained_evidence/frozen_execution/input.json" --actual "$CACHE/retained_evidence/actual" --output /var/tmp/deferred_support_readonly_report.json
```

报告独占创建，已存在时选择新名字，不覆盖旧证据。隔离构建source=CACHE/isolated/source/test，build=CACHE/isolated/build，同依赖/flags/测试命令；各旧模块新worker/codec完整环境见RUN/validate_old.py及regression_environment.json，全仓命令/环境/退出见package_*。reencode_sparse_weights仅只读旧CPJ并输出新表示供全值/类型/浮点位模式往返，不运行支持/窗口/控制，不能拿其输出当新源实际。全部原实际/失败及外置证据保留，下一仅NEXT首次发现严格全局L合同。

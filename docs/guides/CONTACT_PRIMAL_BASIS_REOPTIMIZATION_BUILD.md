# 原始基重优化构建与实际验证

仅改共享reoptimized_support的显式新入口/私有循环分支、query_slot调用点和对应测试；所有调用者见Session.support/support_precise/新入口，不新增库或参数。沿查询槽既有C++17、Eigen/GTest与固定HPIPM/BLASFEO，-O2/-fno-fast-math/-ffp-contract=off，PYTHONDONTWRITEBYTECODE=1、OMP_NUM_THREADS=1、OPENBLAS_NUM_THREADS=1；TMPDIR置新RUN/tmp，LD_LIBRARY_PATH置原固定PREFIX/lib。

在新RUN保存旧源码、12边形原输入和新增测试，先cmake -S test/contact_query_slot_offline -B RUN/native -DHPIPM_PREFIX=PREFIX -DCMAKE_BUILD_TYPE=Release，再cmake --build RUN/native -j2、ctest --test-dir RUN/native --output-on-failure。先记录旧失败，再修改共享循环；当前原始/对偶分支共用100预算和原外向证书。恢复旧source快照可核复现，禁止覆盖前轮raw/FAIL/源码。

补边界/100步/同向/不同slot及退化测试后，同原fixtures.txt.xz/fixtures.json.xz/reference_values.json.xz运行run_fixed.py与verify_fixed.py；全部16080证书与1680原1μm门必须通过，默认Session导出需与原16120条非时间字节同一。新增路径初基、pivots、status、完整后端与实际耗时都保留。冷源码重建/同输入/全独立数学通过后才交付有限算子。

完整source测试用新RUN及同原3005观测，先耦合C++，冻结实际源/ELF/输入，再run_stream、独立verify_stream；数学后仅原development GT。记录初始化及非初始化mean/P95/P99/max/50ms miss，包含原parse/append/predict/continuous/JSONflush，排除项沿原明确列出。若原始日志输出使用已有外部存储约定，必须保存logical/physical/SHA与恢复入口，不能因空间删除失败或把异步写入/未计入上游隐藏为周期通过。原30s/5mm/Tc/39/42/50ms及GT边界不变。

# 因果增量半空间构建与验收

先冻结上述理论、旧Session及原输入/16080证据SHA，再修改共享Session、实现固定坐标叶；顺序执行单元、原16080回归、3005帧/20前缀、独立数学、冷恢复和文档同步。旧目录open-x，不覆盖。

模块`test/contact_incremental_halfspace_offline`采用C++17、Eigen/GTest及现有固定HPIPM/BLASFEO，不增加求解器。版本/编译选项/依赖安装和HPIPM prefix沿用CONTACT_NATIVE_HALFSPACE_RUNTIME_ENV与混合支持重放；新RUN/toolchain记录实际版本与library/header SHA。设置LD_LIBRARY_PATH为该prefix/lib；-O2 -fno-fast-math -ffp-contract=off、FE_TONEAREST。

在仓库根目录，新RUN/tmp下：

```bash
cmake -S src/aruco_precision_landing_cpp/test/contact_incremental_halfspace_offline -B "$RUN/native" -DHPIPM_PREFIX="$PREFIX" -DCMAKE_BUILD_TYPE=Release
cmake --build "$RUN/native" -j2
ctest --test-dir "$RUN/native" --output-on-failure
```

随后运行模块make_inputs.py、run_export.py、verify_incremental.py（均--run新RUN）。Python输入构造复用原retained_halfspace.histories，仅原development observations.csv，不读GT/cal/test。五条独立episode各601时钟；缺帧不追加，重捕获只重建yaw。支持只在原100/300/400/600前缀，不能称3000完整控制周期或每周期全源预测时限。

原16080回归使用新构建reoptimized_support/export_reoptimized与原fixtures.txt.xz，保存独立新输出，与旧native原始数据逐个非时间字段比较；不修改父冻结协议/原日志。原始流新增行/全部dual与时钟压缩保存，独立读者采用Fraction和80位区间重算，不能仅信任solver.valid或单元。冷恢复要包含实际HPIPM/BLASFEO及全部消费输入，逐成员实际写出/fsync/重读后再构建重放。

本环节量化验收见理论文件；5mm可达窗口和完整源/上下游时限仍是后续开发门。全仓最终build/test不由本模块替代。
